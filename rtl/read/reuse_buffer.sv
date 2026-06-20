// reuse_buffer.sv — L2.2 Datapath Layer (elastic stage) — V3
//
// V2 changes from V1:
//   1. do_fetch: (idx[reuse_dim] == 0) mux. reuse_dim >= MAX_DIM → always fetch.
//   2. replay_accepted: activated. Mutually exclusive with fetch_accepted.
//   3. replay_ptr: advances on replay_accepted; resets at row boundary.
//   4. all_done_r: true completion flag. fetch_done = all_done_r.
//   5. fetch_complete: retained as guard on fetch_accepted for no-reuse streams.
//   6. perf: performance counter struct output (reset on rst_n only).
//
// V3 adds window mode (k_rows > 1):
//   - k_rows rows stored in a circular buffer; write_slot = win_next_row % k_rows.
//   - Initial fill: fetch exactly k_rows rows before entering window run.
//   - Window run: for each output position, for each column, output k_rows
//     elements (one per buffer slot), then slide → fetch exactly one new row.
//   - win_next_row: physical input row index being fetched; routed to AGU as
//     idx1 when k_rows > 1 (via win_next_row_o out of this module).
//   - win_out_row: inner loop counter (0 .. k_rows-1) within each column.
//   - idx1: counts output positions (0 .. bound[1]-1); still drives last_dim1.
//
// Counter reset policy:
//   idx0/idx1/idx2/replay_ptr/win_*/write_slot/fetch_complete/all_done_r:
//     reset on rst_n OR start.
//   perf counters: reset on rst_n ONLY — accumulate across re-arms.
//   Read perf before issuing start to capture per-run values.

`timescale 1ns/1ps
import se_pkg::*;

module reuse_buffer #(
  parameter int DATA_W = 32
)(
  input  logic clk,
  input  logic rst_n,

  input  logic stream_en,
  input  logic start,

  // From read_stream (L2.1)
  input  logic              src_valid,
  input  logic [DATA_W-1:0] src_data,
  output logic              src_ready,

  // To FIFO (L1)
  output logic              dst_valid,
  output logic [DATA_W-1:0] dst_data,
  input  logic              dst_ready,

  // Descriptor
  input var stream_desc_t   desc,

  // Counter outputs to AGU (via top-level)
  output logic [31:0]       idx0,
  output logic [31:0]       idx1,
  output logic [31:0]       idx2,

  // Window mode: physical row index for AGU dim-1 (valid when k_rows > 1)
  output logic [31:0]       win_next_row_o,

  // Memory-fetch intent — top-level uses this to gate mem_addr emission
  // so the AGU's output only reaches the wrapper on cycles the engine is
  // actually requesting a memory read. Without this, the AGU's combinational
  // output during window-mode replay phases (idx0 cycling for the replay
  // sweep) spills out as spurious mem_addr edges that the wrapper queues
  // as ARs, inflating the AR count.
  output logic              do_fetch_o,

  // Completion to FSM (L3)
  output logic              fetch_done,

  // Performance counters — hierarchical access in simulation (+acc)
  output perf_t             perf
);

  // ── Storage ───────────────────────────────────────────────────────────────
  logic [DATA_W-1:0] reuse_buf [0:MAX_REUSE_BUF_ELEMS-1];

  // ── k_rows == 1: replay pointer ───────────────────────────────────────────
  logic [31:0] replay_ptr;

  // ── Fill linearization for reuse_dim==2, 3D (2026-06-12) ──────────────────
  // For reuse_dim==2 with 3D bound, the fill captures one full (k,j) plane =
  // bound[0]*bound[1] unique values. The original code wrote reuse_buf[idx0]
  // only, which caused successive j-passes to overwrite the same idx0 slots
  // and the buffer ended up with only the LAST j-column. write_ptr_2d gives
  // every fetched value a distinct slot during the fill, and replay_ptr_2d
  // walks the same flat range during replay so multiple outer-i replays read
  // the complete plane. Both pointers are bypassed for reuse_dim<2 (where
  // the legacy single-row replay path is correct and well-tested).
  logic is_2d_reuse;
  assign is_2d_reuse = (desc.k_rows <= 1) && (desc.reuse_dim == 32'd2)
                                          && (desc.dim       == 32'd3);

  logic [31:0] fill_size_2d;
  assign fill_size_2d = desc.bound[0] * desc.bound[1];

  logic [31:0] write_ptr_2d;
  logic [31:0] replay_ptr_2d;

  logic [DATA_W-1:0] buf_rdata;
  always_comb buf_rdata = is_2d_reuse ? reuse_buf[replay_ptr_2d]
                                      : reuse_buf[replay_ptr];

  // ── Window mode (k_rows > 1) state ────────────────────────────────────────
  logic [31:0] win_next_row;     // physical input row index being fetched
  logic [31:0] win_fetch_target; // fetch until win_next_row == this
  logic [31:0] win_out_row;      // row within window to output (0..k_rows-1)
  logic [31:0] write_slot;       // win_next_row % k_rows, tracked incrementally

  assign win_next_row_o = win_next_row;

  // ── Window buffer address computation ─────────────────────────────────────
  logic [31:0] read_slot_raw;
  logic [31:0] read_slot;
  logic [31:0] win_buf_waddr;
  logic [31:0] win_buf_raddr;

  assign read_slot_raw = write_slot + win_out_row;
  assign read_slot     = (read_slot_raw >= desc.k_rows)
                       ? read_slot_raw - desc.k_rows
                       : read_slot_raw;
  assign win_buf_waddr = write_slot * desc.bound[0] + idx0;
  assign win_buf_raddr = read_slot  * desc.bound[0] + idx0;

  logic [DATA_W-1:0] buf_rdata_win;
  always_comb buf_rdata_win = reuse_buf[win_buf_raddr];

  // ── do_fetch ──────────────────────────────────────────────────────────────
  logic do_fetch;
  always_comb begin
    if (desc.k_rows > 1)
      do_fetch = (win_next_row < win_fetch_target);
    else if (desc.reuse_dim >= MAX_DIM)
      do_fetch = 1'b1;
    else
      case (desc.reuse_dim[1:0])
        2'd0:    do_fetch = (idx0 == '0);
        2'd1:    do_fetch = (idx1 == '0);
        2'd2:    do_fetch = (idx2 == '0);
        default: do_fetch = 1'b1;
      endcase
  end

  assign do_fetch_o = do_fetch;

  // ── fetch_complete (k_rows == 1 guard against spurious re-fire) ───────────
  logic fetch_complete;

  // ── all_done_r ────────────────────────────────────────────────────────────
  logic all_done_r;
  assign fetch_done = all_done_r;

  // ── Backpressure ──────────────────────────────────────────────────────────
  // k_rows > 1: fill writes to the buffer, not the FIFO — always accept from
  // memory regardless of FIFO state.
  // k_rows == 1: propagate FIFO full upstream (stream-through path).
  assign src_ready = (desc.k_rows > 1) ? 1'b1 : dst_ready;

  // ── Completion combinational terms ────────────────────────────────────────
  logic last_col, last_replay_col, last_dim1, last_dim2, last_row, last_win_row;

  assign last_col        = (idx0       == desc.bound[0] - 1);
  assign last_replay_col = (replay_ptr == desc.bound[0] - 1);
  assign last_dim1       = (desc.dim < 2) || (idx1 == desc.bound[1] - 1);
  assign last_dim2       = (desc.dim < 3) || (idx2 == desc.bound[2] - 1);
  assign last_row        = last_dim1 && last_dim2;
  assign last_win_row    = (win_out_row == desc.k_rows - 1);

  // 2D-reuse markers (reuse_dim==2, dim==3): fill spans bound[0]*bound[1]
  // unique values; one replay pass = one (k,j) plane.
  logic last_fill_2d, last_replay_2d;
  assign last_fill_2d   = is_2d_reuse && (write_ptr_2d  == fill_size_2d - 1);
  assign last_replay_2d = is_2d_reuse && (replay_ptr_2d == fill_size_2d - 1);

  // ── fetch_accepted ────────────────────────────────────────────────────────
  logic fetch_accepted;
  assign fetch_accepted = src_valid && src_ready && do_fetch &&
                          ((desc.k_rows > 1) || !fetch_complete);

  // ── replay_accepted (k_rows == 1 only) ────────────────────────────────────
  logic replay_accepted;
  assign replay_accepted = (desc.k_rows <= 1) && dst_ready && !do_fetch
                         && stream_en && !all_done_r;

  // ── win_replay_accepted (k_rows > 1 only) ─────────────────────────────────
  logic win_replay_accepted;
  assign win_replay_accepted = (desc.k_rows > 1) && dst_ready && !do_fetch
                             && stream_en && !all_done_r;

  // ── dst_valid / dst_data ──────────────────────────────────────────────────
  // k_rows > 1: fetch writes to buffer only; FIFO is filled by win_replay only.
  // k_rows == 1: fetch streams through to FIFO (existing behaviour).
  assign dst_valid = (fetch_accepted && (desc.k_rows <= 1))
                   || replay_accepted
                   || win_replay_accepted;
  always_comb begin
    if (do_fetch)
      dst_data = src_data;
    else if (desc.k_rows > 1)
      dst_data = buf_rdata_win;
    else
      dst_data = buf_rdata;
  end

  // ── all_done_now ──────────────────────────────────────────────────────────
  logic all_done_now;
  assign all_done_now =
    (fetch_accepted      && last_col        && last_row && (desc.k_rows <= 1) && !is_2d_reuse) ||
    (replay_accepted     && last_replay_col && last_row                       && !is_2d_reuse) ||
    (replay_accepted     && last_replay_2d  && last_dim2                      &&  is_2d_reuse) ||
    (win_replay_accepted && last_col        && last_win_row && last_row       );

  // ── Sequential: counters and state ────────────────────────────────────────
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      idx0             <= '0;
      idx1             <= '0;
      idx2             <= '0;
      replay_ptr       <= '0;
      write_ptr_2d     <= '0;
      replay_ptr_2d    <= '0;
      fetch_complete   <= 1'b0;
      all_done_r       <= 1'b0;
      win_next_row     <= '0;
      win_fetch_target <= '0;
      win_out_row      <= '0;
      write_slot       <= '0;

    end else if (start) begin
      idx0             <= '0;
      idx1             <= '0;
      idx2             <= '0;
      replay_ptr       <= '0;
      write_ptr_2d     <= '0;
      replay_ptr_2d    <= '0;
      fetch_complete   <= 1'b0;
      all_done_r       <= 1'b0;
      win_next_row     <= '0;
      win_fetch_target <= desc.k_rows;  // prefetch k_rows rows on start
      win_out_row      <= '0;
      write_slot       <= '0;

    end else if (fetch_accepted) begin

      if (desc.k_rows > 1) begin
        // ── Window fetch ──────────────────────────────────────────────────
        assert (win_buf_waddr < MAX_REUSE_BUF_ELEMS)
          else $fatal(1, "reuse_buffer: win_buf_waddr=%0d exceeds MAX=%0d",
                      win_buf_waddr, MAX_REUSE_BUF_ELEMS);

        reuse_buf[win_buf_waddr] <= src_data;

        if (last_col) begin
          idx0 <= '0;
          win_next_row <= win_next_row + 1;
          // write_slot cycles 0..k_rows-1
          if (write_slot == desc.k_rows - 1)
            write_slot <= '0;
          else
            write_slot <= write_slot + 1;
          // When the final row of the fill completes, reset win_out_row for RUN
          if (win_next_row + 1 == win_fetch_target)
            win_out_row <= '0;
        end else begin
          idx0 <= idx0 + 1;
        end

      end else if (is_2d_reuse) begin
        // ── 2D-reuse fetch (k_rows==1, reuse_dim==2, dim==3) ───────────────
        // Captures one full (k,j) plane = bound[0]*bound[1] unique values
        // into reuse_buf[0..fill_size_2d-1]. idx2 stays at 0 the whole time
        // so do_fetch stays asserted; once write_ptr_2d hits fill_size_2d-1,
        // mark fetch_complete and bump idx2 to 1 so replay engages.
        assert (write_ptr_2d < MAX_REUSE_BUF_ELEMS)
          else $fatal(1, "reuse_buffer(2d): write_ptr_2d=%0d exceeds MAX=%0d",
                      write_ptr_2d, MAX_REUSE_BUF_ELEMS);

        reuse_buf[write_ptr_2d] <= src_data;

        if (last_fill_2d) begin
          // Fill complete. Park idx0/idx1 so replay's last_replay_col/last_dim1
          // checks behave correctly; bump idx2 to 1 so do_fetch deasserts.
          write_ptr_2d   <= '0;
          fetch_complete <= 1'b1;
          idx0           <= '0;
          idx1           <= '0;
          idx2           <= 32'd1;
        end else begin
          write_ptr_2d <= write_ptr_2d + 1'b1;
          // Track AGU sequence for last_col / last_dim1 consistency. The
          // exact values aren't used for buffer addressing in the 2D-reuse
          // path — we only need them to roll the same way the AGU does
          // so external observers (perf counters, debug) see the right idx.
          if (last_col) begin
            idx0 <= '0;
            if (last_dim1) begin
              idx1 <= '0;
            end else begin
              idx1 <= idx1 + 1'b1;
            end
          end else begin
            idx0 <= idx0 + 1'b1;
          end
        end

      end else begin
        // ── Normal fetch (k_rows == 1, legacy reuse_dim<=1 path) ───────────
        assert (idx0 < MAX_REUSE_BUF_ELEMS)
          else $fatal(1, "reuse_buffer: idx0=%0d exceeds MAX=%0d",
                      idx0, MAX_REUSE_BUF_ELEMS);

        reuse_buf[idx0] <= src_data;

        if (last_col) begin
          idx0 <= '0;
          if (last_row) begin
            fetch_complete <= 1'b1;
          end else if (last_dim1) begin
            idx1 <= '0;
            idx2 <= idx2 + 1'b1;
          end else begin
            idx1 <= idx1 + 1'b1;
          end
        end else begin
          idx0 <= idx0 + 1'b1;
        end

        if (all_done_now) all_done_r <= 1'b1;
      end

    end else if (replay_accepted) begin
      if (is_2d_reuse) begin
        // ── 2D-reuse replay (reuse_dim==2, dim==3) ─────────────────────────
        // Walk reuse_buf[0..fill_size_2d-1] in order; on wrap, advance idx2
        // (outer-i). Completion when idx2 reaches bound[2]-1 and we wrap.
        if (last_replay_2d) begin
          replay_ptr_2d <= '0;
          if (!last_dim2) begin
            idx2 <= idx2 + 1'b1;
          end
        end else begin
          replay_ptr_2d <= replay_ptr_2d + 1'b1;
        end
      end else begin
        // ── Legacy k_rows == 1 replay (reuse_dim<=1) ───────────────────────
        if (last_replay_col) begin
          replay_ptr <= '0;
          if (!last_row) begin
            if (last_dim1) begin
              idx1 <= '0;
              idx2 <= idx2 + 1'b1;
            end else begin
              idx1 <= idx1 + 1'b1;
            end
          end
        end else begin
          replay_ptr <= replay_ptr + 1'b1;
        end
      end

      if (all_done_now) all_done_r <= 1'b1;

    end else if (win_replay_accepted) begin
      // ── k_rows > 1 window run ───────────────────────────────────────────
      if (!last_win_row) begin
        // More rows of this window to output at this column
        win_out_row <= win_out_row + 1;
      end else begin
        // Finished all k_rows rows at this column
        win_out_row <= '0;
        if (!last_col) begin
          idx0 <= idx0 + 1;
        end else begin
          // Finished all columns for this output position
          idx0 <= '0;
          if (!last_row) begin
            // Advance outer loop (output position counter)
            if (last_dim1) begin
              idx1 <= '0;
              idx2 <= idx2 + 1;
            end else begin
              idx1 <= idx1 + 1;
            end
            // Slide window: fetch exactly one new row next
            win_fetch_target <= win_next_row + 1;
          end
          // If last_row: all_done_now fires below — no more fetches needed
        end
      end

      if (all_done_now) all_done_r <= 1'b1;
    end
  end

  // ── Performance counters ──────────────────────────────────────────────────
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      perf.fetch_count         <= '0;
      perf.replay_count        <= '0;
      perf.active_cycles       <= '0;
      perf.fetch_stall_cycles  <= '0;
      perf.replay_stall_cycles <= '0;
      perf.stream_done_count   <= '0;
      perf.start_count         <= '0;
    end else begin
      if (fetch_accepted)
        perf.fetch_count <= perf.fetch_count + 1;

      if (replay_accepted || win_replay_accepted)
        perf.replay_count <= perf.replay_count + 1;

      if (fetch_accepted || replay_accepted || win_replay_accepted)
        perf.active_cycles <= perf.active_cycles + 1;

      // fetch stall: k_rows==1 only (k_rows>1 always accepts from memory)
      if (desc.k_rows <= 1 && src_valid && do_fetch && !fetch_complete && !src_ready)
        perf.fetch_stall_cycles <= perf.fetch_stall_cycles + 1;

      // replay stall: wants to replay, FIFO full
      if (!do_fetch && stream_en && !all_done_r && !dst_ready)
        perf.replay_stall_cycles <= perf.replay_stall_cycles + 1;

      if (all_done_now)
        perf.stream_done_count <= perf.stream_done_count + 1;

      if (start)
        perf.start_count <= perf.start_count + 1;
    end
  end

endmodule

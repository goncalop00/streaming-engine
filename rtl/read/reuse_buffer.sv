// reuse_buffer.sv — L2.2 Datapath Layer (elastic stage) — V2
//
// V2 changes from V1:
//   1. do_fetch: (idx[reuse_dim] == 0) mux. reuse_dim >= MAX_DIM → always fetch.
//   2. replay_accepted: activated. Mutually exclusive with fetch_accepted.
//   3. replay_ptr: advances on replay_accepted; resets at row boundary.
//   4. all_done_r: true completion flag. fetch_done = all_done_r.
//   5. fetch_complete: retained as guard on fetch_accepted for no-reuse streams.
//   6. perf: performance counter struct output (reset on rst_n only).
//
// Counter reset policy:
//   idx0/idx1/idx2/replay_ptr/fetch_complete/all_done_r: reset on rst_n OR start.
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

  // Completion to FSM (L3)
  // V1: fires when last fetch accepted (fetch_complete)
  // V2: fires when last element — fetch OR replay — sent to FIFO (all_done_r)
  output logic              fetch_done,

  // Performance counters — hierarchical access in simulation (+acc)
  output perf_t             perf
);

  // ── Storage ───────────────────────────────────────────────────────────────
  logic [DATA_W-1:0] reuse_buf [0:MAX_REUSE_BUF_ELEMS-1];

  // ── replay_ptr ────────────────────────────────────────────────────────────
  logic [31:0] replay_ptr;

  // ── buf_rdata: combinational read port (NBA-safe) ─────────────────────────
  logic [DATA_W-1:0] buf_rdata;
  always_comb buf_rdata = reuse_buf[replay_ptr];

  // ── do_fetch ──────────────────────────────────────────────────────────────
  // Evaluated from registered counters — takes effect the cycle after counter
  // update, which is also the cycle the replay path becomes active.
  logic do_fetch;
  always_comb begin
    if (desc.reuse_dim >= MAX_DIM)
      do_fetch = 1'b1;
    else
      case (desc.reuse_dim[1:0])
        2'd0:    do_fetch = (idx0 == '0);
        2'd1:    do_fetch = (idx1 == '0); 
        2'd2:    do_fetch = (idx2 == '0);
        default: do_fetch = 1'b1;
      endcase
  end

  // ── fetch_complete ────────────────────────────────────────────────────────
  // Guards fetch_accepted from spurious re-fire after last fetch element.
  // Primarily needed for no-reuse streams where do_fetch stays 1.
  logic fetch_complete;

  // ── all_done_r ────────────────────────────────────────────────────────────
  // True stream completion: fires after last fetch OR last replay element.
  // Drives fetch_done to FSM. Also gates replay_accepted to suppress
  // spurious replay in the 2-cycle window before stream_en falls.
  logic all_done_r;
  assign fetch_done = all_done_r;

  // ── Backpressure ──────────────────────────────────────────────────────────
  assign src_ready = dst_ready;

  // ── Completion combinational terms ────────────────────────────────────────
  logic last_col, last_replay_col, last_dim1, last_dim2, last_row;

  assign last_col        = (idx0       == desc.bound[0] - 1);
  assign last_replay_col = (replay_ptr == desc.bound[0] - 1);
  assign last_dim1       = (desc.dim < 2) || (idx1 == desc.bound[1] - 1);
  assign last_dim2       = (desc.dim < 3) || (idx2 == desc.bound[2] - 1);
  assign last_row        = last_dim1 && last_dim2;

  // ── fetch_accepted ────────────────────────────────────────────────────────
  logic fetch_accepted;
  assign fetch_accepted = src_valid && src_ready && do_fetch && !fetch_complete;

  // ── replay_accepted ───────────────────────────────────────────────────────
  // Fires when in replay mode, downstream ready, engine active, not done.
  // Buffer is always valid during replay (written in preceding fetch pass).
  logic replay_accepted;
  assign replay_accepted = dst_ready && !do_fetch && stream_en && !all_done_r;

  // ── dst_valid / dst_data ──────────────────────────────────────────────────
  assign dst_valid = fetch_accepted || replay_accepted;
  assign dst_data  = do_fetch ? src_data : buf_rdata;

  // ── all_done_now: fires on the cycle the last element exits ───────────────
  logic all_done_now;
  assign all_done_now = (fetch_accepted  && last_col        && last_row) ||
                        (replay_accepted && last_replay_col && last_row);

  // ── Sequential: counters and state ────────────────────────────────────────
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      idx0           <= '0;
      idx1           <= '0;
      idx2           <= '0;
      replay_ptr     <= '0;
      fetch_complete <= 1'b0;
      all_done_r     <= 1'b0;

    end else if (start) begin
      idx0           <= '0;
      idx1           <= '0;
      idx2           <= '0;
      replay_ptr     <= '0;
      fetch_complete <= 1'b0;
      all_done_r     <= 1'b0;

    end else if (fetch_accepted) begin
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

    end else if (replay_accepted) begin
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

      if (all_done_now) all_done_r <= 1'b1;

    end
  end

  // ── Performance counters ──────────────────────────────────────────────────
  // Separate always_ff block — reset on rst_n ONLY.
  // Not gated by start: counters accumulate across re-arms.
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

      if (replay_accepted)
        perf.replay_count <= perf.replay_count + 1;

      if (fetch_accepted || replay_accepted)
        perf.active_cycles <= perf.active_cycles + 1;

      // fetch stall: wants to fetch, FIFO full
      if (src_valid && do_fetch && !fetch_complete && !src_ready)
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
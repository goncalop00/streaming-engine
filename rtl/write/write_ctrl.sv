// write_ctrl.sv — L2.2 Control Stage (write stream)
//
// Symmetric counterpart to reuse_buffer.sv in the read stream.
// Owns all write stream datapath decisions and state — no storage array,
// no replay logic. The top level is a pure wiring wrapper.
//
// Responsibilities:
//   1. Burst coalescing — accumulate BURST_LEN elements before writing
//   2. Flush mode       — bypass threshold for non-aligned stream totals
//   3. Loop counters    — idx0/idx1/idx2 carry chain, drives AGU
//   4. Completion       — write_complete flag, feeds FSM write_done
//   5. Performance      — write_perf_t counters (rst_n only)
//
// ── write_accepted: single condition vs read stream 3-stage chain ─────────
//
//   write_accepted = stream_en && !fifo_empty && !write_complete
//                    && (burst_ready || flush_mode || burst_in_progress)
//
// No backpressure propagation to memory — memory always accepts writes.
// No address-hold requirement — the AGU output is irrelevant when mem_we=0.
//
// ── Burst coalescing ──────────────────────────────────────────────────────
//
//   burst_ready       = fifo_cnt >= BURST_LEN
//   flush_mode        = 0 < elements_remaining < BURST_LEN
//   burst_in_progress = registered latch
//
// burst_in_progress: once burst_ready fires, this latch holds write_accepted
// high even after fifo_cnt drops below BURST_LEN on subsequent pops.
// Without it, the first pop drops fifo_cnt to BURST_LEN-1, burst_ready falls,
// and write_accepted goes 0 — breaking the burst into single writes.
// Clears when the FIFO empties or write_complete fires.
// Clear has priority over set (structurally safe: burst_ready requires
// fifo_cnt ≥ BURST_LEN ≥ 1, so fifo_empty=1 && burst_ready=1 is impossible).
//
// flush_mode: handles the tail when total_elements % BURST_LEN != 0.
// Without flush_mode, the final partial burst would stall permanently.
//
// elements_remaining: initialized from desc.bound product on start.
// For synthesis: replace multiply with a pre-computed MMIO field.
//
// ── Performance counter gating ────────────────────────────────────────────
//
// write_stall_cycles gated by:
//   first_write_seen   — excludes startup gap (pipeline fill, not starvation)
//   elements_remaining — excludes 1-cycle completion window after last write

`timescale 1ns/1ps
import se_pkg::*;

module write_ctrl #(
  parameter int BURST_LEN = 4
)(
  input  logic clk,
  input  logic rst_n,

  input  logic              start,       // re-arm pulse
  input  logic              stream_en,   // from FSM (L3)

  // FIFO status (from se_fifo)
  input  logic [$clog2(FIFO_DEPTH):0] fifo_cnt,
  input  logic              fifo_empty,

  // Backend readiness for a new write (= backend WR_IDLE). Without this
  // gate, mem_we pulses asserted by write_ctrl while the backend is busy
  // (WR_AW / WR_W / WR_B for a previous burst) are silently dropped:
  // the backend ignores wr_valid_i outside WR_IDLE, but write_ctrl still
  // drains the FIFO and advances idx0. The lost write is what made the
  // partial-burst flush at the end of a stream emit at the next address
  // (post-loss eng_cnt_q=0, wr_addr_i misaligned), tripping the A3
  // assertion on jac1d SMALL/MEDIUM where window-mode pop pacing put
  // pushes 116-117 inside the backend's burst-28 processing window.
  input  logic              mem_we_ready_i,

  // Descriptor
  input var stream_desc_t   desc,

  // Outputs to top-level wiring
  output logic              write_accepted,  // pop FIFO + write memory this cycle
  output logic [31:0]       idx0,            // → AGU dim-0
  output logic [31:0]       idx1,            // → AGU dim-1
  output logic [31:0]       idx2,            // → AGU dim-2
  output logic              write_complete,  // → FSM write_done

  // Performance counters (hierarchical access in simulation)
  output write_perf_t       perf
);

  // ── Completion combinational terms ────────────────────────────────────────
  logic last_col, last_dim1, last_dim2, last_row;
  assign last_col  = (idx0 == desc.bound[0] - 1);
  assign last_dim1 = (desc.dim < 2) || (idx1 == desc.bound[1] - 1);
  assign last_dim2 = (desc.dim < 3) || (idx2 == desc.bound[2] - 1);
  assign last_row  = last_dim1 && last_dim2;

  // ── Burst coalescing ──────────────────────────────────────────────────────
  logic burst_ready, flush_mode, burst_in_progress;
  logic [31:0] elements_remaining;

  assign burst_ready = (fifo_cnt >= ($clog2(FIFO_DEPTH)+1)'(BURST_LEN));
  assign flush_mode  = (elements_remaining > '0) &&
                       (elements_remaining < 32'(BURST_LEN));

  assign write_accepted = stream_en && !fifo_empty && !write_complete &&
                          mem_we_ready_i &&
                          (burst_ready || flush_mode || burst_in_progress);

  // ── burst_in_progress latch ───────────────────────────────────────────────
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      burst_in_progress <= 1'b0;
    end else if (start) begin
      burst_in_progress <= 1'b0;
    end else begin
      if (fifo_empty || write_complete)
        burst_in_progress <= 1'b0;
      else if (burst_ready)
        burst_in_progress <= 1'b1;
    end
  end

  // ── elements_remaining ────────────────────────────────────────────────────
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      elements_remaining <= '0;
    end else if (start) begin
      case (desc.dim)
        2'd1:    elements_remaining <= desc.bound[0];
        2'd2:    elements_remaining <= desc.bound[0] * desc.bound[1];
        default: elements_remaining <= desc.bound[0] * desc.bound[1]
                                                     * desc.bound[2];
      endcase
    end else if (write_accepted) begin
      elements_remaining <= elements_remaining - 1;
    end
  end

  // ── idx counters, write_complete, first_write_seen ────────────────────────
  logic first_write_seen;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      idx0             <= '0;
      idx1             <= '0;
      idx2             <= '0;
      write_complete   <= 1'b0;
      first_write_seen <= 1'b0;
    end else if (start) begin
      idx0             <= '0;
      idx1             <= '0;
      idx2             <= '0;
      write_complete   <= 1'b0;
      first_write_seen <= 1'b0;
    end else if (write_accepted) begin
      first_write_seen <= 1'b1;

      assert (idx0 < 32'(MAX_REUSE_BUF_ELEMS))
        else $fatal(1, "write_ctrl: idx0=%0d out of range", idx0);

      if (last_col) begin
        idx0 <= '0;
        if (last_row) begin
          write_complete <= 1'b1;
        end else if (last_dim1) begin
          idx1 <= '0;
          idx2 <= idx2 + 1'b1;
        end else begin
          idx1 <= idx1 + 1'b1;
        end
      end else begin
        idx0 <= idx0 + 1'b1;
      end
    end
  end

  // ── Performance counters ──────────────────────────────────────────────────
  // Reset on rst_n ONLY — accumulate across re-arms.
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      perf.write_count        <= '0;
      perf.write_stall_cycles <= '0;
      perf.active_cycles      <= '0;
      perf.stream_done_count  <= '0;
      perf.start_count        <= '0;
    end else begin
      if (write_accepted)
        perf.write_count <= perf.write_count + 1;

      if (stream_en && fifo_empty && !write_complete
          && elements_remaining > 0 && first_write_seen)
        perf.write_stall_cycles <= perf.write_stall_cycles + 1;

      if (write_accepted)
        perf.active_cycles <= perf.active_cycles + 1;

      if (write_accepted && last_col && last_row)
        perf.stream_done_count <= perf.stream_done_count + 1;

      if (start)
        perf.start_count <= perf.start_count + 1;
    end
  end

endmodule

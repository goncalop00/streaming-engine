// se_read_stream_top.sv — Integration Wrapper (V1/V2/V4, fixes applied)
//
// Fix 1 (spurious fetch):   accepted gated by !fetch_done in reuse_buffer
// Fix 2 (start re-arm):     start routed to reuse_buffer for counter reset
// Fix 4 (dim=3 support):    idx2 counter added in reuse_buffer; stride2
//                            added to se_agu; last_row covers all 3 dims
// Fix 5 (AGU idle address): mem_addr gated by stream_en && !fetch_done
//                            (PULP integration: prevents spurious extra push
//                            on the cycle after the last fetch_accepted, when
//                            idx0 has wrapped to 0 and stream_en is still 1)
// V4   (window mode):       win_next_row from reuse_buffer muxed into AGU
//                            idx1 when k_rows > 1 (else idx1 directly)
//
// Layer structure:
//   L3  read_stream_fsm  — lifecycle control (stream_en, done)
//   L2.1 read_stream     — memory adapter (combinational forward)
//   L2.2 reuse_buffer    — elastic stage (counters, storage, fetch_done)
//   AGU  se_agu          — address computation (fed by reuse_buffer counters)
//   L1   se_fifo         — elastic decoupling to core
//
// se_fifo.cnt_out: not used by read stream — tied to open.

`timescale 1ns/1ps
import se_pkg::*;

module se_read_stream_top #(
  parameter int DATA_W = 32
)(
  input  logic clk,
  input  logic rst_n,

  input var stream_desc_t   desc,

  input  logic              start,
  output logic              done,

  // 0-latency memory interface
  output logic [31:0]       mem_addr,
  input  logic [DATA_W-1:0] mem_rdata,

  // STREAM.POP from core
  input  logic              pop_req,
  output logic [DATA_W-1:0] pop_data,
  output logic              pop_valid
);

  // ── Internal wires ────────────────────────────────────────────────────────
  logic stream_en;
  logic fetch_done;

  logic              rs_src_valid;
  logic [DATA_W-1:0] rs_src_data;
  logic              rs_src_ready;

  logic              rb_dst_valid;
  logic [DATA_W-1:0] rb_dst_data;

  logic [31:0] idx0;
  logic [31:0] idx1;
  logic [31:0] idx2;
  logic [31:0] win_next_row;  // physical fetch row index for window mode

  // AGU dim-1: use win_next_row when k_rows > 1, else idx1
  logic [31:0] agu_idx1;
  assign agu_idx1 = (desc.k_rows > 1) ? win_next_row : idx1;

  logic [31:0] agu_addr;

  logic fifo_full, fifo_empty;
  logic [DATA_W-1:0] fifo_pop_data;

  logic pipe_ready;
  assign pipe_ready = !fifo_full;

  // Fix 5: suppress spurious address when engine not active.
  // Also gate by !fetch_done: between the last fetch_accepted (cycle N) and
  // FSM transition to DONE (cycle N+2), idx0 has wrapped to 0 so agu_addr
  // points back at base. Without this gate, a downstream queue (e.g.
  // se_top_wrap's RDQ) sees an extra spurious push on cycle N+1.
  assign mem_addr = (stream_en && !fetch_done) ? agu_addr : '0;

  logic fifo_pop_en;
  assign fifo_pop_en = pop_req && !fifo_empty;
  assign pop_valid   = fifo_pop_en;
  assign pop_data    = fifo_pop_data;

  // ── L3: FSM ───────────────────────────────────────────────────────────────
  read_stream_fsm u_fsm (
    .clk        (clk),
    .rst_n      (rst_n),
    .start      (start),
    .fetch_done (fetch_done),
    .pipe_ready (pipe_ready),
    .stream_en  (stream_en),
    .done       (done)
  );

  // ── AGU ───────────────────────────────────────────────────────────────────
  se_agu u_agu (
    .base_addr  (desc.base_addr),
    .stride0    (desc.stride[0]),
    .stride1    (desc.stride[1]),
    .stride2    (desc.stride[2]),
    .idx0       (idx0),
    .idx1       (agu_idx1),
    .idx2       (idx2),
    .fetch_addr (agu_addr)
  );

  // ── L2.1: read_stream adapter ─────────────────────────────────────────────
  read_stream #(.DATA_W(DATA_W)) u_rs (
    .stream_en  (stream_en),
    .mem_data   (mem_rdata),
    .src_ready  (rs_src_ready),
    .src_valid  (rs_src_valid),
    .src_data   (rs_src_data),
    .mem_ready  ()
  );

  // ── L2.2: reuse_buffer ────────────────────────────────────────────────────
  reuse_buffer #(.DATA_W(DATA_W)) u_rb (
    .clk           (clk),
    .rst_n         (rst_n),
    .stream_en     (stream_en),
    .start         (start),
    .src_valid     (rs_src_valid),
    .src_data      (rs_src_data),
    .src_ready     (rs_src_ready),
    .dst_valid     (rb_dst_valid),
    .dst_data      (rb_dst_data),
    .dst_ready     (!fifo_full),
    .desc          (desc),
    .idx0          (idx0),
    .idx1          (idx1),
    .idx2          (idx2),
    .win_next_row_o(win_next_row),
    .fetch_done    (fetch_done),
    .perf          ()             // perf accessed hierarchically via dut.u_rb.perf
  );

  // ── L1: FIFO ──────────────────────────────────────────────────────────────
  // cnt_out not used by read stream — left open.
  se_fifo #(.DATA_W(DATA_W)) u_fifo (
    .clk       (clk),
    .rst_n     (rst_n),
    .srst      (start),
    .src_valid (rb_dst_valid),
    .src_data  (rb_dst_data),
    .dst_ready (fifo_pop_en),
    .dst_data  (fifo_pop_data),
    .full      (fifo_full),
    .empty     (fifo_empty),
    .cnt_out   ()              // not used by read stream
  );

endmodule

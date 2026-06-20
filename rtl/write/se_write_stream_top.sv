// se_write_stream_top.sv — Integration Wrapper (V3 write stream)
//
// Pure wiring wrapper — no sequential logic, no datapath decisions.
// All control logic lives in write_ctrl (L2.2).
//
// Layer structure:
//   L3    write_stream_fsm  — lifecycle (stream_en, done)
//   L2.1  write_stream      — memory adapter (combinational, no clock)
//   L2.2  write_ctrl        — burst coalescing, counters, completion, perf
//   AGU   se_agu            — address computation (unchanged)
//   L1    se_fifo           — elastic decoupling (push = core, pop = engine)
//
// Signal routing loop (closed here only):
//   write_ctrl → {idx0,idx1,idx2} → se_agu → agu_addr
//   stream_en ? agu_addr : '0 → mem_addr  (fix-5: suppress idle address)
//
// write_ctrl.write_accepted closes two loops simultaneously:
//   → se_fifo.dst_ready    (pop one element per accepted write)
//   → write_stream.write_accepted  (assert mem_we, present fifo_head)
//
// ── AXI write response note ───────────────────────────────────────────────
// write_done is wired directly to write_complete (0-latency model).
// In real AXI4: gate with BVALID && BREADY before asserting done.
// Deferred to PULP integration.

`timescale 1ns/1ps
import se_pkg::*;

module se_write_stream_top #(
  parameter int DATA_W    = 32,
  parameter int BURST_LEN = 4
)(
  input  logic clk,
  input  logic rst_n,

  input var stream_desc_t   desc,

  input  logic              start,
  output logic              done,

  // 0-latency memory interface (write side)
  output logic [31:0]       mem_addr,
  output logic [DATA_W-1:0] mem_wdata,
  output logic              mem_we,
  // Backpressure from AXI backend (= backend WR_IDLE). Drives the new
  // write_ctrl gate that prevents lost writes when the backend is busy
  // processing a previous burst.
  input  logic              mem_we_ready,

  // STREAM.PUSH from core
  input  logic              push_req,
  input  logic [DATA_W-1:0] push_data,
  output logic              push_ready,

  // Performance counters (accessed via dut.u_wc.perf.* in simulation)
  output write_perf_t       perf
);

  // ── Internal wires ────────────────────────────────────────────────────────
  logic stream_en;
  logic write_accepted;
  logic write_complete;

  // FIFO
  logic              fifo_full, fifo_empty;
  logic [DATA_W-1:0] fifo_head;
  logic [$clog2(FIFO_DEPTH):0] fifo_cnt;

  // Core push handshake
  logic push_en;
  assign push_en    = push_req && !fifo_full;
  assign push_ready = !fifo_full;

  // AGU
  logic [31:0] agu_addr;
  logic [31:0] idx0, idx1, idx2;

  // Fix-5: suppress address when engine not active
  assign mem_addr = stream_en ? agu_addr : '0;

  // ── L3: FSM ───────────────────────────────────────────────────────────────
  write_stream_fsm u_fsm (
    .clk        (clk),
    .rst_n      (rst_n),
    .start      (start),
    .write_done (write_complete),
    .pipe_ready (1'b1),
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
    .idx1       (idx1),
    .idx2       (idx2),
    .fetch_addr (agu_addr)
  );

  // ── L2.1: write_stream adapter ────────────────────────────────────────────
  write_stream #(.DATA_W(DATA_W)) u_ws (
    .write_accepted (write_accepted),
    .fifo_head      (fifo_head),
    .mem_wdata      (mem_wdata),
    .mem_we         (mem_we)
  );

  // ── L2.2: write_ctrl ──────────────────────────────────────────────────────
  write_ctrl #(.BURST_LEN(BURST_LEN)) u_wc (
    .clk            (clk),
    .rst_n          (rst_n),
    .start          (start),
    .stream_en      (stream_en),
    .fifo_cnt       (fifo_cnt),
    .fifo_empty     (fifo_empty),
    .mem_we_ready_i (mem_we_ready),
    .desc           (desc),
    .write_accepted (write_accepted),
    .idx0           (idx0),
    .idx1           (idx1),
    .idx2           (idx2),
    .write_complete (write_complete),
    .perf           (perf)
  );

  // ── L1: FIFO ──────────────────────────────────────────────────────────────
  // Push side: core (push_en). Pop side: engine (write_accepted).
  // srst on start — flushes stale entries on re-arm.
  // cnt_out feeds write_ctrl.fifo_cnt for burst_ready comparison.
  se_fifo #(.DATA_W(DATA_W)) u_fifo (
    .clk       (clk),
    .rst_n     (rst_n),
    .srst      (start),
    .src_valid (push_en),
    .src_data  (push_data),
    .dst_ready (write_accepted),
    .dst_data  (fifo_head),
    .full      (fifo_full),
    .empty     (fifo_empty),
    .cnt_out   (fifo_cnt)
  );

endmodule

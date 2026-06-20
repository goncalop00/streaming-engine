// se_top.sv — Streaming Engine Top Level
//
// Instantiates and wires:
//   in0  — se_read_stream_top (read stream 0)
//   in1  — se_read_stream_top (read stream 1)
//   out0 — se_write_stream_top (write stream 0)
//
// Memory interface: separate ports per stream — no arbitration.
// The testbench or integration layer wires all ports to the same L2 model.
// AXI arbitration is deferred to PULP integration.
//
// Start: single global pulse, fans out to all three streams simultaneously.
//
// Global done:
//   done = (done_in0 || !configured[0]) &&
//          (done_in1 || !configured[1]) &&
//          (done_out  || !configured[2])
//
//   configured[i]=0: stream i is not in use this kernel — its done
//   contribution is treated as 1 immediately. Mirrors se_done() in C model.
//
// No AXI, no MMIO, no event unit — simulation connectivity only.

`timescale 1ns/1ps
import se_pkg::*;

module se_top #(
  parameter int DATA_W    = 32,
  parameter int BURST_LEN = 4    // write stream burst threshold
)(
  input  logic clk,
  input  logic rst_n,

  // ── Global control ────────────────────────────────────────────────────────
  input  logic [2:0]  configured,  // [0]=in0, [1]=in1, [2]=out0  // configured[i]=0 → stream i not used by this kernel, ignore done_in[i]
  input  logic        start,       // one-cycle pulse, fans to all streams
  output logic        done,        // all configured streams complete

  // ── Read stream 0 descriptor ──────────────────────────────────────────────
  input var stream_desc_t   desc_in0,

  // ── Read stream 0 memory interface ───────────────────────────────────────
  output logic [31:0]       mem_addr_in0,
  input  logic [DATA_W-1:0] mem_rdata_in0,
  input  logic              mem_rvalid_in0,  // 0-latency TB: tie 1'b1
  output logic              mem_ready_in0,   // R-channel ready back to backend

  // ── Read stream 0 STREAM.POP ──────────────────────────────────────────────
  input  logic              pop_req_in0,
  output logic [DATA_W-1:0] pop_data_in0,
  output logic              pop_valid_in0,

  // ── Read stream 1 descriptor ──────────────────────────────────────────────
  input var stream_desc_t   desc_in1,

  // ── Read stream 1 memory interface ───────────────────────────────────────
  output logic [31:0]       mem_addr_in1,
  input  logic [DATA_W-1:0] mem_rdata_in1,
  input  logic              mem_rvalid_in1,  // 0-latency TB: tie 1'b1
  output logic              mem_ready_in1,   // R-channel ready back to backend

  // ── Read stream 1 STREAM.POP ──────────────────────────────────────────────
  input  logic              pop_req_in1,
  output logic [DATA_W-1:0] pop_data_in1,
  output logic              pop_valid_in1,

  // ── Write stream 0 descriptor ─────────────────────────────────────────────
  input var stream_desc_t   desc_out0,

  // ── Write stream 0 memory interface ──────────────────────────────────────
  output logic [31:0]       mem_addr_out0,
  output logic [DATA_W-1:0] mem_wdata_out0,
  output logic              mem_we_out0,
  // Backend WR_IDLE: gates write_accepted inside write_ctrl so writes are
  // not silently dropped when the backend is processing an earlier burst.
  input  logic              mem_we_ready_out0,

  // ── Write stream 0 STREAM.PUSH ────────────────────────────────────────────
  input  logic              push_req_out0,
  input  logic [DATA_W-1:0] push_data_out0,
  output logic              push_ready_out0,

  // ── Per-stream done flags (for debug / polling) ───────────────────────────
  output logic              done_in0,
  output logic              done_in1,
  output logic              done_out0
);

  // ── Per-stream perf (hierarchical access in simulation) ───────────────────
  write_perf_t perf_out0;

  // ── Global done ───────────────────────────────────────────────────────────
  assign done = (done_in0  || !configured[0]) &&
                (done_in1  || !configured[1]) &&
                (done_out0 || !configured[2]);

  // ── Per-stream start gating (2026-06-14) ──────────────────────────────────
  // Originally start fanned unconditionally to all three streams, causing
  // unused streams (e.g. in1 when configured=001 or 101) to transition
  // IDLE→ACTIVE on the first start and stay ACTIVE forever (fetch_done
  // never fires for a stream whose descriptor is zero, since the AGU's
  // last-element predicates never become true). When a later kernel finally
  // configured that stream (e.g. atax-dual writing in1's real descriptor),
  // the start pulse arrived with the FSM already in ACTIVE, the reuse_buffer
  // counters reset cleanly, but a spurious AR may have leaked from the
  // pre-start cycle while the descriptor was being written. Gating start
  // by configured[i] keeps unused streams in IDLE, eliminating both the
  // spurious AR and the lingering ACTIVE state.
  logic start_in0, start_in1, start_out0;
  assign start_in0  = start && configured[0];
  assign start_in1  = start && configured[1];
  assign start_out0 = start && configured[2];

  // ── Read stream 0 ─────────────────────────────────────────────────────────
  se_read_stream_top #(.DATA_W(DATA_W)) u_in0 (
    .clk        (clk),
    .rst_n      (rst_n),
    .desc       (desc_in0),
    .start      (start_in0),
    .done       (done_in0),
    .mem_addr   (mem_addr_in0),
    .mem_rdata  (mem_rdata_in0),
    .mem_rvalid (mem_rvalid_in0),
    .mem_ready  (mem_ready_in0),
    .pop_req    (pop_req_in0),
    .pop_data   (pop_data_in0),
    .pop_valid  (pop_valid_in0)
  );

  // ── Read stream 1 ─────────────────────────────────────────────────────────
  se_read_stream_top #(.DATA_W(DATA_W)) u_in1 (
    .clk        (clk),
    .rst_n      (rst_n),
    .desc       (desc_in1),
    .start      (start_in1),
    .done       (done_in1),
    .mem_addr   (mem_addr_in1),
    .mem_rdata  (mem_rdata_in1),
    .mem_rvalid (mem_rvalid_in1),
    .mem_ready  (mem_ready_in1),
    .pop_req    (pop_req_in1),
    .pop_data   (pop_data_in1),
    .pop_valid  (pop_valid_in1)
  );

  // ── Write stream 0 ────────────────────────────────────────────────────────
  se_write_stream_top #(.DATA_W(DATA_W), .BURST_LEN(BURST_LEN)) u_out0 (
    .clk          (clk),
    .rst_n        (rst_n),
    .desc         (desc_out0),
    .start        (start_out0),
    .done         (done_out0),
    .mem_addr     (mem_addr_out0),
    .mem_wdata    (mem_wdata_out0),
    .mem_we       (mem_we_out0),
    .mem_we_ready (mem_we_ready_out0),
    .push_req     (push_req_out0),
    .push_data    (push_data_out0),
    .push_ready   (push_ready_out0),
    .perf         (perf_out0)
  );

endmodule

// read_stream.sv — L2.1 Datapath Layer (memory adapter)
//
// Converts the memory interface into a streaming handshake.
// No buffering, no counters, no FSM logic — pure forwarding.
//
// Data path:
//   mem_data → src_data    (combinational pass-through)
//
// Valid path:
//   src_valid = stream_en  (0-latency memory model: data always valid when enabled)
//
// Backpressure:
//   mem_ready = src_ready  (propagate downstream stall upstream)
//   When src_ready=0: the AGU address in the top-level holds (idx0
//   does not advance), so mem_data presents the same element next cycle.
//   No data is lost.
//
// Purely combinational — no clock needed.

`timescale 1ns/1ps

module read_stream #(
  parameter int DATA_W = 32
)(
  input  logic              stream_en,    // from read_stream_fsm (L3)

  // Memory side (0-latency model)
  input  logic [DATA_W-1:0] mem_data,

  // Downstream (to reuse_buffer, L2.2)
  input  logic              src_ready,   // backpressure from downstream
  output logic              src_valid,
  output logic [DATA_W-1:0] src_data,

  // Optional: stall signal back to memory arbiter
  output logic              mem_ready    // = src_ready (informational in V1)
);

  assign src_valid = stream_en;   // 0-latency: memory always valid when enabled
  assign src_data  = mem_data;
  assign mem_ready = src_ready;   // propagate backpressure to memory side

endmodule

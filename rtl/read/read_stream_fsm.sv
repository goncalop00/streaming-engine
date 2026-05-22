// read_stream_fsm.sv — L3 Control Layer
//
// Decides WHEN the pipeline runs, not HOW data moves.
//
// Transitions:
//   IDLE   → ACTIVE  on start
//   ACTIVE → DONE    on fetch_done (last element accepted by reuse_buffer)
//   DONE   → ACTIVE  on start (software re-arm — no rst_n required)
//
// start in DONE state is the unified re-arm path:
//   The FSM transitions directly DONE → ACTIVE (skipping IDLE) so that a
//   single start pulse re-arms the entire engine. Simultaneously, start
//   flushes the FIFO (via top-level srst wiring) and resets counters
//   (via reuse_buffer's start handler). All three happen in the same cycle
//   so the engine is immediately ready to stream on the cycle after start.
//
// Outputs:
//   stream_en — Moore decode of ACTIVE state; drives read_stream and reuse_buffer
//   done      — Moore decode of DONE state;   signals completion to the core
//
// pipe_ready: backpressure summary (!fifo_full). Wired in for future scheduling
// use (e.g. stall-on-full policy). Unused in V1 — backpressure is handled
// entirely by the valid/ready chain in the datapath.

`timescale 1ns/1ps
import se_pkg::*;

module read_stream_fsm (
  input  logic clk,
  input  logic rst_n,

  input  logic start,       // one-cycle pulse: begin streaming OR re-arm from DONE
  input  logic fetch_done,    // from reuse_buffer: last element accepted
  input  logic pipe_ready,  // = !fifo_full; unused in V1, reserved

  output logic stream_en,   // datapath enable
  output logic done         // completion flag
);

  stream_fsm_t state;

  // Moore outputs — combinational decode of state register
  assign stream_en = (state == STREAM_ACTIVE);
  assign done      = (state == STREAM_DONE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= STREAM_IDLE;
    end else begin
      unique case (state)
        STREAM_IDLE:   if (start)    state <= STREAM_ACTIVE;
        STREAM_ACTIVE: if (fetch_done) state <= STREAM_DONE;
        STREAM_DONE:   if (start) state <= STREAM_ACTIVE;  // software re-arm
        default:       state <= STREAM_IDLE;
      endcase
    end
  end

`ifdef SE_DEBUG
  // SE start-path diagnostic — gated by SE_DEBUG
  always @(posedge clk) begin
    if (start)
      $display("[SE_FSM  @%0t] start received  state=%0d → ACTIVE", $time, state);
    if (state == STREAM_ACTIVE && fetch_done)
      $display("[SE_FSM  @%0t] fetch_done: ACTIVE → DONE", $time);
  end
`endif

endmodule

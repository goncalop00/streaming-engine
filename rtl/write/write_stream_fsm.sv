// write_stream_fsm.sv — lifecycle control for the write stream.
//
// Structurally identical to read_stream_fsm. Only difference:
//   fetch_done → write_done
//
// Transitions:
//   IDLE   → ACTIVE on start
//   ACTIVE → DONE   on write_done (write_complete registered in top)
//   DONE   → ACTIVE on start      (software re-arm)
//
// Done latency: 2 cycles after last write_accepted.
//   Cycle 1: write_complete registers in top-level always_ff
//   Cycle 2: FSM transitions ACTIVE→DONE (Moore decode, no extra delay)

`timescale 1ns/1ps
import se_pkg::*;

module write_stream_fsm (
  input  logic clk,
  input  logic rst_n,
  input  logic start,
  input  logic write_done,   // = write_complete from top
  input  logic pipe_ready,   // reserved — unused
  output logic stream_en,
  output logic done
);

  stream_fsm_t state;

  assign stream_en = (state == STREAM_ACTIVE);
  assign done      = (state == STREAM_DONE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= STREAM_IDLE;
    end else begin
      unique case (state)
        STREAM_IDLE:   if (start)      state <= STREAM_ACTIVE;
        STREAM_ACTIVE: if (write_done) state <= STREAM_DONE;
        STREAM_DONE:   if (start)      state <= STREAM_ACTIVE;
        default:       state <= STREAM_IDLE;
      endcase
    end
  end

endmodule

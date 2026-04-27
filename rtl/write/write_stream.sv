// write_stream.sv — L2 Datapath Layer (memory adapter, write direction)
//
// Inverse of read_stream.sv. Purely combinational — no clock.
//
// read_stream:   mem → src_data → downstream
// write_stream:  upstream (FIFO head) → mem_wdata → mem
//
// Data path:
//   mem_wdata = fifo_head  (FIFO head always visible, stable between pops)
//
// Write enable:
//   mem_we = write_accepted  (burst condition met, engine commits this element)
//   write_accepted already requires stream_en — no separate gate needed.
//
// Backpressure:
//   None. 0-latency memory model always accepts writes.
//   The only stall condition is FIFO empty — handled in se_write_stream_top
//   via the write_accepted combinational term (!fifo_empty).
//   No src_ready / mem_ready chain exists — this is structural simplification
//   vs the read stream. The write stream stall is one condition, not a chain.

`timescale 1ns/1ps

module write_stream #(
  parameter int DATA_W = 32
)(
  input  logic              write_accepted,   // from top: burst condition met
  input  logic [DATA_W-1:0] fifo_head,        // FIFO dst_data — always visible
  output logic [DATA_W-1:0] mem_wdata,
  output logic              mem_we
);

  assign mem_wdata = fifo_head;
  assign mem_we    = write_accepted;

endmodule

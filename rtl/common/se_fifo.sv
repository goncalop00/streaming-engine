// se_fifo.sv
// 8-entry circular register-file FIFO.
// Push and pop can occur in the same cycle.
// dst_data is combinational — head always visible regardless of dst_ready.
//
// cnt_out: exposes internal occupancy counter as a port.
//   Consumers (se_write_stream_top) use this for burst_ready comparison,
//   eliminating the need for a duplicate fifo_cnt tracker.
//
// srst (synchronous reset / flush):
//   When srst=1 (and rst_n=1), head/tail/cnt reset to 0 in one cycle.
//   Any data in the FIFO is discarded. Used for software re-arm between
//   kernel executions without asserting rst_n.

`timescale 1ns/1ps
import se_pkg::*;

module se_fifo #(
  parameter int DATA_W = 32,
  parameter int DEPTH  = FIFO_DEPTH
)(
  input  logic              clk,
  input  logic              rst_n,
  input  logic              srst,
  input  logic              src_valid,
  input  logic [DATA_W-1:0] src_data,
  input  logic              dst_ready,
  output logic [DATA_W-1:0] dst_data,
  output logic              full,
  output logic              empty,
  output logic [$clog2(DEPTH):0] cnt_out   // exposed occupancy
);

  localparam int PTR_W = $clog2(DEPTH);

  logic [DATA_W-1:0] mem  [0:DEPTH-1];
  logic [PTR_W-1:0]  head;
  logic [PTR_W-1:0]  tail;
  logic [PTR_W:0]    cnt;

  assign full    = (cnt == DEPTH);
  assign empty   = (cnt == '0);
  assign dst_data = mem[head];
  assign cnt_out  = cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      head <= '0;
      tail <= '0;
      cnt  <= '0;
    end else if (srst) begin
      head <= '0;
      tail <= '0;
      cnt  <= '0;
    end else begin
      if (src_valid) begin
        mem[tail] <= src_data;
        tail      <= tail + 1'b1;
      end
      if (dst_ready)
        head <= head + 1'b1;
      unique case ({src_valid, dst_ready})
        2'b10:   cnt <= cnt + 1'b1;
        2'b01:   cnt <= cnt - 1'b1;
        default: ;
      endcase
    end
  end

endmodule

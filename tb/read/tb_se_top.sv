// tb_se_top.sv — integration testbench, Version 0
//
// In V0 there is no se_top.sv yet (that comes in V3).
// This file is a template/placeholder that currently just
// re-runs the read stream test at the integration level.
//
// V3: replace dut instantiation with se_top (2 read + 1 write stream).
// V4: add jacobi-2d sliding window test.
//
// Purpose now: confirm that all modules compile and connect together,
// and give you a GTKWave VCD that shows the complete signal hierarchy
// in one place for your block diagram verification.

`timescale 1ns/1ps
import se_pkg::*;

module tb_se_top;

  // ── Clock ─────────────────────────────────────────────────────────────────
  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  // ── Fake L2 ───────────────────────────────────────────────────────────────
  logic [7:0] l2_mem [0:65535];

  // ── Signals ───────────────────────────────────────────────────────────────
  stream_desc_t desc;
  logic         start;
  logic         done;
  logic [31:0]  mem_addr;
  logic [31:0]  mem_rdata;
  logic         pop_req;
  logic [31:0]  pop_data;
  logic         pop_valid;

  // ── DUT: se_read_stream (placeholder for se_top in V3+) ──────────────────
  se_read_stream_top #(.DATA_W(32)) dut (
    .clk        (clk),
    .rst_n      (rst_n),
    .desc       (desc),
    .start      (start),
    .done       (done),
    .mem_addr   (mem_addr),
    .mem_rdata  (mem_rdata),
    .mem_rvalid (1'b1),     // 0-latency model: response always valid
    .pop_req    (pop_req),
    .pop_data   (pop_data),
    .pop_valid  (pop_valid)
  );

  assign mem_rdata = {l2_mem[mem_addr+3],
                      l2_mem[mem_addr+2],
                      l2_mem[mem_addr+1],
                      l2_mem[mem_addr+0]};

  // ── Helpers ───────────────────────────────────────────────────────────────
  task write_float(input int addr, input logic [31:0] bits);
    l2_mem[addr+0] = bits[7:0];
    l2_mem[addr+1] = bits[15:8];
    l2_mem[addr+2] = bits[23:16];
    l2_mem[addr+3] = bits[31:24];
  endtask

  // ── Main ──────────────────────────────────────────────────────────────────
  initial begin
    $dumpfile("sim/tb_se_top.vcd");
    $dumpvars(0, tb_se_top);

    for (int i = 0; i < 65536; i++) l2_mem[i] = 8'h00;
    write_float(0,  32'h3F800000);  // 1.0
    write_float(4,  32'h40000000);  // 2.0
    write_float(8,  32'h40400000);  // 3.0
    write_float(12, 32'h40800000);  // 4.0
    write_float(16, 32'h40A00000);  // 5.0
    write_float(20, 32'h40C00000);  // 6.0
    write_float(24, 32'h40E00000);  // 7.0
    write_float(28, 32'h41000000);  // 8.0

    desc.base_addr    = 0;
    desc.element_size = 32;
    desc.dim          = 1;
    desc.bound[0]     = 8;
    desc.bound[1]     = 0; desc.bound[2] = 0;
    desc.stride[0]    = 4;
    desc.stride[1]    = 0; desc.stride[2] = 0;
    desc.k_rows       = 1; desc.k_cols = 1;
    desc.reuse_dim    = 3;

    rst_n = 0; start = 0; pop_req = 0;
    repeat(4) @(posedge clk);
    @(posedge clk); rst_n = 1;
    repeat(2) @(posedge clk);

    @(posedge clk); start = 1;
    @(posedge clk); start = 0;
    pop_req = 1;

    // Run for 50 cycles — open tb_se_top.vcd in GTKWave to inspect
    repeat(50) @(posedge clk);

    $display("Integration run complete — check tb_se_top.vcd in GTKWave");
    $display("done = %0b after 50 cycles", done);
    $finish;
  end

endmodule

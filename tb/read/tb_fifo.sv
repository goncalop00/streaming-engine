// tb_fifo.sv — Version 1
// FIFO is unchanged from V0. This file is identical — carried over as-is.
// Included so every version has a complete, self-contained test directory.

`timescale 1ns/1ps
import se_pkg::*;

module tb_fifo;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  logic        src_valid;
  logic [31:0] src_data;
  logic        srst;
  logic        dst_ready;
  logic [31:0] dst_data;
  logic        full;
  logic        empty;

  se_fifo #(.DATA_W(32)) dut (
    .clk(clk),  .rst_n(rst_n), .srst(srst),
    .src_valid(src_valid), .src_data(src_data),
    .dst_ready(dst_ready), .dst_data(dst_data),
    .full(full),           .empty(empty)
  );

  int pass_count = 0;
  int fail_count = 0;

  task check(input string label, input logic got, input logic exp);
    if (got === exp) begin $display("[PASS] %s", label); pass_count++; end
    else begin $display("[FAIL] %s: exp %0b got %0b", label, exp, got); fail_count++; end
  endtask

  task check_val(input string label, input logic [31:0] got, input logic [31:0] exp);
    if (got === exp) begin $display("[PASS] %s = 0x%08X", label, got); pass_count++; end
    else begin $display("[FAIL] %s: exp 0x%08X got 0x%08X", label, exp, got); fail_count++; end
  endtask

  initial begin
    $dumpfile("sim/tb_fifo.vcd");
    $dumpvars(0, tb_fifo);

    src_valid = 0; src_data = 0; srst = 0; dst_ready = 0; rst_n = 0;
    repeat(4) @(posedge clk);
    @(posedge clk); rst_n = 1; @(posedge clk); #1;

    $display("\n--- Test 1: fill then drain ---");
    for (int i = 0; i < FIFO_DEPTH; i++) begin
      src_valid = 1; src_data = 32'(i + 1);
      @(posedge clk); #1;
    end
    src_valid = 0; @(posedge clk); #1;
    check($sformatf("full after %0d pushes",  FIFO_DEPTH), full,  1'b1);
    check($sformatf("empty after %0d pushes", FIFO_DEPTH), empty, 1'b0);

    for (int i = 0; i < FIFO_DEPTH; i++) begin
      check_val($sformatf("pop[%0d]", i), dst_data, 32'(i + 1));
      dst_ready = 1; @(posedge clk); #1; dst_ready = 0;
    end
    check($sformatf("empty after %0d pops", FIFO_DEPTH), empty, 1'b1);
    check($sformatf("full after %0d pops",  FIFO_DEPTH), full,  1'b0);

    $display("\n--- Test 2: concurrent push and pop ---");
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'(i + 10);
      @(posedge clk); #1;
    end
    src_valid = 0; @(posedge clk); #1;

    for (int i = 0; i < 4; i++) begin
      check_val($sformatf("concurrent pop[%0d]", i), dst_data, 32'(i + 10));
      src_valid = 1; src_data = 32'(i + 20); dst_ready = 1;
      @(posedge clk); #1;
    end
    src_valid = 0; dst_ready = 0; @(posedge clk); #1;
    check("not empty after concurrent", empty, 1'b0);
    check("not full after concurrent",  full,  1'b0);

    $display("\n--- Test 3: srst (synchronous flush) ---");
    // Fill FIFO to 5 entries, then assert srst for one cycle.
    // Verify: empty=1, full=0 immediately after srst.
    // Then push 2 more entries and verify they read back correctly
    // (proving head/tail reset to 0, not left at stale positions).
    for (int i = 0; i < 5; i++) begin
      src_valid = 1; src_data = 32'(i + 100);
      @(posedge clk); #1;
    end
    src_valid = 0; @(posedge clk); #1;
    check("not empty before srst", empty, 1'b0);
    // Assert srst for one cycle
    srst = 1; @(posedge clk); #1; srst = 0;
    check("empty after srst",  empty, 1'b1);
    check("not full after srst", full, 1'b0);
    // Push 2 fresh entries — should land at head=0, tail=0 (reset positions)
    src_valid = 1; src_data = 32'hAA; @(posedge clk); #1;
    src_valid = 1; src_data = 32'hBB; @(posedge clk); #1;
    src_valid = 0; @(posedge clk); #1;
    check_val("srst pop[0]", dst_data, 32'hAA);
    dst_ready = 1; @(posedge clk); #1; dst_ready = 0;
    check_val("srst pop[1]", dst_data, 32'hBB);
    dst_ready = 1; @(posedge clk); #1; dst_ready = 0;
    check("empty after srst drain", empty, 1'b1);

    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule

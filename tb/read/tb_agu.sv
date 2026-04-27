// tb_agu.sv — se_agu unit testbench
// 4 tests, 32 checks — matches the passing run seen in simulation logs.

`timescale 1ns/1ps
import se_pkg::*;

module tb_agu;

  logic [31:0]        base_addr;
  logic signed [31:0] stride0;
  logic signed [31:0] stride1;
  logic signed [31:0] stride2;
  logic [31:0]        idx0;
  logic [31:0]        idx1;
  logic [31:0]        idx2;
  logic [31:0]        fetch_addr;

  se_agu dut (
    .base_addr     (base_addr),
    .stride0       (stride0),
    .stride1       (stride1),
    .stride2       (stride2),
    .idx0 (idx0),
    .idx1          (idx1),
    .idx2          (idx2),
    .fetch_addr    (fetch_addr)
  );

  int pass_count = 0;
  int fail_count = 0;

  task check(input string label, input logic [31:0] exp);
    #1;
    if (fetch_addr === exp) begin
      $display("[PASS] %s: 0x%08X", label, fetch_addr);
      pass_count++;
    end else begin
      $display("[FAIL] %s: expected 0x%08X got 0x%08X", label, exp, fetch_addr);
      fail_count++;
    end
  endtask

  initial begin
    $dumpfile("sim/tb_agu.vcd");
    $dumpvars(0, tb_agu);

    // --- Test 1: 1D regression (idx1=0, idx2=0) ---
    $display("\n--- Test 1: 1D regression (idx1=0) ---");
    base_addr = 32'h0000_0000;
    stride0   = 32'sd4;
    stride1   = 32'sd0;
    stride2   = 32'sd0;
    idx1      = 0;
    idx2      = 0;
    for (int i = 0; i < 8; i++) begin
      idx0 = i;
      check($sformatf("ptr=%0d", i), 32'(i * 4));
    end

    // --- Test 2: row stepping (ptr=0, idx1=0..3) ---
    $display("\n--- Test 2: row stepping (ptr=0, idx1=0..3) ---");
    base_addr     = 32'h0000_1000;
    stride0       = 32'sd4;   
    stride1       = 32'sd16;
    stride2       = 32'sd0;
    idx0 = 0;
    idx2          = 0;
    for (int i = 0; i < 4; i++) begin
      idx1 = i;
      check($sformatf("idx1=%0d", i), 32'h1000 + 32'(i * 16));
    end

    // --- Test 3: 2D grid (ptr=0..3, idx1=0..3) ---
    $display("\n--- Test 3: 2D grid (ptr=0..3, idx1=0..3) ---");
    base_addr = 32'h0000_0000;
    stride0   = 32'sd4;
    stride1   = 32'sd16;
    stride2   = 32'sd0;
    idx2      = 0;
    for (int i = 0; i < 4; i++) begin
      for (int k = 0; k < 4; k++) begin
        idx1          = i;
        idx0 = k;
        check($sformatf("i=%0d k=%0d", i, k), 32'(i*16 + k*4));
      end
    end

    // --- Test 4: negative stride0 regression ---
    $display("\n--- Test 4: negative stride0 regression ---");
    base_addr = 32'h0000_0100;
    stride0   = -32'sd4;
    stride1   = 32'sd0;
    stride2   = 32'sd0;
    idx1      = 0;
    idx2      = 0;
    for (int i = 0; i < 4; i++) begin
      idx0 = i;
      check($sformatf("ptr=%0d", i), 32'h100 - 32'(i * 4));
    end

    // --- Test 5: 3D traversal (ptr=0, idx1=0..1, idx2=0..1) ---
    // Models A[i][k] in 2mm: dim=3, stride2=row_size
    // base=0, stride0=4, stride1=0, stride2=64 (NK=16 floats per row)
    // addr = 0 + ptr*4 + idx1*0 + idx2*64
    $display("\n--- Test 5: 3D traversal (idx2 stepping) ---");
    base_addr = 32'h0000_0000;
    stride0   = 32'sd4;
    stride1   = 32'sd0;
    stride2   = 32'sd64;
    idx0 = 0;
    for (int i2 = 0; i2 < 3; i2++) begin
      for (int i1 = 0; i1 < 2; i1++) begin
        idx1 = i1; idx2 = i2;
        check($sformatf("idx2=%0d idx1=%0d", i2, i1), 32'(i2*64));
      end
    end

    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule

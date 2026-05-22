// tb_read_stream.sv — Version 2 (V2 tests appended, T1–T20 unchanged)
//
// Infrastructure fixes vs previous version:
//   - collect: split count++ from exp[count] — no evaluation-order dependence
//   - check_done: polls with timeout instead of fixed repeat(3)
//   - T2: now calls check_done
//   - desc.stride[2] = 0 set explicitly in all tests (new AGU port)
//   - set_default_desc() task centralises descriptor initialisation
//
// Tests 1-7: regression from V0/V1 (kept, index bug fixed in collect)
// Tests 8-13: corner cases and boundary conditions
// Tests 14-17: reset behaviour and mem_addr verification
// Tests 18-20: intermittent pop, backpressure at dim1, backpressure in 3D
// Tests 21-23: V2 reuse path (reuse_dim=1)
//   T21: 2mm A-stream — fetch row once, replay 3 times, correct data order
//   T22: reuse with backpressure mid-replay — no data lost or skipped
//   T23: performance counter values after a clean reuse run

`timescale 1ns/1ps
import se_pkg::*;

module tb_read_stream;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  logic [7:0] l2_mem [0:65535];

  stream_desc_t desc;
  logic         start;
  logic         done;
  logic [31:0]  mem_addr;
  logic [31:0]  mem_rdata;
  logic         pop_req;
  logic [31:0]  pop_data;
  logic         pop_valid;

  se_read_stream_top #(.DATA_W(32)) dut (
    .clk(clk), .rst_n(rst_n), .desc(desc),
    .start(start), .done(done),
    .mem_addr(mem_addr), .mem_rdata(mem_rdata),
    .mem_rvalid(1'b1),  // 0-latency model: response always valid
    .pop_req(pop_req), .pop_data(pop_data), .pop_valid(pop_valid)
  );

  assign mem_rdata = {l2_mem[mem_addr+3], l2_mem[mem_addr+2],
                      l2_mem[mem_addr+1], l2_mem[mem_addr+0]};

  // ── Protocol watchdog ─────────────────────────────────────────────────────
  always @(posedge clk) begin
    if (rst_n) begin
      if (dut.u_fifo.src_valid && dut.u_fifo.full)
        $fatal(1, "[PROTOCOL] FIFO push while full at time %0t", $time);
      if (!dut.stream_en && mem_addr !== '0)
        $fatal(1, "[PROTOCOL] mem_addr=0x%08X while stream_en=0 at time %0t",
               mem_addr, $time);
      if (dut.rb_dst_valid && dut.fifo_full)
        $fatal(1, "[PROTOCOL] dst_valid while fifo_full at time %0t", $time);
    end
  end

  // ── Helpers ───────────────────────────────────────────────────────────────
  int pass_count = 0;
  int fail_count = 0;
  int test_id    = 0;

  task write_float(input int addr, input logic [31:0] bits);
    l2_mem[addr+0] = bits[7:0];  l2_mem[addr+1] = bits[15:8];
    l2_mem[addr+2] = bits[23:16]; l2_mem[addr+3] = bits[31:24];
  endtask

  task check_val(input string label, input logic [31:0] got, input logic [31:0] exp);
    if (got === exp) begin
      $display("[PASS] %s = 0x%08X", label, got); pass_count++;
    end else begin
      $display("[FAIL] %s: expected 0x%08X got 0x%08X", label, exp, got); fail_count++;
    end
  endtask

  task check32(input string label, input logic [31:0] got, input logic [31:0] exp);
    if (got === exp) begin
      $display("[PASS] %s = %0d", label, got); pass_count++;
    end else begin
      $display("[FAIL] %s: expected %0d got %0d", label, exp, got); fail_count++;
    end
  endtask

  task check_done(input string label, input int timeout = 10);
    for (int i = 0; i < timeout; i++) begin
      @(posedge clk); #1;
      if (done) begin
        $display("[PASS] %s: done asserted after %0d cycles", label, i+1);
        pass_count++;
        return;
      end
    end
    $display("[FAIL] %s: done not asserted within %0d cycles", label, timeout);
    fail_count++;
  endtask

  task do_reset();
    rst_n = 0; start = 0; pop_req = 0;
    repeat(4) @(posedge clk); #1;
    rst_n = 1;
    repeat(2) @(posedge clk); #1;
  endtask

  task set_default_desc();
    desc.base_addr    = 0;
    desc.element_size = 32;
    desc.dim          = 1;
    desc.bound[0]     = 8; desc.bound[1] = 0; desc.bound[2] = 0;
    desc.stride[0]    = 4; desc.stride[1] = 0; desc.stride[2] = 0;
    desc.k_rows       = 1; desc.k_cols   = 1;
    desc.reuse_dim    = MAX_DIM;
  endtask

  task automatic addr_check(
    input logic [31:0] exp_addrs[],
    input int          n,
    input string       tag,
    input int          timeout
  );
    int          idx;
    var logic [31:0] prev_addr;
    idx      = 0;
    prev_addr = '1;
    for (int cyc = 0; cyc < timeout && idx < n; cyc++) begin
      if (dut.stream_en && mem_addr !== prev_addr) begin
        if (mem_addr !== exp_addrs[idx]) begin
          $display("[FAIL] %s addr[%0d]: expected 0x%08X got 0x%08X",
                   tag, idx, exp_addrs[idx], mem_addr);
          fail_count++;
        end else begin
          $display("[PASS] %s addr[%0d] = 0x%08X", tag, idx, mem_addr);
          pass_count++;
        end
        prev_addr = mem_addr;
        idx++;
      end
      @(posedge clk); #1;
    end
    if (idx < n) begin
      $display("[FAIL] %s: only saw %0d/%0d addresses", tag, idx, n);
      fail_count++;
    end
  endtask

  task automatic collect(
    input int          n,
    input logic [31:0] exp[],
    input string       tag,
    input int          timeout
  );
    int count; count = 0;
    for (int cyc = 0; cyc < timeout && count < n; cyc++) begin
      if (pop_valid) begin
        check_val($sformatf("%s[%0d]", tag, count), pop_data, exp[count]);
        count++;
      end
      @(posedge clk); #1;
    end
    if (count < n) begin
      $display("[FAIL] %s: only %0d/%0d elements received", tag, count, n);
      fail_count++;
    end
  endtask

  // ── Test data ─────────────────────────────────────────────────────────────
  localparam logic [31:0] D8[8] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000, 32'h40E00000, 32'h41000000
  };
  localparam logic [31:0] D16[16] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000, 32'h40E00000, 32'h41000000,
    32'h41100000, 32'h41200000, 32'h41300000, 32'h41400000,
    32'h41500000, 32'h41600000, 32'h41700000, 32'h41800000
  };
  localparam logic [31:0] DSPARSE[4] = '{
    32'h41200000, 32'h41A00000, 32'h41F00000, 32'h42200000
  };
  localparam logic [31:0] D4x4[16] = '{
    32'h00000000, 32'h3F800000, 32'h40000000, 32'h40400000,
    32'h40800000, 32'h40A00000, 32'h40C00000, 32'h40E00000,
    32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000,
    32'h41400000, 32'h41500000, 32'h41600000, 32'h41700000
  };
  localparam logic [31:0] D4x4_REV[16] = '{
    32'h41400000, 32'h41500000, 32'h41600000, 32'h41700000,
    32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000,
    32'h40800000, 32'h40A00000, 32'h40C00000, 32'h40E00000,
    32'h00000000, 32'h3F800000, 32'h40000000, 32'h40400000
  };
  localparam logic [31:0] D4x4_ROW0[4] = '{
    32'h00000000, 32'h3F800000, 32'h40000000, 32'h40400000
  };
  localparam logic [31:0] D2x2x2[8] = '{
    32'h3F800000, 32'h40000000,
    32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000,
    32'h40E00000, 32'h41000000
  };

  localparam int BASE_4x4 = 32'h1000;
  localparam int BASE_3D  = 32'h3000;

  // V2 test data: 4-element row used for reuse tests.
  // Layout at BASE_REUSE: A[0][0..3] = {1.0, 2.0, 3.0, 4.0}
  // With reuse_dim=1, bound={4,4}: fetched once, replayed 3 times.
  // Expected output: row repeated 4 times = 16 elements total.
  localparam int BASE_REUSE = 32'h4000;
  localparam logic [31:0] DROW[4] = '{
    32'h3F800000,   // 1.0
    32'h40000000,   // 2.0
    32'h40400000,   // 3.0
    32'h40800000    // 4.0
  };
  // 16-element expected output: DROW repeated 4 times
  // fetch pass (idx1=0) + replay passes (idx1=1,2,3)
  localparam logic [31:0] DREUSE16[16] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,   // fetch
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,   // replay 1
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,   // replay 2
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000    // replay 3
  };

  // ── Main ──────────────────────────────────────────────────────────────────
  initial begin
    $dumpfile("sim/tb_read_stream.vcd");
    $dumpvars(0, tb_read_stream);

    for (int i = 0; i < 65536; i++) l2_mem[i] = 8'h00;

    for (int i = 0; i < 8;  i++) write_float(i*4,           D8[i]);
    for (int i = 0; i < 16; i++) write_float(32'h100 + i*4, D16[i]);
    write_float(32'h2000, DSPARSE[0]); write_float(32'h2008, DSPARSE[1]);
    write_float(32'h2010, DSPARSE[2]); write_float(32'h2018, DSPARSE[3]);
    for (int i = 0; i < 16; i++) write_float(BASE_4x4 + i*4, D4x4[i]);
    for (int i = 0; i < 8;  i++) write_float(BASE_3D  + i*4, D2x2x2[i]);
    // V2 test data: 4-element row at BASE_REUSE
    for (int i = 0; i < 4;  i++) write_float(BASE_REUSE + i*4, DROW[i]);

    // ── Test 1: continuous pop ─────────────────────────────────────────────
    test_id = 1;
    $display("\n--- Test 1: continuous pop ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(8, D8, "T1", 30); pop_req = 0;
    check_done("T1");

    // ── Test 2: backpressure ───────────────────────────────────────────────
    test_id = 2;
    $display("\n--- Test 2: backpressure ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 0; repeat(11) @(posedge clk); @(negedge clk); pop_req = 1; #1;
    collect(8, D8, "T2", 40); pop_req = 0;
    check_done("T2");

    // ── Test 3: single element ────────────────────────────────────────────
    test_id = 3;
    $display("\n--- Test 3: single element ---");
    do_reset(); set_default_desc(); desc.bound[0] = 1;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin logic [31:0] e[1]; e[0] = 32'h3F800000; collect(1, e, "T3", 20); end
    pop_req = 0; check_done("T3");

    // ── Test 4: 16 elements, FIFO fills mid-fetch ────────────────────────
    test_id = 4;
    $display("\n--- Test 4: 16 elements, FIFO fills mid-fetch ---");
    do_reset(); set_default_desc();
    desc.base_addr = 32'h100; desc.bound[0] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 0; repeat(10) @(posedge clk); #1;
    @(negedge clk); pop_req = 1; #1;
    collect(16, D16, "T4", 80); pop_req = 0;
    check_done("T4");

    // ── Test 5: sparse access (stride=8) ─────────────────────────────────
    test_id = 5;
    $display("\n--- Test 5: sparse access (stride=8) ---");
    do_reset(); set_default_desc();
    desc.base_addr = 32'h2000; desc.bound[0] = 4; desc.stride[0] = 8;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(4, DSPARSE, "T5", 20); pop_req = 0;
    check_done("T5");

    // ── Test 6: 4x4 matrix, continuous pop ───────────────────────────────
    test_id = 6;
    $display("\n--- Test 6: 4x4 matrix, continuous pop ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4; desc.dim = 2;
    desc.bound[0] = 4; desc.bound[1] = 4;
    desc.stride[0] = 4; desc.stride[1] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(16, D4x4, "T6", 100); pop_req = 0;
    check_done("T6");

    // ── Test 7: 4x4 matrix, backpressure across row boundary ─────────────
    test_id = 7;
    $display("\n--- Test 7: 4x4 matrix, backpressure across row boundary ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4; desc.dim = 2;
    desc.bound[0] = 4; desc.bound[1] = 4;
    desc.stride[0] = 4; desc.stride[1] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 200 && count < 16; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T7[%0d]", count), pop_data, D4x4[count]);
          count++;
          if (count == 6) begin
            pop_req = 0;
            repeat(8) @(posedge clk); #1;
            pop_req = 1;
            continue;
          end
        end
        @(posedge clk); #1;
      end
      if (count < 16) begin $display("[FAIL] T7: only %0d/16", count); fail_count++; end
    end
    pop_req = 0;
    check_done("T7");

    // ── Test 8: hardware re-arm ───────────────────────────────────────────
    test_id = 8;
    $display("\n--- Test 8: hardware re-arm (rst_n, no desc rewrite) ---");
    do_reset();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(16, D4x4, "T8", 100); pop_req = 0;
    check_done("T8");

    // ── Test 9: negative stride1 ──────────────────────────────────────────
    test_id = 9;
    $display("\n--- Test 9: negative stride1 (reverse rows) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4 + 32'h30;
    desc.dim       = 2;
    desc.bound[0]  = 4; desc.bound[1] = 4;
    desc.stride[0] = 4; desc.stride[1] = -16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(16, D4x4_REV, "T9", 100); pop_req = 0;
    check_done("T9");

    // ── Test 10: 3D descriptor ────────────────────────────────────────────
    test_id = 10;
    $display("\n--- Test 10: 3D descriptor (dim=3) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_3D;
    desc.dim       = 3;
    desc.bound[0]  = 2; desc.bound[1] = 2; desc.bound[2] = 2;
    desc.stride[0] = 4; desc.stride[1] = 8; desc.stride[2] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(8, D2x2x2, "T10", 60); pop_req = 0;
    check_done("T10");

    // ── Test 11: dim=2, bound[1]=1 ───────────────────────────────────────
    test_id = 11;
    $display("\n--- Test 11: dim=2, bound[1]=1 (single row) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4;
    desc.dim       = 2;
    desc.bound[0]  = 4; desc.bound[1] = 1;
    desc.stride[0] = 4; desc.stride[1] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(4, D4x4_ROW0, "T11", 30); pop_req = 0;
    check_done("T11");

    // ── Test 12: pop_req before start ────────────────────────────────────
    test_id = 12;
    $display("\n--- Test 12: pop_req before start ---");
    do_reset(); set_default_desc();
    pop_req = 1;
    repeat(3) @(posedge clk); #1;
    if (pop_valid) begin
      $display("[FAIL] T12: pop_valid high before start"); fail_count++;
    end else begin
      $display("[PASS] T12: pop_valid correctly 0 before start"); pass_count++;
    end
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    collect(8, D8, "T12_data", 30); pop_req = 0;
    check_done("T12");

    // ── Test 13: stall at exactly the last element ────────────────────────
    test_id = 13;
    $display("\n--- Test 13: stall at last element ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 100 && count < 8; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T13[%0d]", count), pop_data, D8[count]);
          count++;
          if (count == 7) begin
            pop_req = 0;
            repeat(5) @(posedge clk); #1;
            pop_req = 1;
            continue;
          end
        end
        @(posedge clk); #1;
      end
      if (count < 8) begin $display("[FAIL] T13: only %0d/8", count); fail_count++; end
    end
    pop_req = 0;
    check_done("T13");

    // ── Test 14: rst_n during ACTIVE ─────────────────────────────────────
    test_id = 14;
    $display("\n--- Test 14: rst_n during ACTIVE ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    repeat(4) @(posedge clk); #1;
    rst_n = 0;
    repeat(2) @(posedge clk); #1;
    rst_n = 1;
    @(posedge clk); #1;
    if (done) begin
      $display("[FAIL] T14: done asserted after reset"); fail_count++;
    end else begin
      $display("[PASS] T14: done correctly 0 after reset"); pass_count++;
    end
    if (pop_valid) begin
      $display("[FAIL] T14: pop_valid asserted after reset"); fail_count++;
    end else begin
      $display("[PASS] T14: pop_valid correctly 0 after reset"); pass_count++;
    end
    if (mem_addr !== '0) begin
      $display("[FAIL] T14: mem_addr=0x%08X after reset", mem_addr); fail_count++;
    end else begin
      $display("[PASS] T14: mem_addr correctly 0 after reset"); pass_count++;
    end
    repeat(2) @(posedge clk); #1;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(8, D8, "T14_restart", 40); pop_req = 0;
    check_done("T14");

    // ── Test 15: start pulse during ACTIVE ────────────────────────────────
    test_id = 15;
    $display("\n--- Test 15: start during ACTIVE ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    repeat(3) @(posedge clk); #1;
    start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1; collect(8, D8, "T15", 40); pop_req = 0;
    check_done("T15");

    // ── Test 16: mem_addr sequence verification ────────────────────────────
    test_id = 16;
    $display("\n--- Test 16: mem_addr sequence (4x4 matrix) ---");
    begin
      logic [31:0] exp_addrs[16];
      for (int i = 0; i < 4; i++)
        for (int k = 0; k < 4; k++)
          exp_addrs[i*4 + k] = 32'(BASE_4x4 + i*16 + k*4);

      do_reset(); set_default_desc();
      desc.base_addr = BASE_4x4; desc.dim = 2;
      desc.bound[0] = 4; desc.bound[1] = 4;
      desc.stride[0] = 4; desc.stride[1] = 16;
      @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
      pop_req = 1;
      fork
        addr_check(exp_addrs, 16, "T16", 100);
        collect(16, D4x4, "T16_data", 100);
      join
      pop_req = 0;
      check_done("T16");
    end

    // ── Test 17: software re-arm ──────────────────────────────────────────
    test_id = 17;
    $display("\n--- Test 17: software re-arm (start, no rst_n) ---");
    do_reset(); set_default_desc();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    begin
      int drained;
      drained = 0;
      pop_req = 1;
      for (int cyc = 0; cyc < 30 && drained < 4; cyc++) begin
        if (pop_valid) drained++;
        @(posedge clk); #1;
      end
      pop_req = 0;
    end
    repeat(6) @(posedge clk); #1;
    check_done("T17_first_run");
    if (dut.u_fifo.cnt == 0) begin
      $display("[INFO] T17: FIFO already empty before re-arm");
    end else begin
      $display("[PASS] T17: FIFO has %0d stale elements before re-arm",
               dut.u_fifo.cnt);
      pass_count++;
    end
    @(posedge clk); #1; start = 1;
    @(posedge clk); #1; start = 0;
    if (dut.u_fifo.cnt !== 0) begin
      $display("[FAIL] T17: FIFO not empty after srst (cnt=%0d)", dut.u_fifo.cnt);
      fail_count++;
    end else begin
      $display("[PASS] T17: FIFO correctly empty after srst"); pass_count++;
    end
    @(posedge clk); #1;
    if (done) begin
      $display("[FAIL] T17: done still asserted after re-arm"); fail_count++;
    end else begin
      $display("[PASS] T17: done correctly deasserted after re-arm"); pass_count++;
    end
    @(negedge clk); pop_req = 1; #1;
    collect(8, D8, "T17", 60); pop_req = 0;
    check_done("T17");

    // ── Test 18: intermittent pop_req toggling (2D run) ─────────────────
    test_id = 18;
    $display("\n--- Test 18: intermittent pop_req toggle (2D) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4; desc.dim = 2;
    desc.bound[0] = 4; desc.bound[1] = 4;
    desc.stride[0] = 4; desc.stride[1] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    begin
      int count; int toggle_cyc;
      count = 0; toggle_cyc = 0;
      @(negedge clk); pop_req = 1; #1;
      for (int cyc = 0; cyc < 300 && count < 16; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T18[%0d]", count), pop_data, D4x4[count]);
          count++;
        end
        @(posedge clk); #1;
        toggle_cyc++;
        if (toggle_cyc >= 3) begin
          pop_req = ~pop_req;
          toggle_cyc = 0;
        end
      end
      if (count < 16) begin
        $display("[FAIL] T18: only %0d/16 elements received", count);
        fail_count++;
      end
    end
    pop_req = 0;
    check_done("T18");

    // ── Test 19: backpressure at dim1 boundary ────────────────────────────
    test_id = 19;
    $display("\n--- Test 19: backpressure at dim1 boundary ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_4x4; desc.dim = 2;
    desc.bound[0] = 4; desc.bound[1] = 4;
    desc.stride[0] = 4; desc.stride[1] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 300 && count < 16; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T19[%0d]", count), pop_data, D4x4[count]);
          count++;
          if (count == 3) begin
            pop_req = 0;
            repeat(6) @(posedge clk); #1;
            pop_req = 1;
            continue;
          end
        end
        @(posedge clk); #1;
      end
      if (count < 16) begin
        $display("[FAIL] T19: only %0d/16 received", count); fail_count++;
      end
    end
    pop_req = 0;
    check_done("T19");

    // ── Test 20: backpressure in 3D at dim1 boundary ─────────────────────
    test_id = 20;
    $display("\n--- Test 20: backpressure in 3D at dim1 boundary ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_3D;
    desc.dim       = 3;
    desc.bound[0]  = 2; desc.bound[1] = 2; desc.bound[2] = 2;
    desc.stride[0] = 4; desc.stride[1] = 8; desc.stride[2] = 16;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 200 && count < 8; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T20[%0d]", count), pop_data, D2x2x2[count]);
          count++;
          if (count == 2 || count == 6) begin
            pop_req = 0;
            repeat(6) @(posedge clk); #1;
            pop_req = 1;
            continue;
          end
        end
        @(posedge clk); #1;
      end
      if (count < 8) begin
        $display("[FAIL] T20: only %0d/8 received", count); fail_count++;
      end
    end
    pop_req = 0;
    check_done("T20");

    // ═══════════════════════════════════════════════════════════════════════
    // V2 Tests — reuse path (reuse_dim=1, dim=2, stride[1]=0)
    //
    // Descriptor models A[i][k] in 2mm (simplified, 4×4):
    //   dim=2, bound={4,4}, stride={4,0}, reuse_dim=1
    //   Fetch: idx1=0 → reads DROW[0..3] from L2
    //   Replay: idx1=1,2,3 → serves DROW from reuse_buf, no L2 access
    //   Output: DROW × 4 = 16 elements in order
    //
    // mem_addr during replay: base_addr + 0*4 + idx1*0 = base_addr (frozen).
    // The protocol watchdog passes: stream_en=1 throughout (done fires only
    // after all_done_r which waits for last replay element).
    // ═══════════════════════════════════════════════════════════════════════

    // ── Test 21: 2mm A-stream — fetch once, replay 3 times ───────────────
    // Verifies end-to-end data correctness through the full fetch→replay→FIFO
    // pipeline. All 16 expected elements must arrive at pop_data in order.
    // done must assert after the last replay element, not after the fetch.
    test_id = 21;
    $display("\n--- Test 21: 2mm A-stream (fetch once, replay 3x) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_REUSE;
    desc.dim       = 2;
    desc.bound[0]  = 4;  desc.bound[1]  = 4;
    desc.stride[0] = 4;  desc.stride[1] = 0;
    desc.reuse_dim = 1;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    // Raise pop_req on negedge — same timing fix as T2/T17.
    @(negedge clk); pop_req = 1; #1;
    collect(16, DREUSE16, "T21", 60);
    pop_req = 0;
    // done fires after last replay (all_done_r), not after fetch (fetch_complete).
    // Timeout generous: 4 fetch + 12 replay + 2 FSM latency = 18 minimum.
    check_done("T21", 20);

    // ── Test 22: reuse with backpressure mid-replay ───────────────────────
    // Stall after 6 elements (2 from fetch + 4 from replay row 1).
    // Verifies replay_ptr freezes at the stall position and resumes correctly —
    // no element is repeated, skipped, or served from the wrong buffer slot.
    // The expected sequence is identical to T21: DROW × 4.
    test_id = 22;
    $display("\n--- Test 22: reuse backpressure mid-replay ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_REUSE;
    desc.dim       = 2;
    desc.bound[0]  = 4;  desc.bound[1]  = 4;
    desc.stride[0] = 4;  desc.stride[1] = 0;
    desc.reuse_dim = 1;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    pop_req = 1;
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 200 && count < 16; cyc++) begin
        if (pop_valid) begin
          check_val($sformatf("T22[%0d]", count), pop_data, DREUSE16[count]);
          count++;
          // Stall after element 6 (replay_ptr=2 in row 1 replay)
          if (count == 6) begin
            pop_req = 0;
            repeat(8) @(posedge clk); #1;
            pop_req = 1;
            continue;
          end
        end
        @(posedge clk); #1;
      end
      if (count < 16) begin
        $display("[FAIL] T22: only %0d/16 received", count); fail_count++;
      end
    end
    pop_req = 0;
    check_done("T22", 20);

    // ── Test 23: performance counter values ───────────────────────────────
    // Clean run (do_reset clears perf via rst_n). No stalls (pop_req=1).
    // After done:
    //   fetch_count        = 4    (one row × 4 elements)
    //   replay_count       = 12   (3 replay passes × 4 elements)
    //   active_cycles      = 16   (fetch + replay, no stalls)
    //   fetch_stall_cycles = 0    (FIFO never full with pop_req=1)
    //   replay_stall_cycles= 0    (same reason)
    //   stream_done_count  = 1    (one stream completed)
    //   start_count        = 1    (one start pulse)
    // Derived (offline): reuse_eff = 12/4 = 3.0, MR = 16/4 = 4.0
    test_id = 23;
    $display("\n--- Test 23: performance counters (reuse_dim=1, 4x4) ---");
    do_reset(); set_default_desc();   // rst_n resets perf counters
    desc.base_addr = BASE_REUSE;
    desc.dim       = 2;
    desc.bound[0]  = 4;  desc.bound[1]  = 4;
    desc.stride[0] = 4;  desc.stride[1] = 0;
    desc.reuse_dim = 1;
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    @(negedge clk); pop_req = 1; #1;
    collect(16, DREUSE16, "T23_data", 60);
    pop_req = 0;
    check_done("T23", 20);
    // One extra cycle to let the last NBA settle before reading counters
    @(posedge clk); #1;
    check32("T23 fetch_count",         dut.u_rb.perf.fetch_count,         32'd4);
    check32("T23 replay_count",        dut.u_rb.perf.replay_count,        32'd12);
    check32("T23 active_cycles",       dut.u_rb.perf.active_cycles,       32'd16);
    check32("T23 fetch_stall_cycles",  dut.u_rb.perf.fetch_stall_cycles,  32'd0);
    check32("T23 replay_stall_cycles", dut.u_rb.perf.replay_stall_cycles,32'd0);
    check32("T23 stream_done_count",   dut.u_rb.perf.stream_done_count,   32'd1);
    check32("T23 start_count",         dut.u_rb.perf.start_count,         32'd1);
    $display("[INFO] T23 derived: reuse_eff=%.2f  memory_reduction=%.2f",
             12.0/4.0, 16.0/4.0);

    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule
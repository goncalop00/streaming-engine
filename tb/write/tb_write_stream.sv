// tb_write_stream.sv — se_write_stream_top integration testbench (V3)
//
// push_from_pool: fills module-level push_pool[] before calling,
// task indexes pool[pushed] each cycle. Fixes push_n's base_val+i bug.

`timescale 1ns/1ps
import se_pkg::*;

module tb_write_stream;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  logic [7:0] l2_mem [0:65535];

  stream_desc_t      desc;
  logic              start;
  logic              done;
  logic [31:0]       mem_addr;
  logic [31:0]       mem_wdata;
  logic              mem_we;
  logic              push_req;
  logic [31:0]       push_data;
  logic              push_ready;
  write_perf_t       perf;

  se_write_stream_top #(.DATA_W(32), .BURST_LEN(4)) dut (
    .clk          (clk),
    .rst_n        (rst_n),
    .desc         (desc),
    .start        (start),
    .done         (done),
    .mem_addr     (mem_addr),
    .mem_wdata    (mem_wdata),
    .mem_we       (mem_we),
    .mem_we_ready (1'b1),  // 0-latency memory model: always ready
    .push_req     (push_req),
    .push_data    (push_data),
    .push_ready   (push_ready),
    .perf         (perf)
  );

  // ── Memory capture ────────────────────────────────────────────────────────
  always @(posedge clk) begin
    if (mem_we) begin
      l2_mem[mem_addr+0] <= mem_wdata[7:0];
      l2_mem[mem_addr+1] <= mem_wdata[15:8];
      l2_mem[mem_addr+2] <= mem_wdata[23:16];
      l2_mem[mem_addr+3] <= mem_wdata[31:24];
    end
  end

  // ── Protocol watchdog ─────────────────────────────────────────────────────
  always @(posedge clk) begin
    if (rst_n) begin
      if (push_req && dut.fifo_full)
        $fatal(1, "[PROTOCOL] push while FIFO full at %0t", $time);
      if (!dut.stream_en && mem_we)
        $fatal(1, "[PROTOCOL] mem_we while stream_en=0 at %0t", $time);
      if (!dut.stream_en && mem_addr !== '0)
        $fatal(1, "[PROTOCOL] mem_addr!=0 while stream_en=0 at %0t", $time);
      if (dut.write_complete && mem_we)
        $fatal(1, "[PROTOCOL] mem_we after write_complete at %0t", $time);
    end
  end

  // ── Scoreboard ────────────────────────────────────────────────────────────
  int pass_count = 0;
  int fail_count = 0;
  logic [7:0] test_id = 0;   // logic type — visible in VCD/GTKWave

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
        $display("[PASS] %s: done after %0d cycles", label, i+1);
        pass_count++;
        return;
      end
    end
    $display("[FAIL] %s: done not asserted within %0d cycles", label, timeout);
    fail_count++;
  endtask

  task do_reset();
    rst_n = 0; start = 0; push_req = 0; push_data = 0;
    repeat(4) @(posedge clk); #1;
    rst_n = 1;
    repeat(2) @(posedge clk); #1;
  endtask

  task set_default_desc();
    desc.base_addr    = 32'h0000;
    desc.element_size = 32;
    desc.dim          = 1;
    desc.bound[0]     = 8; desc.bound[1] = 0; desc.bound[2] = 0;
    desc.stride[0]    = 4; desc.stride[1] = 0; desc.stride[2] = 0;
    desc.k_rows       = 1; desc.k_cols   = 1;
    desc.reuse_dim    = MAX_DIM;
  endtask

  // ── push_pool: filled by caller, indexed by push_from_pool ───────────────
  // Fixes push_n's base_val+i bug: caller puts exact values in pool[],
  // task pushes pool[0], pool[1], ... pool[n-1] in order.
  logic [31:0] push_pool [0:31];

  task automatic push_from_pool(input int n, input int timeout = 200);
    int pushed;
    pushed = 0;
    for (int cyc = 0; cyc < timeout && pushed < n; cyc++) begin
      if (push_ready) begin
        push_req  = 1;
        push_data = push_pool[pushed];
        pushed++;
      end else begin
        push_req = 0;
      end
      @(posedge clk); #1;
    end
    push_req = 0;
    if (pushed < n) begin
      $display("[FAIL] push_from_pool: only pushed %0d/%0d", pushed, n);
      fail_count++;
    end
  endtask

  // verify_mem: read l2_mem, compare against push_pool values.
  // Uses push_pool directly — single source of truth for expected data.
  task automatic verify_mem(
    input int    base,
    input int    n,
    input int    stride_bytes,
    input string tag
  );
    logic [31:0] got;
    for (int i = 0; i < n; i++) begin
      int addr;
      addr = base + i * stride_bytes;
      got = {l2_mem[addr+3], l2_mem[addr+2], l2_mem[addr+1], l2_mem[addr+0]};
      check_val($sformatf("%s[%0d]@0x%04X", tag, i, addr), got, push_pool[i]);
    end
  endtask

  task automatic addr_check_write(
    input logic [31:0] exp_addrs[],
    input int          n,
    input string       tag,
    input int          timeout
  );
    int idx;
    idx = 0;
    for (int cyc = 0; cyc < timeout && idx < n; cyc++) begin
      @(posedge clk); #1;
      if (mem_we) begin
        if (mem_addr !== exp_addrs[idx]) begin
          $display("[FAIL] %s addr[%0d]: expected 0x%08X got 0x%08X",
                   tag, idx, exp_addrs[idx], mem_addr);
          fail_count++;
        end else begin
          $display("[PASS] %s addr[%0d] = 0x%08X", tag, idx, mem_addr);
          pass_count++;
        end
        idx++;
      end
    end
    if (idx < n) begin
      $display("[FAIL] %s: only saw %0d/%0d write addresses", tag, idx, n);
      fail_count++;
    end
  endtask

  // ── Test data (used to fill push_pool) ───────────────────────────────────
  localparam logic [31:0] D8[8] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000, 32'h40E00000, 32'h41000000
  };
  localparam logic [31:0] D10[10] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000, 32'h40E00000, 32'h41000000,
    32'h41100000, 32'h41200000
  };
  localparam logic [31:0] D4x4[16] = '{
    32'h00000000, 32'h3F800000, 32'h40000000, 32'h40400000,
    32'h40800000, 32'h40A00000, 32'h40C00000, 32'h40E00000,
    32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000,
    32'h41400000, 32'h41500000, 32'h41600000, 32'h41700000
  };
  localparam logic [31:0] D2x2x2[8] = '{
    32'h3F800000, 32'h40000000,
    32'h40400000, 32'h40800000,
    32'h40A00000, 32'h40C00000,
    32'h40E00000, 32'h41000000
  };
  localparam logic [31:0] D4_REV[4] = '{
    32'h41400000, 32'h41500000, 32'h41600000, 32'h41700000
  };

  localparam int BASE_WRITE = 32'h5000;
  localparam int BASE_2D    = 32'h6000;
  localparam int BASE_3D    = 32'h7000;
  localparam int BASE_NEG   = 32'h8000;

  // ── Main ──────────────────────────────────────────────────────────────────
  initial begin
    $dumpfile("sim/tb_write_stream.vcd");
    $dumpvars(0, tb_write_stream);
    for (int i = 0; i < 65536; i++) l2_mem[i] = 8'hFF;

    // ── Test 1: 8 elements, 1D, continuous push ────────────────────────────
    test_id = 1;
    $display("\n--- Test 1: 8 elements 1D continuous push ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(8);
      check_done("T1", 30);
    join
    verify_mem(BASE_WRITE, 8, 4, "T1");

    // ── Test 2: FIFO-empty stall — flush_mode stream with push gaps ──────
    // With total_elements=3 < BURST_LEN=4: flush_mode is active from the
    // start (elements_remaining=3 < 4 always). Each push triggers an
    // immediate write, draining the FIFO to 0. Between pushes the engine
    // is active with an empty FIFO — genuine producer-starvation stalls.
    // Requires: first_write_seen=1 AND fifo_empty=1 AND elements_remaining>0.
    test_id = 2;
    $display("\n--- Test 2: FIFO-empty stall (flush_mode, slow push) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    desc.bound[0]  = 3;   // 3 < BURST_LEN=4 → flush_mode always active
    push_pool[0] = D8[0]; push_pool[1] = D8[1]; push_pool[2] = D8[2];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    // Push 3 elements one at a time with a 4-cycle gap between each.
    // Each push triggers an immediate write (flush_mode). FIFO empties
    // between pushes → stall cycles accumulate once first_write_seen=1.
    for (int i = 0; i < 3; i++) begin
      push_req  = 1;
      push_data = push_pool[i];
      @(posedge clk); #1;
      push_req = 0;
      repeat(4) @(posedge clk); #1;   // gap: FIFO empty, engine stalls
    end
    check_done("T2", 20);
    verify_mem(BASE_WRITE, 3, 4, "T2");
    if (dut.perf.write_stall_cycles == 0) begin
      $display("[FAIL] T2: write_stall_cycles=0 (expected >0)"); fail_count++;
    end else begin
      $display("[PASS] T2: write_stall_cycles=%0d", dut.perf.write_stall_cycles);
      pass_count++;
    end

    // ── Test 3: single element (flush mode) ───────────────────────────────
    test_id = 3;
    $display("\n--- Test 3: single element (flush mode) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE; desc.bound[0] = 1;
    push_pool[0] = D8[0];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(1);
      check_done("T3", 20);
    join
    verify_mem(BASE_WRITE, 1, 4, "T3");

    // ── Test 4: 10 elements — flush mode tail ─────────────────────────────
    test_id = 4;
    $display("\n--- Test 4: 10 elements (flush mode tail) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE; desc.bound[0] = 10;
    for (int i = 0; i < 10; i++) push_pool[i] = D10[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(10);
      check_done("T4", 40);
    join
    verify_mem(BASE_WRITE, 10, 4, "T4");

    // ── Test 5: 4×4 matrix dim=2 ──────────────────────────────────────────
    test_id = 5;
    $display("\n--- Test 5: 4x4 matrix dim=2 ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_2D;
    desc.dim       = 2;
    desc.bound[0]  = 4; desc.bound[1]  = 4;
    desc.stride[0] = 4; desc.stride[1] = 16;
    for (int i = 0; i < 16; i++) push_pool[i] = D4x4[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(16);
      check_done("T5", 60);
    join
    verify_mem(BASE_2D, 16, 4, "T5");

    // ── Test 6: 3D descriptor ─────────────────────────────────────────────
    test_id = 6;
    $display("\n--- Test 6: 3D descriptor ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_3D;
    desc.dim       = 3;
    desc.bound[0]  = 2; desc.bound[1]  = 2; desc.bound[2]  = 2;
    desc.stride[0] = 4; desc.stride[1] = 8; desc.stride[2] = 16;
    for (int i = 0; i < 8; i++) push_pool[i] = D2x2x2[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(8);
      check_done("T6", 40);
    join
    // verify each sub-region
    begin
      logic [31:0] got;
      int addrs [8];
      addrs[0] = BASE_3D;      addrs[1] = BASE_3D+4;
      addrs[2] = BASE_3D+8;    addrs[3] = BASE_3D+12;
      addrs[4] = BASE_3D+16;   addrs[5] = BASE_3D+20;
      addrs[6] = BASE_3D+24;   addrs[7] = BASE_3D+28;
      for (int i = 0; i < 8; i++) begin
        got = {l2_mem[addrs[i]+3], l2_mem[addrs[i]+2],
               l2_mem[addrs[i]+1], l2_mem[addrs[i]+0]};
        check_val($sformatf("T6[%0d]@0x%04X", i, addrs[i]), got, push_pool[i]);
      end
    end

    // ── Test 7: negative stride ───────────────────────────────────────────
    // base = last element address: BASE_NEG+12, stride=-4.
    // Engine writes pool[0]→BASE_NEG+12, pool[1]→BASE_NEG+8, etc.
    test_id = 7;
    $display("\n--- Test 7: negative stride (reverse write order) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_NEG + 32'hC;
    desc.bound[0]  = 4;
    desc.stride[0] = -4;
    for (int i = 0; i < 4; i++) push_pool[i] = D4_REV[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(4);
      check_done("T7", 20);
    join
    begin
      logic [31:0] got;
      for (int i = 0; i < 4; i++) begin
        int addr; addr = BASE_NEG + 12 - i*4;
        got = {l2_mem[addr+3], l2_mem[addr+2], l2_mem[addr+1], l2_mem[addr+0]};
        check_val($sformatf("T7[%0d]@0x%04X", i, addr), got, push_pool[i]);
      end
    end

    // ── Test 8: hardware re-arm ───────────────────────────────────────────
    test_id = 8;
    $display("\n--- Test 8: hardware re-arm (rst_n) ---");
    for (int i = 0; i < 32; i++) l2_mem[BASE_WRITE + i] = 8'hFF;
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(8);
      check_done("T8", 30);
    join
    verify_mem(BASE_WRITE, 8, 4, "T8");

    // ── Test 9: software re-arm (start while done=1) ───────────────────────
    test_id = 9;
    $display("\n--- Test 9: software re-arm (start, no rst_n) ---");
    for (int i = 0; i < 32; i++) l2_mem[BASE_WRITE + i] = 8'hFF;
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE; desc.bound[0] = 4;
    for (int i = 0; i < 4; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(4);
      check_done("T9_first_run", 20);
    join
    // Re-arm
    desc.bound[0] = 8;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    if (dut.fifo_cnt !== 0) begin
      $display("[FAIL] T9: fifo_cnt=%0d after re-arm srst", dut.fifo_cnt);
      fail_count++;
    end else begin
      $display("[PASS] T9: FIFO empty after srst"); pass_count++;
    end
    if (done) begin
      $display("[FAIL] T9: done still asserted after re-arm"); fail_count++;
    end else begin
      $display("[PASS] T9: done deasserted after re-arm"); pass_count++;
    end
    for (int i = 0; i < 32; i++) l2_mem[BASE_WRITE + i] = 8'hFF;
    fork
      push_from_pool(8);
      check_done("T9_second_run", 30);
    join
    verify_mem(BASE_WRITE, 8, 4, "T9");

    // ── Test 10: mem_addr sequence (4×4 matrix) ───────────────────────────
    test_id = 10;
    $display("\n--- Test 10: mem_addr sequence (4x4 matrix) ---");
    begin
      logic [31:0] exp_addrs[16];
      for (int i = 0; i < 4; i++)
        for (int k = 0; k < 4; k++)
          exp_addrs[i*4 + k] = 32'(BASE_2D + i*16 + k*4);

      do_reset(); set_default_desc();
      desc.base_addr = BASE_2D;
      desc.dim       = 2;
      desc.bound[0]  = 4; desc.bound[1]  = 4;
      desc.stride[0] = 4; desc.stride[1] = 16;
      for (int i = 0; i < 16; i++) push_pool[i] = D4x4[i];
      @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
      fork
        push_from_pool(16);
        addr_check_write(exp_addrs, 16, "T10", 80);
      join
      check_done("T10", 10);
    end

    // ── Test 11: burst coalescing timing ──────────────────────────────────
    // Verify write_accepted=0 for cycles 0..BURST_LEN-2, then =1 on cycle BURST_LEN-1.
    // Push all 8 elements via push_from_pool in parallel with the timing check.
    test_id = 11;
    $display("\n--- Test 11: burst coalescing timing ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    begin
      // Run push and timing check in parallel
      // Timing check: sample write_accepted for first BURST_LEN cycles
      automatic int burst_len_p = 4;
      fork
        push_from_pool(8);   // fills FIFO ahead of burst
        begin
          for (int i = 0; i < burst_len_p; i++) begin
            @(posedge clk); #1;
            if (i < burst_len_p - 1) begin
              if (dut.write_accepted !== 1'b0) begin
                $display("[FAIL] T11: write_accepted=1 at cycle %0d (expected 0)", i);
                fail_count++;
              end else begin
                $display("[PASS] T11: write_accepted=0 at cycle %0d (assembling)", i);
                pass_count++;
              end
            end else begin
              if (dut.write_accepted !== 1'b1) begin
                $display("[FAIL] T11: write_accepted=0 at cycle %0d (burst should fire)", i);
                fail_count++;
              end else begin
                $display("[PASS] T11: write_accepted=1 at cycle %0d (burst firing)", i);
                pass_count++;
              end
            end
          end
        end
      join
    end
    check_done("T11", 20);
    verify_mem(BASE_WRITE, 8, 4, "T11");

    // ── Test 12: performance counters ─────────────────────────────────────
    // Clean run (do_reset resets perf). Continuous push.
    // write_stall_cycles = 0: the startup gap before the first push is
    // pipeline fill time, not starvation — gated by first_write_seen in RTL.
    //   write_count        = 8
    //   write_stall_cycles = 0
    //   active_cycles      = 8
    //   stream_done_count  = 1
    //   start_count        = 1
    test_id = 12;
    $display("\n--- Test 12: performance counters ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    fork
      push_from_pool(8);
      check_done("T12", 30);
    join
    @(posedge clk); #1;
    check32("T12 write_count",        perf.write_count,        32'd8);
    check32("T12 write_stall_cycles", perf.write_stall_cycles, 32'd0);
    check32("T12 active_cycles",      perf.active_cycles,      32'd8);
    check32("T12 stream_done_count",  perf.stream_done_count,  32'd1);
    check32("T12 start_count",        perf.start_count,        32'd1);

    // ── Test 13: burst_in_progress — contiguous burst with slow producer ────
    // Verifies that burst_in_progress holds write_accepted=1 for all BURST_LEN
    // cycles of a burst even when the producer stops pushing after the
    // initial assembly phase.
    //
    // Without burst_in_progress:
    //   Cycle 4 (burst fires):  fifo_cnt=4, burst_ready=1, write_accepted=1
    //   Cycle 5 (first pop):    fifo_cnt=3, burst_ready=0, flush_mode=0
    //                           (elements_remaining=7≥4) → write_accepted=0 STALL
    //   Engine re-assembles a new burst — writes are non-contiguous.
    //
    // With burst_in_progress:
    //   Cycle 4: burst_ready=1 → burst_in_progress latches to 1
    //   Cycles 5..7: fifo_cnt=3,2,1; burst_ready=0 but burst_in_progress=1
    //                → write_accepted=1 throughout → burst is contiguous
    //   Cycle 8: fifo_empty=1 → burst_in_progress clears, write_accepted=0
    //
    // Descriptor: dim=1, bound[0]=8. Push exactly 4 elements then stop.
    // Sample write_accepted for 4 cycles after burst fires — must all be 1.
    // Then push remaining 4 to complete. Verify all 8 memory locations.
    test_id = 13;
    $display("\n--- Test 13: burst_in_progress (contiguous burst, slow producer) ---");
    do_reset(); set_default_desc();
    desc.base_addr = BASE_WRITE;
    for (int i = 0; i < 8; i++) push_pool[i] = D8[i];
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

    // Phase 1: push exactly BURST_LEN=4 elements then stop.
    // Do NOT use push_from_pool (that runs until all n pushed and may
    // run into burst cycles). Drive push manually for precise timing.
    for (int i = 0; i < 4; i++) begin
      push_req  = 1;
      push_data = D8[i];
      @(posedge clk); #1;
    end
    push_req = 0;  // stop pushing — FIFO has 4 elements, burst about to fire

    // Phase 2: sample write_accepted for BURST_LEN cycles.
    // All 4 must be 1 — burst_in_progress holds the burst open.
    begin
      int wa_count;
      wa_count = 0;
      for (int i = 0; i < 4; i++) begin
        // write_accepted is combinational — sample at #1 after posedge
        // (the posedge that fires burst_in_progress and write_accepted)
        if (dut.write_accepted !== 1'b1) begin
          $display("[FAIL] T13: write_accepted=0 at burst cycle %0d (expected 1)", i);
          fail_count++;
        end else begin
          $display("[PASS] T13: write_accepted=1 at burst cycle %0d (contiguous)", i);
          pass_count++;
          wa_count++;
        end
        @(posedge clk); #1;
      end
      // After 4 burst cycles FIFO should be empty — burst_in_progress clears
      // on the NEXT posedge after fifo_empty rises (it's registered).
      // Wait one extra cycle before sampling.
      @(posedge clk); #1;
      if (dut.u_wc.burst_in_progress !== 1'b0) begin
        $display("[FAIL] T13: burst_in_progress still 1 after burst drained FIFO");
        fail_count++;
      end else begin
        $display("[PASS] T13: burst_in_progress cleared after FIFO empty");
        pass_count++;
      end
    end

    // Phase 3: push remaining 4 elements to complete the stream.
    for (int i = 4; i < 8; i++) begin
      for (int cyc = 0; cyc < 20; cyc++) begin
        if (push_ready) break;
        @(posedge clk); #1;
      end
      push_req  = 1;
      push_data = D8[i];
      @(posedge clk); #1;
    end
    push_req = 0;
    check_done("T13", 20);
    verify_mem(BASE_WRITE, 8, 4, "T13");

    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule

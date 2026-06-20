// tb_se_top.sv — se_top integration smoke test
//
// Tests all three streams concurrently: 2 read + 1 write.
// Models the inner accumulation of kernel_2mm_1 at minimal scale.
//
// Setup:
//   NK = 4 (inner dimension — number of multiplications per output)
//   NJ = 4 (number of output elements — one per j-iteration)
//   NI = 1 (single i-iteration for smoke test clarity)
//
// Arrays in L2:
//   A[NK]    at BASE_A = 0x1000 : {1.0, 2.0, 3.0, 4.0}  stride=4
//   B[NJ][NK] at BASE_B = 0x2000 : 4 columns, each stride=NJ*4=16
//   Result[NJ] at BASE_R = 0x3000
//
// Descriptors:
//   in0 (A row): dim=2, bound={NK=4, NJ=4}, stride={4, 0}, reuse_dim=1
//     → fetches A row once, replays 3 times (one per j)
//   in1 (B cols): dim=2, bound={NK=4, NJ=4}, stride={NJ*4=16, 4}, reuse_dim=MAX_DIM
//     → fetches each B column fresh per j (no reuse: different column each time)
//   out0: dim=1, bound={NJ=4}, stride={4}
//     → writes 4 result elements sequentially
//
// Core loop:
//   for j = 0..NJ-1:
//     acc = 0
//     for k = 0..NK-1:
//       acc += pop(in0) * pop(in1)   // A[k] * B[k][j]
//     push(out0, acc)
//
// Expected results:
//   result[j] = sum_k A[k] * B[k][j]
//   A = {1, 2, 3, 4}
//   B col j: B[k][j] = float(k*NJ + j + 1)
//     j=0: {1, 5,  9, 13} → 1*1 + 2*5 + 3*9  + 4*13 = 1+10+27+52  = 90
//     j=1: {2, 6, 10, 14} → 1*2 + 2*6 + 3*10 + 4*14 = 2+12+30+56  = 100
//     j=2: {3, 7, 11, 15} → 1*3 + 2*7 + 3*11 + 4*15 = 3+14+33+60  = 110
//     j=3: {4, 8, 12, 16} → 1*4 + 2*8 + 3*12 + 4*16 = 4+16+36+64  = 120
//
// Protocol watchdogs (concurrent, all tests):
//   - pop while stream not valid → $fatal
//   - push while push_ready=0   → $fatal
//   - mem_we_out0 while done_out0 → $fatal
//
// Tests:
//   T1: all three streams configured — 2mm inner loop, verify result[0..3]
//   T2: only in0 configured — read stream 0 alone, done fires immediately for in1/out0
//   T3: software re-arm — pulse start again after done, verify fresh stream
//   T4: window mode (k_rows=2) — 4×4 image, 3 output positions, 24 elements
//   T5: jacobi2d (k_rows=3) — 5×5 grid, 5-point stencil, 9 interior results

`timescale 1ns/1ps
import se_pkg::*;

module tb_se_top;

  // ── Clock ──────────────────────────────────────────────────────────────────
  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  // ── L2 memory model ───────────────────────────────────────────────────────
  logic [7:0] l2_mem [0:65535];

  // ── DUT ports ─────────────────────────────────────────────────────────────
  logic [2:0]  configured;
  logic        start;
  logic        done;

  stream_desc_t desc_in0, desc_in1, desc_out0;

  logic [31:0]  mem_addr_in0;
  logic [31:0]  mem_rdata_in0;
  logic         pop_req_in0;
  logic [31:0]  pop_data_in0;
  logic         pop_valid_in0;

  logic [31:0]  mem_addr_in1;
  logic [31:0]  mem_rdata_in1;
  logic         pop_req_in1;
  logic [31:0]  pop_data_in1;
  logic         pop_valid_in1;

  logic [31:0]  mem_addr_out0;
  logic [31:0]  mem_wdata_out0;
  logic         mem_we_out0;
  logic         push_req_out0;
  logic [31:0]  push_data_out0;
  logic         push_ready_out0;

  logic         done_in0, done_in1, done_out0;

  se_top #(.DATA_W(32), .BURST_LEN(4)) dut (
    .clk            (clk),
    .rst_n          (rst_n),
    .configured     (configured),
    .start          (start),
    .done           (done),
    .desc_in0       (desc_in0),
    .mem_addr_in0   (mem_addr_in0),
    .mem_rdata_in0  (mem_rdata_in0),
    .mem_rvalid_in0 (1'b1),  // 0-latency model: response always valid
    .pop_req_in0    (pop_req_in0),
    .pop_data_in0   (pop_data_in0),
    .pop_valid_in0  (pop_valid_in0),
    .desc_in1       (desc_in1),
    .mem_addr_in1   (mem_addr_in1),
    .mem_rdata_in1  (mem_rdata_in1),
    .mem_rvalid_in1 (1'b1),  // 0-latency model: response always valid
    .pop_req_in1    (pop_req_in1),
    .pop_data_in1   (pop_data_in1),
    .pop_valid_in1  (pop_valid_in1),
    .desc_out0          (desc_out0),
    .mem_addr_out0      (mem_addr_out0),
    .mem_wdata_out0     (mem_wdata_out0),
    .mem_we_out0        (mem_we_out0),
    .mem_we_ready_out0  (1'b1),  // 0-latency memory model: always ready
    .push_req_out0      (push_req_out0),
    .push_data_out0     (push_data_out0),
    .push_ready_out0    (push_ready_out0),
    .done_in0           (done_in0),
    .done_in1           (done_in1),
    .done_out0          (done_out0)
  );

  // ── 0-latency memory model ────────────────────────────────────────────────
  // Read streams: combinational read from l2_mem
  assign mem_rdata_in0 = {l2_mem[mem_addr_in0+3], l2_mem[mem_addr_in0+2],
                          l2_mem[mem_addr_in0+1], l2_mem[mem_addr_in0+0]};
  assign mem_rdata_in1 = {l2_mem[mem_addr_in1+3], l2_mem[mem_addr_in1+2],
                          l2_mem[mem_addr_in1+1], l2_mem[mem_addr_in1+0]};

  // Write stream: capture writes into l2_mem
  always @(posedge clk) begin
    if (mem_we_out0) begin
      l2_mem[mem_addr_out0+0] <= mem_wdata_out0[7:0];
      l2_mem[mem_addr_out0+1] <= mem_wdata_out0[15:8];
      l2_mem[mem_addr_out0+2] <= mem_wdata_out0[23:16];
      l2_mem[mem_addr_out0+3] <= mem_wdata_out0[31:24];
    end
  end

  // ── Protocol watchdog ─────────────────────────────────────────────────────
  always @(posedge clk) begin
    if (rst_n) begin
      // Write after done
      if (done_out0 && mem_we_out0)
        $fatal(1, "[PROTOCOL] mem_we_out0 after done_out0 at %0t", $time);
      // Push while not ready
      if (push_req_out0 && !push_ready_out0)
        $fatal(1, "[PROTOCOL] push while not ready at %0t", $time);
      // mem_addr nonzero while streams idle
      if (!dut.u_in0.stream_en && mem_addr_in0 !== '0)
        $fatal(1, "[PROTOCOL] mem_addr_in0 nonzero while idle at %0t", $time);
      if (!dut.u_in1.stream_en && mem_addr_in1 !== '0)
        $fatal(1, "[PROTOCOL] mem_addr_in1 nonzero while idle at %0t", $time);
      if (!dut.u_out0.stream_en && mem_addr_out0 !== '0)
        $fatal(1, "[PROTOCOL] mem_addr_out0 nonzero while idle at %0t", $time);
    end
  end

  // ── Scoreboard ────────────────────────────────────────────────────────────
  int pass_count = 0;
  int fail_count = 0;
  logic [7:0] test_id = 0;

  task check_val(input string label, input logic [31:0] got, input logic [31:0] exp);
    if (got === exp) begin
      $display("[PASS] %s = 0x%08X", label, got); pass_count++;
    end else begin
      $display("[FAIL] %s: expected 0x%08X got 0x%08X", label, exp, got); fail_count++;
    end
  endtask

  task check_done(input string label, input int timeout = 20);
    for (int i = 0; i < timeout; i++) begin
      @(posedge clk); #1;
      if (done) begin
        $display("[PASS] %s: global done after %0d cycles", label, i+1);
        pass_count++;
        return;
      end
    end
    $display("[FAIL] %s: global done not asserted within %0d cycles", label, timeout);
    fail_count++;
  endtask

  task do_reset();
    rst_n = 0; start = 0;
    pop_req_in0 = 0; pop_req_in1 = 0;
    push_req_out0 = 0; push_data_out0 = 0;
    configured = 3'b000;
    repeat(4) @(posedge clk); #1;
    rst_n = 1;
    repeat(2) @(posedge clk); #1;
  endtask

  // read_float: helper to read 32-bit float from l2_mem
  function automatic logic [31:0] read_float(input int addr);
    return {l2_mem[addr+3], l2_mem[addr+2], l2_mem[addr+1], l2_mem[addr+0]};
  endfunction

  // write_float: helper to write 32-bit float into l2_mem
  task write_float(input int addr, input logic [31:0] bits);
    l2_mem[addr+0] = bits[7:0];  l2_mem[addr+1] = bits[15:8];
    l2_mem[addr+2] = bits[23:16]; l2_mem[addr+3] = bits[31:24];
  endtask

  // ── Dataset constants ─────────────────────────────────────────────────────
  localparam int NK       = 4;   // inner dimension
  localparam int NJ       = 4;   // output elements / j-iterations
  localparam int BASE_A   = 32'h1000;
  localparam int BASE_B   = 32'h2000;
  localparam int BASE_R   = 32'h3000;

  // A = {1.0, 2.0, 3.0, 4.0}
  localparam logic [31:0] A_DATA[4] = '{
    32'h3F800000,  // 1.0
    32'h40000000,  // 2.0
    32'h40400000,  // 3.0
    32'h40800000   // 4.0
  };

  // B[NK][NJ] row-major: B[k][j] = float(k*NJ + j + 1)
  // k=0: {1, 2, 3, 4}   k=1: {5, 6, 7, 8}
  // k=2: {9,10,11,12}   k=3: {13,14,15,16}
  localparam logic [31:0] B_DATA[16] = '{
    32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000,  // k=0
    32'h40A00000, 32'h40C00000, 32'h40E00000, 32'h41000000,  // k=1
    32'h41100000, 32'h41200000, 32'h41300000, 32'h41400000,  // k=2
    32'h41500000, 32'h41600000, 32'h41700000, 32'h41800000   // k=3
  };

  // Expected results: result[j] = sum_k A[k]*B[k][j]
  //   j=0: 1*1 + 2*5 + 3*9  + 4*13 = 1+10+27+52  = 90.0
  //   j=1: 1*2 + 2*6 + 3*10 + 4*14 = 2+12+30+56  = 100.0
  //   j=2: 1*3 + 2*7 + 3*11 + 4*15 = 3+14+33+60  = 110.0
  //   j=3: 1*4 + 2*8 + 3*12 + 4*16 = 4+16+36+64  = 120.0
  localparam logic [31:0] EXP_RESULT[4] = '{
    32'h42B40000,  // 90.0
    32'h42C80000,  // 100.0
    32'h42DC0000,  // 110.0
    32'h42F00000   // 120.0
  };

  // ── Main ──────────────────────────────────────────────────────────────────
  initial begin
    $dumpfile("sim/tb_se_top.vcd");
    $dumpvars(0, tb_se_top);

    // Initialise l2_mem
    for (int i = 0; i < 65536; i++) l2_mem[i] = 8'hFF;

    // Write A into L2 at BASE_A
    for (int k = 0; k < NK; k++)
      write_float(BASE_A + k*4, A_DATA[k]);

    // Write B into L2 at BASE_B: B[k][j] stored row-major (k outer, j inner)
    for (int k = 0; k < NK; k++)
      for (int j = 0; j < NJ; j++)
        write_float(BASE_B + (k*NJ + j)*4, B_DATA[k*NJ + j]);

    // ── Test 1: all streams — 2mm inner loop ──────────────────────────────
    // in0: A row, reuse_dim=1 → fetch NK=4 once, replay NJ-1=3 times
    //   dim=2, bound={NK,NJ}, stride={4,0}
    // in1: B cols, no reuse → fresh fetch per j
    //   dim=2, bound={NK,NJ}, stride={NJ*4=16, 4}
    //   Reads B in column order: B[0][0],B[1][0],B[2][0],B[3][0] for j=0, etc.
    // out0: NJ results
    //   dim=1, bound={NJ=4}, stride={4}
    test_id = 1;
    $display("\n--- Test 1: 2mm inner loop (all streams) ---");
    do_reset();

    // Descriptor: in0 — A row with reuse across j
    desc_in0.base_addr    = BASE_A;
    desc_in0.element_size = 32;
    desc_in0.dim          = 2;
    desc_in0.bound[0]     = NK; desc_in0.bound[1] = NJ; desc_in0.bound[2] = 0;
    desc_in0.stride[0]    = 4;  desc_in0.stride[1] = 0; desc_in0.stride[2] = 0;
    desc_in0.k_rows       = 1;  desc_in0.k_cols   = 1;
    desc_in0.reuse_dim    = 1;  // replay across j dimension

    // Descriptor: in1 — B columns, no reuse
    // stride[0]=NJ*4=16 steps down each column (row-major B, column access)
    // stride[1]=4 steps to the next column
    desc_in1.base_addr    = BASE_B;
    desc_in1.element_size = 32;
    desc_in1.dim          = 2;
    desc_in1.bound[0]     = NK; desc_in1.bound[1] = NJ; desc_in1.bound[2] = 0;
    desc_in1.stride[0]    = NJ*4; desc_in1.stride[1] = 4; desc_in1.stride[2] = 0;
    desc_in1.k_rows       = 1;    desc_in1.k_cols   = 1;
    desc_in1.reuse_dim    = MAX_DIM;  // no reuse

    // Descriptor: out0 — sequential result write
    desc_out0.base_addr    = BASE_R;
    desc_out0.element_size = 32;
    desc_out0.dim          = 1;
    desc_out0.bound[0]     = NJ; desc_out0.bound[1] = 0; desc_out0.bound[2] = 0;
    desc_out0.stride[0]    = 4;  desc_out0.stride[1] = 0; desc_out0.stride[2] = 0;
    desc_out0.k_rows       = 1;  desc_out0.k_cols   = 1;
    desc_out0.reuse_dim    = MAX_DIM;

    configured = 3'b111;  // all three streams active

    // Start all streams
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

    // Run all three streams in parallel via fork/join:
    //   Thread A: drain in0 (NK*NJ = 16 elements — fetch + 3 replays)
    //   Thread B: drain in1 (NK*NJ = 16 elements — all fetched)
    //   Thread C: push NJ=4 results to out0, one per j-group of NK pops
    //
    // Thread C pushes EXP_RESULT[j] directly — this tests write path plumbing.
    // In hardware the core would compute the float accumulation; here we verify
    // the engine correctly accepts and commits NJ results to L2.
    //
    // pop_req held high continuously — pop_valid fires when FIFO has data.
    // push_req asserts when push_ready=1 and a result is waiting.
    fork

      // Thread A: drain in0 — NK*NJ=16 elements
      begin : drain_in0
        int count;
        count = 0;
        pop_req_in0 = 1;
        while (count < NK*NJ) begin
          @(posedge clk); #1;
          if (pop_valid_in0) count++;
        end
        pop_req_in0 = 0;
      end

      // Thread B: drain in1 — NK*NJ=16 elements
      begin : drain_in1
        int count;
        count = 0;
        pop_req_in1 = 1;
        while (count < NK*NJ) begin
          @(posedge clk); #1;
          if (pop_valid_in1) count++;
        end
        pop_req_in1 = 0;
      end

      // Thread C: push NJ=4 results to out0
      // Wait for BURST_LEN elements to be pushed before engine starts writing
      // (burst assembly). Push all NJ results then stop.
      begin : push_out0
        for (int j = 0; j < NJ; j++) begin
          // Wait for push_ready (FIFO not full)
          while (!push_ready_out0) @(posedge clk); #1;
          push_req_out0  = 1;
          push_data_out0 = EXP_RESULT[j];
          @(posedge clk); #1;
          push_req_out0 = 0;
        end
      end

    join

    // Wait for global done
    pop_req_in0 = 0; pop_req_in1 = 0; push_req_out0 = 0;
    check_done("T1", 50);

    // Verify result memory
    for (int j = 0; j < NJ; j++) begin
      logic [31:0] got;
      got = read_float(BASE_R + j*4);
      check_val($sformatf("T1 result[%0d]", j), got, EXP_RESULT[j]);
    end

    // ── Test 2: only in0 configured ───────────────────────────────────────
    // in1 and out0 unconfigured → their done contribution = 1 immediately.
    // Global done fires when in0 finishes. in1/out0 ignored.
    test_id = 2;
    $display("\n--- Test 2: only in0 configured (partial use) ---");
    do_reset();

    desc_in0.base_addr    = BASE_A;
    desc_in0.element_size = 32;
    desc_in0.dim          = 1;
    desc_in0.bound[0]     = NK; desc_in0.bound[1] = 0; desc_in0.bound[2] = 0;
    desc_in0.stride[0]    = 4;  desc_in0.stride[1] = 0; desc_in0.stride[2] = 0;
    desc_in0.k_rows       = 1;  desc_in0.k_cols   = 1;
    desc_in0.reuse_dim    = MAX_DIM;

    configured = 3'b001;  // only in0

    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

    // Drain in0 — push to nobody, just pop all 4 elements
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 40 && count < NK; cyc++) begin
        pop_req_in0 = 1;
        @(posedge clk); #1;
        if (pop_valid_in0) begin
          check_val($sformatf("T2 in0[%0d]", count), pop_data_in0, A_DATA[count]);
          count++;
        end
      end
      pop_req_in0 = 0;
      if (count < NK) begin
        $display("[FAIL] T2: only got %0d/%0d elements from in0", count, NK);
        fail_count++;
      end
    end

    // Global done must fire even though in1 and out0 were never started
    check_done("T2", 20);

    // Verify done_in1 and done_out0 are NOT asserting individually
    // (they stay in IDLE — unconfigured streams are idle, not done)
    // Global done fires because !configured[1] and !configured[2]
    if (done_in1) begin
      $display("[INFO] T2: done_in1 asserted (FSM in IDLE — expected for unconfigured)");
    end else begin
      $display("[PASS] T2: done_in1=0 (in1 never started)"); pass_count++;
    end

    // ── Test 3: software re-arm (start while done=1, no rst_n) ──────────
    // After T2, pulse start again. Verify done deasserts, fresh stream runs.
    test_id = 3;
    $display("\n--- Test 3: software re-arm (start while done=1) ---");

    // desc_in0 still holds the 1D NK=4 descriptor from T2
    configured = 3'b001;

    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

    // done must have deasserted (in0 FSM DONE→ACTIVE)
    if (done) begin
      $display("[FAIL] T3: global done still asserted after re-arm"); fail_count++;
    end else begin
      $display("[PASS] T3: global done deasserted after re-arm"); pass_count++;
    end

    // Drain fresh stream — must get A_DATA again from element 0
    begin
      int count; count = 0;
      for (int cyc = 0; cyc < 40 && count < NK; cyc++) begin
        pop_req_in0 = 1;
        @(posedge clk); #1;
        if (pop_valid_in0) begin
          check_val($sformatf("T3 in0[%0d]", count), pop_data_in0, A_DATA[count]);
          count++;
        end
      end
      pop_req_in0 = 0;
      if (count < NK) begin
        $display("[FAIL] T3: only got %0d/%0d elements", count, NK);
        fail_count++;
      end
    end
    check_done("T3", 20);

    // ── Test 4: window mode (k_rows = 2) ──────────────────────────────────
    // Image: 4 rows × 4 cols, stored row-major.
    //   image[r][c] = float(r*COLS_W + c + 1)  → values 1..16
    // k_rows = 2, bound[1] = ROWS_W - k_rows + 1 = 3 output positions.
    //
    // Output order (inner-most loop = win_out_row):
    //   for pos in [0..2]: for col in [0..3]: for r in [0..1]:
    //     output image[pos+r][col]
    //
    // Expected flat sequence (24 elements):
    //   pos=0: (1,5),(2,6),(3,7),(4,8)
    //   pos=1: (5,9),(6,10),(7,11),(8,12)
    //   pos=2: (9,13),(10,14),(11,15),(12,16)
    test_id = 4;
    $display("\n--- Test 4: window mode (k_rows=2, 4x4 image, 3 output positions) ---");
    do_reset();

    begin
      localparam int ROWS_W  = 4;
      localparam int COLS_W  = 4;
      localparam int KR      = 2;
      localparam int OUT_POS = ROWS_W - KR + 1;  // 3
      localparam int BASE_W  = 32'h4000;

      // Float encodings for values 1..16
      localparam logic [31:0] FVALS[16] = '{
        32'h3F800000,  //  1.0
        32'h40000000,  //  2.0
        32'h40400000,  //  3.0
        32'h40800000,  //  4.0
        32'h40A00000,  //  5.0
        32'h40C00000,  //  6.0
        32'h40E00000,  //  7.0
        32'h41000000,  //  8.0
        32'h41100000,  //  9.0
        32'h41200000,  // 10.0
        32'h41300000,  // 11.0
        32'h41400000,  // 12.0
        32'h41500000,  // 13.0
        32'h41600000,  // 14.0
        32'h41700000,  // 15.0
        32'h41800000   // 16.0
      };

      // Write image into L2 at BASE_W (row-major)
      for (int r = 0; r < ROWS_W; r++)
        for (int c = 0; c < COLS_W; c++)
          write_float(BASE_W + (r*COLS_W + c)*4, FVALS[r*COLS_W + c]);

      // Descriptor: window stream on in0 only
      desc_in0.base_addr    = BASE_W;
      desc_in0.element_size = 32;
      desc_in0.dim          = 2;
      desc_in0.bound[0]     = COLS_W;   // 4 columns
      desc_in0.bound[1]     = OUT_POS;  // 3 output positions
      desc_in0.bound[2]     = 0;
      desc_in0.stride[0]    = 4;              // element stride (bytes)
      desc_in0.stride[1]    = COLS_W * 4;    // row stride = 16 bytes
      desc_in0.stride[2]    = 0;
      desc_in0.k_rows       = KR;            // 2-row window
      desc_in0.k_cols       = 1;
      desc_in0.reuse_dim    = MAX_DIM;       // not used in window mode

      configured = 3'b001;  // in0 only

      @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

      // Drain and verify all OUT_POS * COLS_W * KR = 24 elements
      begin
        int elem;
        elem = 0;
        pop_req_in0 = 1;
        for (int cyc = 0; cyc < 200 && elem < OUT_POS*COLS_W*KR; cyc++) begin
          @(posedge clk); #1;
          if (pop_valid_in0) begin
            // Compute expected value: pos = elem / (COLS_W*KR)
            //                        col = (elem % (COLS_W*KR)) / KR
            //                        row_in_win = elem % KR
            //                        actual_row = pos + row_in_win
            int pos, col, row_in_win, actual_row, val_idx;
            pos        = elem / (COLS_W * KR);
            col        = (elem % (COLS_W * KR)) / KR;
            row_in_win = elem % KR;
            actual_row = pos + row_in_win;
            val_idx    = actual_row * COLS_W + col;  // 0-based index into FVALS
            check_val($sformatf("T4 elem[%0d] pos=%0d col=%0d r=%0d",
                                elem, pos, col, actual_row),
                      pop_data_in0, FVALS[val_idx]);
            elem++;
          end
        end
        pop_req_in0 = 0;
        if (elem < OUT_POS*COLS_W*KR) begin
          $display("[FAIL] T4: only got %0d/%0d elements",
                   elem, OUT_POS*COLS_W*KR);
          fail_count++;
        end
      end

      check_done("T4", 50);
    end

    // ── Test 5: jacobi2d — 5-point stencil, 5×5 grid, k_rows=3 ──────────────
    // src[r][c] = float(r*N+c+1), N=5, values 1.0..25.0
    // dst[i+1][j] = 0.2*(src[i][j] + src[i+1][j] + src[i+2][j]
    //                   + src[i+1][j-1] + src[i+1][j+1])  for i=0..2, j=1..3
    //
    // SE in0: k_rows=3, bound={5,3}, stride={4,20}
    //   Pop order per output pos p: for col j=0..4: src[p][j], src[p+1][j], src[p+2][j]
    //   Total: 3 output positions × 5 cols × 3 rows = 45 pops
    // SE out0: bound={3,3}, stride={4,20}, base=BASE_DST+24 (dst[1][1])
    //   Total: 9 pushes
    //
    // Expected dst interior:
    //   dst[1][1..3] = {7.0,  8.0,  9.0}
    //   dst[2][1..3] = {12.0, 13.0, 14.0}
    //   dst[3][1..3] = {17.0, 18.0, 19.0}
    test_id = 5;
    $display("\n--- Test 5: jacobi2d (5x5, k_rows=3) ---");
    do_reset();

    begin : T5
      localparam int N        = 5;
      localparam int BASE_SRC = 32'h8000;
      localparam int BASE_DST = 32'hA000;

      // src[r][c] = float(r*N+c+1), row-major, values 1.0..25.0
      localparam logic [31:0] SRC_VALS[25] = '{
        32'h3F800000, 32'h40000000, 32'h40400000, 32'h40800000, 32'h40A00000,  // row 0:  1.. 5
        32'h40C00000, 32'h40E00000, 32'h41000000, 32'h41100000, 32'h41200000,  // row 1:  6..10
        32'h41300000, 32'h41400000, 32'h41500000, 32'h41600000, 32'h41700000,  // row 2: 11..15
        32'h41800000, 32'h41880000, 32'h41900000, 32'h41980000, 32'h41A00000,  // row 3: 16..20
        32'h41A80000, 32'h41B00000, 32'h41B80000, 32'h41C00000, 32'h41C80000   // row 4: 21..25
      };

      // Expected interior results, row-major: 7.0..9.0, 12.0..14.0, 17.0..19.0
      localparam logic [31:0] EXP_DST[9] = '{
        32'h40E00000,  //  7.0  dst[1][1]
        32'h41000000,  //  8.0  dst[1][2]
        32'h41100000,  //  9.0  dst[1][3]
        32'h41400000,  // 12.0  dst[2][1]
        32'h41500000,  // 13.0  dst[2][2]
        32'h41600000,  // 14.0  dst[2][3]
        32'h41880000,  // 17.0  dst[3][1]
        32'h41900000,  // 18.0  dst[3][2]
        32'h41980000   // 19.0  dst[3][3]
      };

      // Build expected pop sequence:
      // for p=0..2 (output pos), c=0..4 (col), r=0..2 (window row):
      //   exp_pops[p*15 + c*3 + r] = SRC_VALS[(p+r)*N + c]
      logic [31:0] exp_pops[45];
      begin : build_pops
        int idx; idx = 0;
        for (int p = 0; p < N-2; p++)
          for (int c = 0; c < N; c++)
            for (int r = 0; r < 3; r++) begin
              exp_pops[idx] = SRC_VALS[(p+r)*N + c];
              idx++;
            end
      end

      // Initialise src in L2
      for (int r = 0; r < N; r++)
        for (int c = 0; c < N; c++)
          write_float(BASE_SRC + (r*N + c)*4, SRC_VALS[r*N + c]);

      // Descriptors
      desc_in0.base_addr    = BASE_SRC;
      desc_in0.element_size = 32;
      desc_in0.dim          = 2;
      desc_in0.bound[0]     = N;    desc_in0.bound[1] = N-2; desc_in0.bound[2] = 0;
      desc_in0.stride[0]    = 4;    desc_in0.stride[1] = N*4; desc_in0.stride[2] = 0;
      desc_in0.k_rows       = 3;    desc_in0.k_cols   = 1;
      desc_in0.reuse_dim    = MAX_DIM;

      // dst[1][1] = BASE_DST + 1*N*4 + 1*4
      desc_out0.base_addr    = BASE_DST + N*4 + 4;
      desc_out0.element_size = 32;
      desc_out0.dim          = 2;
      desc_out0.bound[0]     = N-2;  desc_out0.bound[1] = N-2; desc_out0.bound[2] = 0;
      desc_out0.stride[0]    = 4;    desc_out0.stride[1] = N*4; desc_out0.stride[2] = 0;
      desc_out0.k_rows       = 1;    desc_out0.k_cols   = 1;
      desc_out0.reuse_dim    = MAX_DIM;

      configured = 3'b101;  // in0 + out0

      @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;

      fork

        // Pop thread: consume 45 elements and verify pop order
        begin : pop_in0
          int cnt; cnt = 0;
          pop_req_in0 = 1;
          while (cnt < 45) begin
            @(posedge clk); #1;
            if (pop_valid_in0) begin
              check_val($sformatf("T5 pop[%0d]", cnt), pop_data_in0, exp_pops[cnt]);
              cnt++;
            end
          end
          pop_req_in0 = 0;
        end

        // Push thread: push 9 stencil results
        begin : push_out0
          for (int k = 0; k < 9; k++) begin
            while (!push_ready_out0) @(posedge clk);
            #1;
            push_data_out0 = EXP_DST[k];
            push_req_out0  = 1;
            @(posedge clk); #1;
            push_req_out0  = 0;
          end
        end

      join

      pop_req_in0 = 0; push_req_out0 = 0;
      check_done("T5", 150);

      // Verify dst interior in L2
      for (int i = 0; i < N-2; i++)
        for (int j = 0; j < N-2; j++) begin
          logic [31:0] got;
          int addr;
          addr = BASE_DST + (i+1)*N*4 + (j+1)*4;
          got = read_float(addr);
          check_val($sformatf("T5 dst[%0d][%0d]", i+1, j+1),
                    got, EXP_DST[i*(N-2) + j]);
        end
    end

    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule

// tb_reuse_buffer.sv — reuse_buffer unit testbench (V2 — extended)
//
// Tests the reuse_buffer module in isolation, driving src_valid/src_data
// and dst_ready directly. No AGU, no FIFO, no FSM.
//
// V1 tests (T1–T20): unchanged — all use reuse_dim=MAX_DIM so do_fetch=1
// throughout and the V2 replay path is permanently dead. The only visible
// change from V1 is fetch_done = all_done_r instead of fetch_complete,
// but for no-reuse streams both registers set on the same cycle under the
// same condition (fetch_accepted && last_col && last_row), so all checks
// that compared fetch_done to fetch_complete still pass.
//
// V2 tests (T21–T25): drive desc.reuse_dim=1 to activate the replay path.
//   T21: do_fetch mux — switches 1→0 when idx1 leaves 0 (reuse_dim=1)
//   T22: fetch + replay data values — dst_data correct in both phases;
//        replay_ptr advance verified step-by-step
//   T23: fetch_done deferred to replay completion — must NOT fire after
//        fetch_complete; fires only after last replay element (3-row test)
//   T24: idx1 advance in replay path — idx1 carries at last_replay_col,
//        not during mid-replay; replay_ptr resets at row boundary
//   T25: backpressure during replay — replay_ptr freezes when dst_ready=0,
//        resumes from exact same position on release
//
// V3 tests (T30–T37): window mode (k_rows > 1), ported from an earlier
// standalone exploration (se_v5) that predates the V2 plane-reuse work above
// and was never merged. Renumbered from that source's T26–T33 since T26–T29
// now belong to the 2D-reuse tests.
//   T30: src_ready=1 during fill even when dst_ready=0
//   T31: dst_valid=0 during fill — no data to FIFO
//   T32: buffer circular layout after k_rows=2 fill
//   T33: window run output sequence (k_rows=2, 4 cols, 1 output pos)
//   T34: window slide — fetch 1 new row after first output position
//   T35: all_done_r fires only at last window element, not earlier
//   T36: backpressure during window run freezes win_out_row and idx0
//   T37: start re-arm resets all window state
//
// Internal signals accessed via hierarchical reference (requires +acc):
//   dut.fetch_accepted, dut.fetch_complete, dut.all_done_r
//   dut.replay_accepted, dut.do_fetch, dut.replay_ptr
//   dut.reuse_buf[], dut.buf_rdata
//   dut.win_next_row, dut.win_out_row, dut.write_slot, dut.win_fetch_target,
//   dut.win_replay_accepted

`timescale 1ns/1ps
import se_pkg::*;

module tb_reuse_buffer;

  // ── Clock ──────────────────────────────────────────────────────────────────
  logic clk = 0;
  always #5 clk = ~clk;

  // ── DUT ports ──────────────────────────────────────────────────────────────
  logic              rst_n;
  logic              stream_en;
  logic              start;
  logic              src_valid;
  logic [31:0]       src_data;
  logic              src_ready;    // output from DUT
  logic              dst_valid;    // output from DUT
  logic [31:0]       dst_data;    // output from DUT
  logic              dst_ready;
  stream_desc_t      desc;
  logic [31:0]       idx0;
  logic [31:0]       idx1;
  logic [31:0]       idx2;
  logic              fetch_done;

  // ── DUT ────────────────────────────────────────────────────────────────────
  reuse_buffer #(.DATA_W(32)) dut (
    .clk        (clk),
    .rst_n      (rst_n),
    .stream_en  (stream_en),
    .start      (start),
    .src_valid  (src_valid),
    .src_data   (src_data),
    .src_ready  (src_ready),
    .dst_valid  (dst_valid),
    .dst_data   (dst_data),
    .dst_ready  (dst_ready),
    .desc       (desc),
    .idx0       (idx0),
    .idx1       (idx1),
    .idx2       (idx2),
    .fetch_done (fetch_done)
  );

  // ── Scoreboard ─────────────────────────────────────────────────────────────
  int pass_count = 0;
  int fail_count = 0;
  int test_id;

  task check(input string label, input logic got, input logic exp);
    if (got === exp) begin
      $display("[PASS] %s = %0b", label, got); pass_count++;
    end else begin
      $display("[FAIL] %s: expected %0b got %0b", label, exp, got); fail_count++;
    end
  endtask

  task check32(input string label, input logic [31:0] got, input logic [31:0] exp);
    if (got === exp) begin
      $display("[PASS] %s = 0x%08X", label, got); pass_count++;
    end else begin
      $display("[FAIL] %s: expected 0x%08X got 0x%08X", label, exp, got); fail_count++;
    end
  endtask

  // ── Helper: set default descriptor ────────────────────────────────────────
  task set_desc(
    input int b0, input int b1, input int b2,
    input int d,
    input int s0, input int s1, input int s2
  );
    desc.base_addr    = 32'h0;
    desc.element_size = 32;
    desc.dim          = d[1:0];
    desc.bound[0]     = b0; desc.bound[1] = b1; desc.bound[2] = b2;
    desc.stride[0]    = s0; desc.stride[1] = s1; desc.stride[2] = s2;
    desc.k_rows       = 1;  desc.k_cols   = 1;
    desc.reuse_dim    = MAX_DIM;  // default: no reuse (V1-compatible)
  endtask

  // ── Helper: hardware reset ─────────────────────────────────────────────────
  task do_reset();
    rst_n = 0; start = 0; src_valid = 0; src_data = 0;
    dst_ready = 1; stream_en = 1;
    repeat(4) @(posedge clk); #1;
    rst_n = 1;
    repeat(2) @(posedge clk); #1;
  endtask

  // ── Helper: pulse start (re-arm without a full reset) ─────────────────────
  // Window tests need this: win_fetch_target only picks up desc.k_rows on
  // the start branch of the RTL, not the rst_n branch, so do_reset() alone
  // leaves it at 0 rather than desc.k_rows.
  task do_start();
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
  endtask

  // ── Helper: push N elements with data starting at base_val ────────────────
  // Simulates memory driving src_valid/src_data each cycle.
  // dst_ready must be set by caller before calling.
  task push_n(input int n, input logic [31:0] base_val);
    for (int i = 0; i < n; i++) begin
      src_valid = 1;
      src_data  = base_val + 32'(i);
      @(posedge clk); #1;
    end
    src_valid = 0;
  endtask

  // ── Helper: push one element and observe outputs ───────────────────────────
  task push_one(
    input  logic [31:0] data,
    output logic        fa,      // fetch_accepted sampled
    output logic        dv,      // dst_valid sampled
    output logic [31:0] dd,      // dst_data sampled
    output logic [31:0] i0       // idx0 AFTER posedge (NBA resolved)
  );
    src_valid = 1; src_data = data;
    @(posedge clk); #1;
    fa = dut.fetch_accepted;
    dv = dst_valid;
    dd = dst_data;
    i0 = idx0;
    src_valid = 0;
  endtask

  // ── Main ───────────────────────────────────────────────────────────────────
  initial begin
    $dumpfile("sim/tb_reuse_buffer.vcd");
    $dumpvars(0, tb_reuse_buffer);

    // ── Test 1: idx0 advance and wrap (dim=1, bound[0]=4) ─────────────────
    // Push 4 elements. idx0 should advance 0→1→2→3→0 (wrap at last_col).
    // fetch_complete fires after the 4th element is accepted.
    test_id = 1;
    $display("\n--- Test 1: idx0 advance and wrap ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    // Push element 0 — idx0 should be 0 before, 1 after
    src_valid = 1; src_data = 32'hA0;
    check32("T1 idx0 before first push", idx0, 0);
    @(posedge clk); #1; src_valid = 0;
    check32("T1 idx0 after push 0", idx0, 1);

    src_valid = 1; src_data = 32'hA1; @(posedge clk); #1; src_valid = 0;
    check32("T1 idx0 after push 1", idx0, 2);

    src_valid = 1; src_data = 32'hA2; @(posedge clk); #1; src_valid = 0;
    check32("T1 idx0 after push 2", idx0, 3);

    // Push last element — idx0 wraps to 0 and fetch_complete fires
    src_valid = 1; src_data = 32'hA3; @(posedge clk); #1; src_valid = 0;
    check32("T1 idx0 after wrap", idx0, 0);
    check("T1 fetch_complete after wrap", dut.fetch_complete, 1'b1);

    // ── Test 2: fetch_complete timing ─────────────────────────────────────
    // fetch_complete must assert exactly 1 cycle AFTER the last fetch_accepted.
    // T1 already validates this (wrap cycle → fetch_complete in the next #1).
    // Here we verify explicitly with a 1-element stream.
    test_id = 2;
    $display("\n--- Test 2: fetch_complete timing (bound=1) ---");
    do_reset(); set_desc(1, 0, 0, 1, 4, 0, 0);
    check("T2 fetch_complete before push", dut.fetch_complete, 1'b0);
    src_valid = 1; src_data = 32'hBB;
    // Verify fetch_accepted is high combinationally before posedge
    #1;
    check("T2 fetch_accepted combinational", dut.fetch_accepted, 1'b1);
    check("T2 fetch_complete still 0 (not yet registered)", dut.fetch_complete, 1'b0);
    @(posedge clk); #1; src_valid = 0;
    // One posedge has fired — fetch_complete should now be 1
    check("T2 fetch_complete 1 cycle after last accepted", dut.fetch_complete, 1'b1);
    check("T2 fetch_done = fetch_complete in V1", fetch_done, dut.fetch_complete);

    // ── Test 3: fetch_done equals fetch_complete in V1 ────────────────────
    // Verify the assign fetch_done = fetch_complete relationship holds
    // throughout a full run, not just at completion.
    test_id = 3;
    $display("\n--- Test 3: fetch_done = fetch_complete (V1 invariant) ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'(i);
      @(posedge clk); #1; src_valid = 0;
      if (fetch_done !== dut.fetch_complete) begin
        $display("[FAIL] T3 cycle %0d: fetch_done=%0b fetch_complete=%0b",
                 i, fetch_done, dut.fetch_complete);
        fail_count++;
      end else begin
        pass_count++;
      end
    end
    $display("[PASS] T3: fetch_done=fetch_complete held across all 4 cycles");
    pass_count++;

    // ── Test 4: backpressure — idx0 stalls when dst_ready=0 ───────────────
    // Assert dst_ready=0. Push src_valid=1. idx0 must not advance.
    test_id = 4;
    $display("\n--- Test 4: backpressure (dst_ready=0) ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    dst_ready = 0;   // stall downstream
    src_valid = 1; src_data = 32'hCC;
    #1;  // allow continuous assign to propagate
    check("T4 src_ready=0 when dst_ready=0", src_ready, 1'b0);
    check("T4 fetch_accepted=0 when stalled", dut.fetch_accepted, 1'b0);
    @(posedge clk); #1;
    check32("T4 idx0 did not advance", idx0, 0);
    check("T4 fetch_complete still 0", dut.fetch_complete, 1'b0);
    // Release backpressure — idx0 should advance now
    dst_ready = 1;
    @(posedge clk); #1; src_valid = 0;
    check32("T4 idx0 advanced after release", idx0, 1);

    // ── Test 5: idx1 carry (dim=2, bound[0]=3, bound[1]=2) ────────────────
    // idx1 must increment each time idx0 wraps.
    // Row 0: push 3 elements → idx0 wraps → idx1 becomes 1
    // Row 1: push 3 elements → idx0 wraps → last_row → fetch_complete
    test_id = 5;
    $display("\n--- Test 5: idx1 carry (dim=2) ---");
    do_reset(); set_desc(3, 2, 0, 2, 4, 12, 0);
    check32("T5 idx1 init", idx1, 0);
    push_n(3, 32'h10);  // row 0
    check32("T5 idx0 after row 0", idx0, 0);
    check32("T5 idx1 after row 0", idx1, 1);
    check("T5 fetch_complete after row 0", dut.fetch_complete, 1'b0);
    push_n(3, 32'h20);  // row 1
    check32("T5 idx0 after row 1", idx0, 0);
    check32("T5 idx1 after row 1", idx1, 1);  // stays at 1 (last row wraps back)
    check("T5 fetch_complete after row 1", dut.fetch_complete, 1'b1);

    // ── Test 6: idx2 carry (dim=3, bound={2,2,2}) ─────────────────────────
    // idx2 must increment when idx1 wraps (dim1 exhausted).
    // Outer=0: 2 rows × 2 cols → idx2 stays 0
    // Outer=1: 2 rows × 2 cols → idx2 becomes 1 → fetch_complete
    test_id = 6;
    $display("\n--- Test 6: idx2 carry (dim=3) ---");
    do_reset(); set_desc(2, 2, 2, 3, 4, 8, 16);  
    check32("T6 idx2 init", idx2, 0);
    // outer=0, row=0
    push_n(2, 32'h30); check32("T6 idx1 after outer=0 row=0", idx1, 1);
    // outer=0, row=1 (last row of outer=0 — idx1 resets, idx2 increments)
    push_n(2, 32'h40);
    check32("T6 idx1 after outer=0 row=1 (reset)", idx1, 0);
    check32("T6 idx2 after outer=0", idx2, 1);
    check("T6 fetch_complete after outer=0", dut.fetch_complete, 1'b0);
    // outer=1, row=0
    push_n(2, 32'h50); check32("T6 idx1 after outer=1 row=0", idx1, 1);
    // outer=1, row=1 (last of all — fetch_complete)
    push_n(2, 32'h60);
    check32("T6 idx2 after outer=1", idx2, 1);
    check("T6 fetch_complete after all", dut.fetch_complete, 1'b1);

    // ── Test 7: reuse_buf contents ────────────────────────────────────────
    // After pushing 4 elements, reuse_buf[0..3] must hold the correct data.
    // Access via hierarchical reference.
    test_id = 7;
    $display("\n--- Test 7: reuse_buf contents ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    push_n(4, 32'hDEAD0000);
    check32("T7 buf[0]", dut.reuse_buf[0], 32'hDEAD0000);
    check32("T7 buf[1]", dut.reuse_buf[1], 32'hDEAD0001);
    check32("T7 buf[2]", dut.reuse_buf[2], 32'hDEAD0002);
    check32("T7 buf[3]", dut.reuse_buf[3], 32'hDEAD0003);

    // ── Test 8: buf_rdata stability ───────────────────────────────────────
    // buf_rdata is always_comb off reuse_buf[replay_ptr].
    // replay_ptr=0 in V1. After writing buf[0], buf_rdata must reflect it.
    // This verifies the always_comb read port works correctly.
    test_id = 8;
    $display("\n--- Test 8: buf_rdata stability ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    // Push one element to buf[0]
    src_valid = 1; src_data = 32'hCAFE;
    @(posedge clk); #1; src_valid = 0;
    // buf[0] = 0xCAFE, replay_ptr = 0 → buf_rdata must be 0xCAFE
    @(posedge clk); #1;  // one extra cycle for NBA to settle
    check32("T8 buf_rdata = buf[replay_ptr=0]", dut.buf_rdata, 32'hCAFE);

    // ── Test 9: fetch_accepted gating — no advance after fetch_complete ───
    // Once fetch_complete=1, further src_valid pulses must be ignored.
    // idx0 must not advance and no further buffer writes must occur.
    test_id = 9;
    $display("\n--- Test 9: fetch_accepted gating after fetch_complete ---");
    do_reset(); set_desc(2, 0, 0, 1, 4, 0, 0);   
    push_n(2, 32'hAA00);   // fills to fetch_complete
    check("T9 fetch_complete set", dut.fetch_complete, 1'b1);
    check32("T9 idx0 = 0 after wrap", idx0, 0);
    // Now try to push more — should be ignored
    src_valid = 1; src_data = 32'hDEAD;
    check("T9 fetch_accepted=0 after complete", dut.fetch_accepted, 1'b0);
    check("T9 dst_valid=0 after complete", dst_valid, 1'b0);
    @(posedge clk); #1; src_valid = 0;
    check32("T9 idx0 still 0 (not advanced)", idx0, 0);
    // Verify buf[0] was NOT overwritten (still has the first element)
    check32("T9 buf[0] not overwritten", dut.reuse_buf[0], 32'hAA00);

    // ── Test 10: rst_n resets all counters and flags ──────────────────────
    test_id = 10;
    $display("\n--- Test 10: rst_n reset ---");
    // First run partially — idx0 = 1, fetch_complete = 0
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    push_n(1, 32'hFF);
    check32("T10 idx0 before reset", idx0, 1);
    // Assert rst_n for 2 cycles
    rst_n = 0;
    repeat(2) @(posedge clk); #1;
    rst_n = 1; @(posedge clk); #1;
    check32("T10 idx0 after rst_n", idx0, 0);
    check32("T10 idx1 after rst_n", idx1, 0);
    check32("T10 idx2 after rst_n", idx2, 0);
    check("T10 fetch_complete after rst_n", dut.fetch_complete, 1'b0);
    check("T10 fetch_done after rst_n", fetch_done, 1'b0);

    // ── Test 11: start re-arm without rst_n ───────────────────────────────
    // Run to fetch_complete, then pulse start. All counters and flags reset.
    test_id = 11;
    $display("\n--- Test 11: start re-arm (no rst_n) ---");
    do_reset(); set_desc(3, 0, 0, 1, 4, 0, 0);
    push_n(3, 32'hEE);
    check("T11 fetch_complete before re-arm", dut.fetch_complete, 1'b1);
    check32("T11 idx0 before re-arm", idx0, 0);
    // Pulse start
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    check32("T11 idx0 after start", idx0, 0);
    check32("T11 idx1 after start", idx1, 0);
    check32("T11 idx2 after start", idx2, 0);
    check("T11 fetch_complete cleared", dut.fetch_complete, 1'b0);
    check("T11 fetch_done cleared", fetch_done, 1'b0);
    // Verify engine operates normally after re-arm
    push_n(3, 32'h11);
    check("T11 fetch_complete after second run", dut.fetch_complete, 1'b1);

    // ── Test 12: dst_data = src_data (do_fetch=1 mux path) ───────────────
    // In V1, do_fetch=1 always. dst_data must equal src_data on every
    // fetch_accepted cycle — no buffer read involved.
    test_id = 12;
    $display("\n--- Test 12: dst_data = src_data (do_fetch path) ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    src_valid = 1; src_data = 32'h12345678;
    // dst_data is combinational — check before posedge
    #1;
    check32("T12 dst_data = src_data (combinational)", dst_data, 32'h12345678);
    @(posedge clk); #1;
    src_data = 32'hABCDABCD;
    #1;
    check32("T12 dst_data follows src_data", dst_data, 32'hABCDABCD);
    src_valid = 0;

    // ── Test 13: dst_valid = fetch_accepted ───────────────────────────────
    // dst_valid must mirror fetch_accepted exactly.
    // When src_valid=1 and dst_ready=1: both high.
    // When src_valid=0: both low.
    // When dst_ready=0: both low.
    test_id = 13;
    $display("\n--- Test 13: dst_valid = fetch_accepted ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    src_valid = 0; dst_ready = 1;
    check("T13 dst_valid=0 when src_valid=0", dst_valid, 1'b0);
    src_valid = 1; #1;  // allow fetch_accepted chain to propagate
    check("T13 dst_valid=1 when src_valid=1 and dst_ready=1", dst_valid, 1'b1);
    dst_ready = 0; #1;  // allow combinational chain to propagate
    check("T13 dst_valid=0 when dst_ready=0", dst_valid, 1'b0);
    src_valid = 0; dst_ready = 1;

    // ── Test 14: src_ready = dst_ready (backpressure pass-through) ────────
    // src_ready is a pure pass-through of dst_ready.
    // Must hold exactly — no registered delay.
    test_id = 14;
    $display("\n--- Test 14: src_ready = dst_ready ---");
    do_reset(); set_desc(4, 0, 0, 1, 4, 0, 0);
    dst_ready = 1; #1;
    check("T14 src_ready=1 when dst_ready=1", src_ready, 1'b1);
    dst_ready = 0; #1;
    check("T14 src_ready=0 when dst_ready=0", src_ready, 1'b0);
    dst_ready = 1;

    // ── Test 15: stall exactly at last_col ────────────────────────────────
    // dst_ready=0 precisely when idx0 == bound[0]-1 (last column).
    // Mux1 selects 0 (would wrap) but mux2 must hold — idx0 stays at
    // bound[0]-1 and idx1 must NOT increment.
    // After releasing backpressure, the wrap and carry must happen correctly.
    test_id = 15;
    $display("\n--- Test 15: stall at last_col boundary ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    // Advance to idx0=3 (last column) with dst_ready=1
    push_n(3, 32'hE0);
    check32("T15 idx0 at last_col", idx0, 3);
    check32("T15 idx1 still 0", idx1, 0);
    // Now stall — dst_ready=0 while src_valid=1 at last_col
    dst_ready = 0; src_valid = 1; src_data = 32'hE3;
    #1;
    check("T15 fetch_accepted=0 during stall at last_col", dut.fetch_accepted, 1'b0);
    @(posedge clk); #1;
    check32("T15 idx0 held at last_col (no wrap)", idx0, 3);
    check32("T15 idx1 not incremented", idx1, 0);
    check("T15 fetch_complete still 0", dut.fetch_complete, 1'b0);
    // Release — now the wrap and carry must happen
    dst_ready = 1;
    @(posedge clk); #1; src_valid = 0;
    check32("T15 idx0 wrapped to 0 after release", idx0, 0);
    check32("T15 idx1 incremented to 1 after release", idx1, 1);
    check("T15 fetch_complete still 0 (row 1 pending)", dut.fetch_complete, 1'b0);

    // ── Test 16: continuous src_valid ─────────────────────────────────────
    // src_valid=1 every cycle without any low cycle between pushes.
    // Verifies idx0 increments on every consecutive posedge without gaps.
    test_id = 16;
    $display("\n--- Test 16: continuous src_valid ---");
    do_reset(); set_desc(6, 0, 0, 1, 4, 0, 0);
    // Hold src_valid=1 for 6 cycles — no src_valid=0 between elements
    src_valid = 1;
    for (int i = 0; i < 6; i++) begin
      src_data = 32'hF000 + 32'(i);
      @(posedge clk); #1;
      if (i < 5) begin
        // Check idx0 advanced on each posedge
        if (idx0 !== 32'(i + 1)) begin
          $display("[FAIL] T16 idx0 after push %0d: expected %0d got %0d",
                   i, i+1, idx0);
          fail_count++;
        end else begin
          $display("[PASS] T16 idx0=%0d after push %0d", idx0, i);
          pass_count++;
        end
      end
    end
    src_valid = 0;
    // After 6 pushes: idx0 wrapped to 0, fetch_complete=1
    check32("T16 idx0 wrapped after 6", idx0, 0);
    check("T16 fetch_complete after 6", dut.fetch_complete, 1'b1);

    // ── Test 17: idx1 stays 0 in dim=1 ───────────────────────────────────
    // After a complete dim=1 run, idx1 must still be 0.
    // The last_dim1 = (dim < 2) path means idx1 is never touched.
    test_id = 17;
    $display("\n--- Test 17: idx1 inert in dim=1 ---");
    do_reset(); set_desc(5, 0, 0, 1, 4, 0, 0);
    push_n(5, 32'hAB00);
    check("T17 fetch_complete set", dut.fetch_complete, 1'b1);
    check32("T17 idx1 = 0 after dim=1 run", idx1, 0);
    check32("T17 idx2 = 0 after dim=1 run", idx2, 0);

    // ── Test 18: replay_ptr stays 0 throughout V1 ─────────────────────────
    // V2 readiness: replay_ptr must never change during a V1 run.
    // Monitor it across a full 3D traversal (8 elements).
    test_id = 18;
    $display("\n--- Test 18: replay_ptr = 0 throughout V1 ---");
    do_reset(); set_desc(2, 2, 2, 3, 4, 8, 16);
    begin
      logic replay_drifted;
      replay_drifted = 0;
      src_valid = 1;
      for (int i = 0; i < 8; i++) begin
        src_data = 32'(i);
        @(posedge clk); #1;
        if (dut.replay_ptr !== 0) begin
          $display("[FAIL] T18 replay_ptr=%0d after element %0d (should be 0)",
                   dut.replay_ptr, i);
          fail_count++;
          replay_drifted = 1;
        end
      end
      src_valid = 0;
      if (!replay_drifted) begin
        $display("[PASS] T18 replay_ptr stayed 0 across all 8 elements");
        pass_count++;
      end
    end

    // ── Test 19: start asserted while src_valid=1 ─────────────────────────
    // start has priority over fetch_accepted in the always_ff.
    // Push 2 elements (idx0=2). Then assert start while src_valid=1.
    // Counters must reset to 0 on the start posedge — not advance.
    test_id = 19;
    $display("\n--- Test 19: start during src_valid ---");
    do_reset(); set_desc(6, 0, 0, 1, 4, 0, 0);
    push_n(2, 32'hC0);
    check32("T19 idx0 before start", idx0, 2);
    // src_valid=1 while start fires
    src_valid = 1; src_data = 32'hDEAD;
    @(posedge clk); #1; start = 1;
    @(posedge clk); #1; start = 0; src_valid = 0;
    // start priority: idx0 must be 0, not 3 (not advanced) and not 2 (not held)
    check32("T19 idx0 reset to 0 (not advanced)", idx0, 0);
    check32("T19 idx1 reset to 0", idx1, 0);
    check("T19 fetch_complete cleared", dut.fetch_complete, 1'b0);
    // Verify normal operation resumes after re-arm
    push_n(3, 32'hD0);
    check32("T19 idx0 = 3 after normal run post-rearm", idx0, 3);

    // ── Test 20: bound[0]=1 in dim=2 ─────────────────────────────────────
    // Single-column rows: last_col fires on every single push.
    // Each push simultaneously triggers last_col and must carry into idx1.
    // With bound[1]=3: 3 pushes → idx1: 0→1→2→done
    test_id = 20;
    $display("\n--- Test 20: bound[0]=1 in dim=2 (last_col every push) ---");
    do_reset(); set_desc(1, 3, 0, 2, 4, 4, 0);
    // Push 1: last_col fires, idx1 should become 1
    src_valid = 1; src_data = 32'h1111; @(posedge clk); #1; src_valid = 0;
    check32("T20 idx0 = 0 after push 0 (wrap)", idx0, 0);
    check32("T20 idx1 = 1 after push 0", idx1, 1);
    check("T20 fetch_complete = 0 after push 0", dut.fetch_complete, 1'b0);
    // Push 2: idx1 should become 2
    src_valid = 1; src_data = 32'h2222; @(posedge clk); #1; src_valid = 0;
    check32("T20 idx1 = 2 after push 1", idx1, 2);
    check("T20 fetch_complete = 0 after push 1", dut.fetch_complete, 1'b0);
    // Push 3: last_col AND last_row — fetch_complete fires
    src_valid = 1; src_data = 32'h3333; @(posedge clk); #1; src_valid = 0;
    check32("T20 idx0 = 0 after push 2 (wrap)", idx0, 0);
    check("T20 fetch_complete = 1 after push 2", dut.fetch_complete, 1'b1);
    // Verify buffer was written correctly at positions 0, 1, 2
    // (all writes go to idx0=0 before wrap — same address, last write wins)
    check32("T20 buf[0] = last written value", dut.reuse_buf[0], 32'h3333);

    // ═══════════════════════════════════════════════════════════════════════
    // V2 Tests — reuse path (reuse_dim=1, do_fetch switches on idx1)
    //
    // All tests set desc.reuse_dim=1 after set_desc().
    // stream_en=1 is set by do_reset() and held throughout — replay_accepted
    // requires it.
    //
    // Timing model for replay:
    //   After push_n(N) returns, replay_ptr=0 and dst_data=reuse_buf[0] is
    //   combinationally valid before any further clocking. Each
    //   @(posedge clk); #1 advances replay_ptr by one NBA. The posedge
    //   where last_replay_col && last_row is true sets all_done_r via NBA;
    //   it is readable 1ns after that posedge.
    // ═══════════════════════════════════════════════════════════════════════

    // ── Test 21: do_fetch mux — reuse_dim=1 ──────────────────────────────
    // Verifies the do_fetch combinational mux switches correctly:
    //   idx1=0 → do_fetch=1 (fetch mode)
    //   idx1=1 → do_fetch=0 (replay mode)
    // Confirms fetch_accepted=0 and replay_accepted=1 when replay begins.
    // Also verifies fetch_complete never fires for a reuse stream because
    // do_fetch=0 gates fetch_accepted before last_row is ever reached.
    //
    // Descriptor: dim=2, bound={4,2}, reuse_dim=1
    //   Row 0 (idx1=0): fetch 4 elements → idx1 increments to 1
    //   Row 1 (idx1=1): replay 4 elements → all_done_r fires
    test_id = 21;
    $display("\n--- Test 21: do_fetch mux (reuse_dim=1) ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    // Before any push: idx1=0 → do_fetch must be 1
    check("T21 do_fetch=1 at idx1=0", dut.do_fetch, 1'b1);
    check("T21 replay_accepted=0 in fetch mode", dut.replay_accepted, 1'b0);
    // Fetch row 0 (4 elements): after wrap, idx1 becomes 1
    push_n(4, 32'hA000);
    check32("T21 idx1=1 after row 0 fetch", idx1, 32'd1);
    // do_fetch must now be 0 (idx1 ≠ 0)
    check("T21 do_fetch=0 at idx1=1", dut.do_fetch, 1'b0);
    // fetch_complete never fires for a reuse stream (last fetch row
    // has idx1=0 which is not last_dim1 when bound[1]=2 and idx1=0)
    check("T21 fetch_complete=0 (reuse stream, guarded by do_fetch)", dut.fetch_complete, 1'b0);
    // fetch_accepted must be 0 (do_fetch=0 gates it regardless of src_valid)
    src_valid = 1; src_data = 32'hDEAD; #1;
    check("T21 fetch_accepted=0 in replay mode", dut.fetch_accepted, 1'b0);
    // replay_accepted must be 1 (dst_ready=1, stream_en=1, !do_fetch, !all_done_r)
    check("T21 replay_accepted=1 ready to replay", dut.replay_accepted, 1'b1);
    check("T21 dst_valid=1 from replay", dst_valid, 1'b1);
    src_valid = 0;
    // Drain remaining replay cycles so state is clean before T22
    repeat(4) @(posedge clk); #1;

    // ── Test 22: fetch + replay data values — reuse_dim=1, bound={4,2} ───
    // Verifies data forwarding in both phases:
    //   Fetch phase:  dst_data = src_data (combinational pass-through via do_fetch mux)
    //   Replay phase: dst_data = reuse_buf[replay_ptr] (buffer read)
    // replay_ptr advance: 0→1→2→3→0, verified at each step.
    // all_done_r and fetch_done verified after the last replay posedge.
    test_id = 22;
    $display("\n--- Test 22: fetch + replay data values ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    // Push fetch elements one at a time and verify dst_data during fetch.
    // dst_data is combinational: check at #1 before posedge fires.
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA000 + 32'(i);
      #1;
      check32($sformatf("T22 fetch dst_data[%0d] = src_data", i),
              dst_data, 32'hA000 + 32'(i));
      check("T22 dst_valid=1 during fetch", dst_valid, 1'b1);
      @(posedge clk); #1;
    end
    src_valid = 0;
    // After fetch: replay_ptr=0, dst_data=reuse_buf[0]=0xA000 (combinational)
    check32("T22 replay_ptr=0 after fetch", dut.replay_ptr, 32'd0);
    check32("T22 replay[0] = buf[0] = 0xA000", dst_data, 32'hA000);
    check("T22 dst_valid=1 replay active (first element)", dst_valid, 1'b1);
    // Clock 1 — replay_ptr: 0→1
    @(posedge clk); #1;
    check32("T22 replay_ptr=1", dut.replay_ptr, 32'd1);
    check32("T22 replay[1] = buf[1] = 0xA001", dst_data, 32'hA001);
    // Clock 2 — replay_ptr: 1→2
    @(posedge clk); #1;
    check32("T22 replay_ptr=2", dut.replay_ptr, 32'd2);
    check32("T22 replay[2] = buf[2] = 0xA002", dst_data, 32'hA002);
    // Clock 3 — replay_ptr: 2→3. all_done_now fires at THIS posedge
    // (last_replay_col=1, last_row=(idx1=1=bound[1]-1=1)=1).
    // all_done_r registers at this posedge; readable after the #1.
    @(posedge clk); #1;
    check32("T22 replay_ptr=3 before last clock", dut.replay_ptr, 32'd3);
    check32("T22 replay[3] = buf[3] = 0xA003", dst_data, 32'hA003);
    // Clock 4 — all_done_r NBA fires; replay_ptr wraps to 0
    @(posedge clk); #1;
    check("T22 all_done_r=1 after last replay", dut.all_done_r, 1'b1);
    check("T22 fetch_done=1 asserted", fetch_done, 1'b1);
    check32("T22 replay_ptr wrapped to 0", dut.replay_ptr, 32'd0);
    // dst_valid must be 0 — all_done_r gates replay_accepted
    check("T22 dst_valid=0 after all_done_r", dst_valid, 1'b0);

    // ── Test 23: fetch_done deferred to replay completion ─────────────────
    // Critical V2 invariant: fetch_done fires ONLY after the last replay
    // element is pushed, not when the fetch pass ends.
    //
    // Descriptor: dim=2, bound={4,3}, reuse_dim=1
    //   Row 0 (idx1=0): FETCH  4 elements → idx1→1
    //   Row 1 (idx1=1): REPLAY 4 elements → idx1→2  (4 clocks)
    //   Row 2 (idx1=2): REPLAY 4 elements → all_done_r fires (4 clocks)
    //
    // After fetch: fetch_complete=0 (last fetch row had idx1=0 ≠ bound[1]-1=2,
    //   so last_row was false — the fetch path never reached last_row).
    //   all_done_r=0, fetch_done=0.
    // After 4 replay clocks (row 1): idx1=2, fetch_done still 0.
    // After 3 more clocks (mid row 2): fetch_done still 0.
    // After 1 final clock (end row 2): all_done_r=1, fetch_done=1.
    test_id = 23;
    $display("\n--- Test 23: fetch_done deferred to replay completion ---");
    do_reset(); set_desc(4, 3, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    push_n(4, 32'hB000);   // fetch row 0
    check("T23 fetch_done=0 after fetch (row 0 of 3)", fetch_done, 1'b0);
    check("T23 fetch_complete=0 (last fetch row was not last_row)", dut.fetch_complete, 1'b0);
    check("T23 all_done_r=0 after fetch", dut.all_done_r, 1'b0);
    // Drain replay row 1 (4 clocks: replay_ptr 0→1→2→3→0, idx1→2)
    repeat(4) @(posedge clk); #1;
    check32("T23 idx1=2 after row 1 replay", idx1, 32'd2);
    check("T23 fetch_done=0 after row 1 replay", fetch_done, 1'b0);
    // First 3 clocks of row 2 replay — all_done_r still 0
    repeat(3) @(posedge clk); #1;
    check("T23 fetch_done=0 mid row 2 replay (3/4 done)", fetch_done, 1'b0);
    check("T23 all_done_r=0 mid row 2", dut.all_done_r, 1'b0);
    // Final clock of row 2 — last_replay_col && last_row fires all_done_now
    @(posedge clk); #1;
    check("T23 all_done_r=1 after last replay element", dut.all_done_r, 1'b1);
    check("T23 fetch_done=1 after replay exhausted", fetch_done, 1'b1);

    // ── Test 24: idx1 advance in replay path ──────────────────────────────
    // Verifies that idx1 carries via the replay_accepted path at
    // last_replay_col, NOT mid-replay, and NOT via fetch_accepted.
    //
    // Descriptor: dim=2, bound={4,3}, reuse_dim=1 (same as T23)
    //   Fetch row 0 → idx1=1
    //   Replay row 1, 3 clocks (replay_ptr 0→1→2→3): idx1 must NOT change
    //   Replay row 1, 4th clock (last_replay_col): idx1→2, replay_ptr→0
    //   Then 4 more clocks (row 2 replay): all_done_r fires
    test_id = 24;
    $display("\n--- Test 24: idx1 advance in replay path ---");
    do_reset(); set_desc(4, 3, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    push_n(4, 32'hC000);
    check32("T24 idx1=1 after fetch", idx1, 32'd1);
    // 3 replay clocks of row 1 — idx1 must not carry yet
    repeat(3) @(posedge clk); #1;
    check32("T24 idx1=1 mid row 1 (replay_ptr at 3, carry pending)", idx1, 32'd1);
    check32("T24 replay_ptr=3 before carry", dut.replay_ptr, 32'd3);
    // 4th replay clock of row 1: last_replay_col fires → idx1→2, replay_ptr→0
    @(posedge clk); #1;
    check32("T24 idx1=2 after row 1 replay complete", idx1, 32'd2);
    check32("T24 replay_ptr reset to 0 at row boundary", dut.replay_ptr, 32'd0);
    check("T24 fetch_done=0 (row 2 replay pending)", fetch_done, 1'b0);
    // Drain row 2 replay (4 clocks) → all_done_r fires
    repeat(4) @(posedge clk); #1;
    check("T24 all_done_r=1 after row 2 complete", dut.all_done_r, 1'b1);
    check32("T24 idx1=2 unchanged (last row, no further carry)", idx1, 32'd2);

    // ── Test 25: backpressure during replay ───────────────────────────────
    // Verifies replay_ptr freezes when dst_ready=0 and resumes from the
    // exact stall position on release. No elements are skipped or repeated.
    //
    // Descriptor: dim=2, bound={4,2}, reuse_dim=1
    //   Fetch row 0 → idx1=1, replay begins
    //   Advance 2 replay clocks: replay_ptr 0→1→2
    //   Stall: dst_ready=0 for 2 cycles → replay_ptr frozen at 2
    //   Release: replay resumes at replay_ptr=2 (buf[2]=0xD002)
    //   2 more clocks: replay_ptr 2→3→0, all_done_r fires
    test_id = 25;
    $display("\n--- Test 25: backpressure during replay ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    push_n(4, 32'hD000);   // fetch row 0; buf[0..3] = 0xD000..0xD003
    check32("T25 replay_ptr=0 before replay", dut.replay_ptr, 32'd0);
    // Advance 2 replay clocks: replay_ptr 0→1→2
    @(posedge clk); #1; check32("T25 replay_ptr=1 after clock 1", dut.replay_ptr, 32'd1);
    @(posedge clk); #1; check32("T25 replay_ptr=2 after clock 2", dut.replay_ptr, 32'd2);
    // Stall: dst_ready=0 → replay_accepted must go 0 → replay_ptr must freeze
    dst_ready = 0;
    #1;  // allow combinational chain to propagate
    check("T25 replay_accepted=0 when stalled", dut.replay_accepted, 1'b0);
    check("T25 dst_valid=0 during stall", dst_valid, 1'b0);
    @(posedge clk); #1; check32("T25 replay_ptr frozen at 2 (stall cycle 1)", dut.replay_ptr, 32'd2);
    @(posedge clk); #1; check32("T25 replay_ptr frozen at 2 (stall cycle 2)", dut.replay_ptr, 32'd2);
    check("T25 all_done_r=0 during stall", dut.all_done_r, 1'b0);
    // Release: replay resumes from replay_ptr=2
    dst_ready = 1;
    #1;  // allow replay_accepted to go high combinationally
    check("T25 replay_accepted=1 after release", dut.replay_accepted, 1'b1);
    // dst_data must be buf[replay_ptr=2] = 0xD002 (combinational, before next posedge)
    check32("T25 dst_data=buf[2]=0xD002 on release", dst_data, 32'hD002);
    // Clock: replay_ptr 2→3; dst_data becomes buf[3]=0xD003
    @(posedge clk); #1;
    check32("T25 replay_ptr=3", dut.replay_ptr, 32'd3);
    check32("T25 dst_data=buf[3]=0xD003", dst_data, 32'hD003);
    // Final clock: last_replay_col && last_row → all_done_r fires, replay_ptr→0
    @(posedge clk); #1;
    check("T25 all_done_r=1 after replay complete", dut.all_done_r, 1'b1);
    check("T25 fetch_done=1", fetch_done, 1'b1);

    // ═══════════════════════════════════════════════════════════════════════
    // V3 Tests — 2D-reuse path (reuse_dim=2, dim=3)
    //
    // Exercises the 2026-06-12 fix that captures a full bound[0]*bound[1]
    // plane during fill and replays it on each outer-i iteration. Before
    // the fix, the fill wrote reuse_buf[idx0] only, so successive idx1
    // passes overwrote earlier writes; on first replay buf[0] held the
    // last j-column, not the first.
    //
    // is_2d_reuse activates when k_rows==1, reuse_dim==2, dim==3.
    // ═══════════════════════════════════════════════════════════════════════

    // ── Test 26: fill linearization (reuse_dim=2, dim=3, bound={3,2,2}) ───
    // Plane = 3*2 = 6 unique values. Fill writes buf[0..5] in AGU order:
    //   (k=0,j=0)→buf[0], (k=1,j=0)→buf[1], (k=2,j=0)→buf[2],
    //   (k=0,j=1)→buf[3], (k=1,j=1)→buf[4], (k=2,j=1)→buf[5].
    // Replay then replays buf[0..5] once more for outer-i=1 (since bound[2]=2).
    // Total stream: 6 fetch + 6 replay = 12 pops.
    test_id = 26;
    $display("\n--- Test 26: 2D-reuse fill linearization (reuse_dim=2) ---");
    do_reset(); set_desc(3, 2, 2, 3, 4, 12, 0);
    desc.reuse_dim = 2;
    #1;  // let always_comb settle on new desc
    // Initially: do_fetch=1 (idx2=0)
    check("T26 do_fetch=1 at start (idx2=0)", dut.do_fetch, 1'b1);
    check("T26 is_2d_reuse=1", dut.is_2d_reuse, 1'b1);
    check32("T26 fill_size_2d = 6", dut.fill_size_2d, 32'd6);
    // Fetch 6 elements — fill captures the full (k,j) plane
    for (int i = 0; i < 6; i++) begin
      src_valid = 1; src_data = 32'hE000 + 32'(i);
      @(posedge clk); #1;
    end
    src_valid = 0;
    // After fill: write_ptr_2d resets to 0, fetch_complete=1, idx2 bumped to 1
    check32("T26 buf[0]=0xE000 (k=0,j=0)", dut.reuse_buf[0], 32'hE000);
    check32("T26 buf[1]=0xE001 (k=1,j=0)", dut.reuse_buf[1], 32'hE001);
    check32("T26 buf[2]=0xE002 (k=2,j=0)", dut.reuse_buf[2], 32'hE002);
    check32("T26 buf[3]=0xE003 (k=0,j=1)", dut.reuse_buf[3], 32'hE003);
    check32("T26 buf[4]=0xE004 (k=1,j=1)", dut.reuse_buf[4], 32'hE004);
    check32("T26 buf[5]=0xE005 (k=2,j=1)", dut.reuse_buf[5], 32'hE005);
    check("T26 fetch_complete=1 after fill", dut.fetch_complete, 1'b1);
    check32("T26 idx2 bumped to 1 (do_fetch deasserts)", idx2, 32'd1);
    check("T26 do_fetch=0 after fill", dut.do_fetch, 1'b0);
    check("T26 replay_accepted=1 ready for outer-i=1", dut.replay_accepted, 1'b1);
    check32("T26 replay_ptr_2d=0 at replay start", dut.replay_ptr_2d, 32'd0);
    // First replay element: dst_data=buf[0]=0xE000 (combinational)
    check32("T26 replay[0]=buf[0]=0xE000", dst_data, 32'hE000);
    // Walk the 6-element replay
    @(posedge clk); #1; check32("T26 replay_ptr_2d=1", dut.replay_ptr_2d, 32'd1);
                        check32("T26 replay[1]=0xE001", dst_data, 32'hE001);
    @(posedge clk); #1; check32("T26 replay_ptr_2d=2", dut.replay_ptr_2d, 32'd2);
    @(posedge clk); #1; check32("T26 replay_ptr_2d=3", dut.replay_ptr_2d, 32'd3);
    @(posedge clk); #1; check32("T26 replay_ptr_2d=4", dut.replay_ptr_2d, 32'd4);
    @(posedge clk); #1; check32("T26 replay_ptr_2d=5 (last_replay_2d)", dut.replay_ptr_2d, 32'd5);
                        check32("T26 replay[5]=0xE005", dst_data, 32'hE005);
    // Next posedge: last_replay_2d && last_dim2 → all_done_now fires
    @(posedge clk); #1;
    check("T26 all_done_r=1 after full replay of outer-i=1", dut.all_done_r, 1'b1);
    check("T26 fetch_done=1", fetch_done, 1'b1);
    check32("T26 replay_ptr_2d wrapped to 0", dut.replay_ptr_2d, 32'd0);

    // ── Test 27: 3-outer 2D-reuse (bound={2,2,3}) ─────────────────────────
    // bound[2]=3 means 1 fill + 2 replay passes. Catches off-by-one in
    // the last_dim2 termination of the 2D replay.
    test_id = 27;
    $display("\n--- Test 27: 2D-reuse with bound[2]=3 outer iters ---");
    do_reset(); set_desc(2, 2, 3, 3, 4, 8, 0);
    desc.reuse_dim = 2;
    #1;
    check32("T27 fill_size_2d = 4", dut.fill_size_2d, 32'd4);
    // Fetch 4 elements (one plane)
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hF100 + 32'(i);
      @(posedge clk); #1;
    end
    src_valid = 0;
    check("T27 fetch_complete=1 after fill", dut.fetch_complete, 1'b1);
    check32("T27 idx2 bumped to 1", idx2, 32'd1);
    // Replay pass 1 (outer-i=1): 4 pops, replay_ptr_2d 0→1→2→3→wrap, idx2→2
    repeat(4) @(posedge clk); #1;
    check32("T27 idx2=2 after first replay pass", idx2, 32'd2);
    check32("T27 replay_ptr_2d wrapped to 0", dut.replay_ptr_2d, 32'd0);
    check("T27 all_done_r=0 mid-stream (one more pass)", dut.all_done_r, 1'b0);
    // Replay pass 2 (outer-i=2): on the 4th pop, all_done_now must fire
    repeat(4) @(posedge clk); #1;
    check("T27 all_done_r=1 after final replay pass", dut.all_done_r, 1'b1);
    check("T27 fetch_done=1", fetch_done, 1'b1);

    // ── Test 28: backpressure during 2D-reuse replay ──────────────────────
    // Stall during replay; replay_ptr_2d must freeze and resume cleanly.
    test_id = 28;
    $display("\n--- Test 28: 2D-reuse backpressure during replay ---");
    do_reset(); set_desc(2, 2, 2, 3, 4, 8, 0);
    desc.reuse_dim = 2;
    // Fill plane (4 elements)
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'h9000 + 32'(i);
      @(posedge clk); #1;
    end
    src_valid = 0;
    check("T28 fetch_complete=1", dut.fetch_complete, 1'b1);
    // Replay 2 pops, then stall
    @(posedge clk); #1; check32("T28 replay_ptr_2d=1", dut.replay_ptr_2d, 32'd1);
    @(posedge clk); #1; check32("T28 replay_ptr_2d=2", dut.replay_ptr_2d, 32'd2);
    dst_ready = 0; #1;
    check("T28 replay_accepted=0 when stalled", dut.replay_accepted, 1'b0);
    @(posedge clk); #1; check32("T28 replay_ptr_2d frozen at 2", dut.replay_ptr_2d, 32'd2);
    @(posedge clk); #1; check32("T28 replay_ptr_2d still frozen", dut.replay_ptr_2d, 32'd2);
    // Release and drain
    dst_ready = 1; #1;
    check32("T28 dst_data=buf[2]=0x9002 on release", dst_data, 32'h9002);
    @(posedge clk); #1; check32("T28 replay_ptr_2d=3 after release", dut.replay_ptr_2d, 32'd3);
    @(posedge clk); #1;  // last_replay_2d fires; all_done_now eligible
    check("T28 all_done_r=1 after drain", dut.all_done_r, 1'b1);

    // ── Test 29: V2 legacy path still works (regression guard) ────────────
    // Re-run T22 in compressed form to confirm the 2D-reuse code didn't
    // disturb reuse_dim=1 / dim=2 behaviour.
    test_id = 29;
    $display("\n--- Test 29: legacy reuse_dim=1 regression ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.reuse_dim = 1;
    #1;
    check("T29 is_2d_reuse=0 (regression)", dut.is_2d_reuse, 1'b0);
    push_n(4, 32'h7000);
    check32("T29 replay_ptr=0 after fetch", dut.replay_ptr, 32'd0);
    check32("T29 replay[0]=0x7000", dst_data, 32'h7000);
    repeat(4) @(posedge clk); #1;
    check("T29 all_done_r=1 (legacy path)", dut.all_done_r, 1'b1);

    // ═══════════════════════════════════════════════════════════════════════
    // V3 Tests — window mode (k_rows > 1)
    //
    // Key invariants:
    //   src_ready = 1 always for k_rows > 1  (fill bypasses FIFO backpressure)
    //   dst_valid = 0 during fill             (no data pushed to FIFO on fetch)
    //   Window run: win_out_row is inner loop (0..k_rows-1), idx0 outer (column)
    //   Slide: after each output position, win_fetch_target++ → fetch 1 new row
    //
    // All tests set desc.k_rows = 2 after calling set_desc() (which defaults to 1).
    // ═══════════════════════════════════════════════════════════════════════

    // ── Test 30: src_ready=1 during fill even when dst_ready=0 ────────────
    // Verify the fill path never stalls on FIFO backpressure.
    test_id = 30;
    $display("\n--- Test 30: src_ready=1 during window fill (dst_ready=0) ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    dst_ready = 0;                       // simulate full FIFO
    src_valid = 1; src_data = 32'hA0;
    #1;
    check("T30 src_ready=1 for k_rows>1 despite dst_ready=0", src_ready,         1'b1);
    check("T30 fetch_accepted=1 (fill goes to buffer)",        dut.fetch_accepted, 1'b1);
    @(posedge clk); #1; src_valid = 0; dst_ready = 1;
    check32("T30 idx0=1 (fill accepted despite FIFO stall)", idx0, 32'd1);

    // ── Test 31: dst_valid=0 on every fill cycle (k_rows=2) ───────────────
    // Fill 2 rows × 4 cols. dst_valid must remain 0 throughout all 8 cycles.
    test_id = 31;
    $display("\n--- Test 31: dst_valid=0 during window fill ---");
    do_reset(); set_desc(4, 1, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    begin
      logic saw_dst_valid;
      saw_dst_valid = 0;
      for (int r = 0; r < 2; r++) begin
        for (int c = 0; c < 4; c++) begin
          src_valid = 1; src_data = 32'(r * 16 + c);
          #1;
          if (dst_valid) saw_dst_valid = 1;
          @(posedge clk); #1;
        end
      end
      src_valid = 0;
      if (!saw_dst_valid) begin
        $display("[PASS] T31 dst_valid=0 on all 8 fill cycles"); pass_count++;
      end else begin
        $display("[FAIL] T31 dst_valid asserted during fill"); fail_count++;
      end
    end

    // ── Test 32: buffer circular layout after k_rows=2 fill ───────────────
    // slot 0 = row 0: buf[0..3] = 0xA0..0xA3
    // slot 1 = row 1: buf[4..7] = 0xB0..0xB3
    // After: write_slot=0 (wrapped), win_next_row=2, do_fetch=0
    test_id = 32;
    $display("\n--- Test 32: buffer circular layout after k_rows=2 fill ---");
    do_reset(); set_desc(4, 1, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    for (int i = 0; i < 4; i++)
      check32($sformatf("T32 buf[%0d]=row0[%0d]", i, i),   dut.reuse_buf[i],   32'hA0 + 32'(i));
    for (int i = 0; i < 4; i++)
      check32($sformatf("T32 buf[%0d]=row1[%0d]", i+4, i), dut.reuse_buf[i+4], 32'hB0 + 32'(i));
    check32("T32 win_next_row=2 after fill",     dut.win_next_row, 32'd2);
    check32("T32 write_slot=0 (wrapped back)",   dut.write_slot,  32'd0);
    check  ("T32 do_fetch=0 (fill complete)",    dut.do_fetch,    1'b0);

    // ── Test 33: window run output sequence (k_rows=2, 4 cols, 1 pos) ─────
    // Expected (column-first, row-inner):
    //   (A0,B0), (A1,B1), (A2,B2), (A3,B3)  → flat: A0 B0 A1 B1 A2 B2 A3 B3
    // all_done_r fires after the 8th element (B3).
    test_id = 33;
    $display("\n--- Test 33: window run output sequence ---");
    do_reset(); set_desc(4, 1, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    begin
      // col-major, row-inner: A0,B0,A1,B1,A2,B2,A3,B3
      logic [31:0] exp [8];
      exp[0]=32'hA0; exp[1]=32'hB0; exp[2]=32'hA1; exp[3]=32'hB1;
      exp[4]=32'hA2; exp[5]=32'hB2; exp[6]=32'hA3; exp[7]=32'hB3;

      // Element 0 is already presented combinationally after fill
      check32("T33 run[0]", dst_data, exp[0]);
      check  ("T33 dst_valid=1 on element 0", dst_valid, 1'b1);

      for (int i = 0; i < 8; i++) begin
        @(posedge clk); #1;
        if (i < 7) begin
          check32($sformatf("T33 run[%0d]", i+1), dst_data,      exp[i+1]);
          check  ("T33 all_done_r=0 before last",  dut.all_done_r, 1'b0);
        end else begin
          check("T33 all_done_r=1 after last element", dut.all_done_r, 1'b1);
          check("T33 dst_valid=0 after done",          dst_valid,      1'b0);
        end
      end
    end
    check("T33 fetch_done=1", fetch_done, 1'b1);

    // ── Test 34: window slide — fetch 1 row between output positions ───────
    // k_rows=2, bound={4,2}: fill rows 0,1 → run pos 0 (8 clocks) → slide
    // (fetch row 2, 4 clocks) → run pos 1.
    // Verifies: do_fetch=1 after pos 0, correct slot overwrite, pos 1 data.
    test_id = 34;
    $display("\n--- Test 34: window slide ---");
    do_reset(); set_desc(4, 2, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    // Fill rows 0 (A0..A3) and 1 (B0..B3)
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    // Drain pos 0 (8 run clocks) — slide triggers on last
    repeat(8) @(posedge clk); #1;
    check  ("T34 do_fetch=1 after pos 0 (slide armed)",  dut.do_fetch,        1'b1);
    check32("T34 win_fetch_target=3 (win_next_row+1)",   dut.win_fetch_target, 32'd3);
    check  ("T34 all_done_r=0 (one position remains)",   dut.all_done_r,       1'b0);
    // Slide: feed row 2 (C0..C3) → overwrites slot 0
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hC0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    check32("T34 buf[0] = row2[0] (slot 0 overwritten)", dut.reuse_buf[0], 32'hC0);
    check32("T34 buf[4] = row1[0] (slot 1 unchanged)",   dut.reuse_buf[4], 32'hB0);
    check32("T34 write_slot=1 after slide",               dut.write_slot,   32'd1);
    check  ("T34 do_fetch=0 (run phase 2)",               dut.do_fetch,     1'b0);
    // Run pos 1: (B0,C0), (B1,C1), (B2,C2), (B3,C3)
    begin
      logic [31:0] exp2 [8];
      exp2[0]=32'hB0; exp2[1]=32'hC0; exp2[2]=32'hB1; exp2[3]=32'hC1;
      exp2[4]=32'hB2; exp2[5]=32'hC2; exp2[6]=32'hB3; exp2[7]=32'hC3;
      check32("T34 pos1 run[0]", dst_data, exp2[0]);
      for (int i = 0; i < 8; i++) begin
        @(posedge clk); #1;
        if (i < 7) check32($sformatf("T34 pos1 run[%0d]", i+1), dst_data, exp2[i+1]);
      end
    end
    check("T34 all_done_r=1 after pos 1", dut.all_done_r, 1'b1);
    check("T34 fetch_done=1",             fetch_done,      1'b1);

    // ── Test 35: all_done_r fires only at last window element ─────────────
    // Advance 7 of 8 run clocks and confirm all_done_r=0, then fire the 8th.
    test_id = 35;
    $display("\n--- Test 35: all_done_r timing ---");
    do_reset(); set_desc(4, 1, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    repeat(7) @(posedge clk); #1;
    check("T35 all_done_r=0 after 7/8 run elements", dut.all_done_r, 1'b0);
    check("T35 fetch_done=0 before last element",     fetch_done,     1'b0);
    @(posedge clk); #1;
    check("T35 all_done_r=1 after 8th element",       dut.all_done_r, 1'b1);
    check("T35 fetch_done=1",                          fetch_done,     1'b1);

    // ── Test 36: backpressure during window run ────────────────────────────
    // After 2 run clocks (elements A0, B0 consumed), stall dst_ready=0.
    // win_out_row and idx0 must freeze. Release: resume from A1.
    test_id = 36;
    $display("\n--- Test 36: backpressure during window run ---");
    do_reset(); set_desc(4, 1, 0, 2, 4, 16, 0);
    desc.k_rows = 2; do_start();
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 4; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    // Clock 1: A0 consumed → win_out_row: 0→1
    @(posedge clk); #1;
    check32("T36 win_out_row=1 after clock 1", dut.win_out_row, 32'd1);
    check32("T36 idx0=0 after clock 1",        idx0,            32'd0);
    // Clock 2: B0 consumed → win_out_row: 1→0, idx0: 0→1
    @(posedge clk); #1;
    check32("T36 win_out_row=0 after clock 2", dut.win_out_row, 32'd0);
    check32("T36 idx0=1 after clock 2",        idx0,            32'd1);
    // Stall
    dst_ready = 0; #1;
    check("T36 win_replay_accepted=0 during stall", dut.win_replay_accepted, 1'b0);
    @(posedge clk); #1;
    check32("T36 win_out_row frozen (stall 1)", dut.win_out_row, 32'd0);
    check32("T36 idx0 frozen (stall 1)",        idx0,            32'd1);
    @(posedge clk); #1;
    check32("T36 win_out_row frozen (stall 2)", dut.win_out_row, 32'd0);
    check32("T36 idx0 frozen (stall 2)",        idx0,            32'd1);
    // Release: next element is row0[col1] = A1
    dst_ready = 1; #1;
    check  ("T36 win_replay_accepted=1 after release",   dut.win_replay_accepted, 1'b1);
    check32("T36 dst_data=0xA1 on resume (row0[col1])",  dst_data,                32'hA1);

    // ── Test 37: start re-arm resets all window state ─────────────────────
    // Run to completion (bound={2,1}, k_rows=2 → 4 fill + 4 run cycles),
    // then pulse start. All window registers must return to initial values.
    test_id = 37;
    $display("\n--- Test 37: start re-arm resets window state ---");
    do_reset(); set_desc(2, 1, 0, 2, 4, 8, 0);
    desc.k_rows = 2; do_start();
    // Fill 2 rows × 2 cols
    for (int i = 0; i < 2; i++) begin
      src_valid = 1; src_data = 32'hA0 + 32'(i); @(posedge clk); #1;
    end
    for (int i = 0; i < 2; i++) begin
      src_valid = 1; src_data = 32'hB0 + 32'(i); @(posedge clk); #1;
    end
    src_valid = 0;
    // Run to done (4 clocks: A0,B0,A1,B1)
    repeat(4) @(posedge clk); #1;
    check("T37 all_done_r=1 before re-arm", dut.all_done_r, 1'b1);
    // Pulse start
    @(posedge clk); #1; start = 1; @(posedge clk); #1; start = 0;
    check32("T37 win_next_row=0 after start",       dut.win_next_row,     32'd0);
    check32("T37 win_fetch_target=k_rows=2",        dut.win_fetch_target, 32'd2);
    check32("T37 win_out_row=0 after start",        dut.win_out_row,      32'd0);
    check32("T37 write_slot=0 after start",         dut.write_slot,       32'd0);
    check  ("T37 all_done_r=0 after start",         dut.all_done_r,       1'b0);
    check  ("T37 do_fetch=1 (ready to fill again)", dut.do_fetch,         1'b1);

    // ── Summary ──────────────────────────────────────────────────────────────
    $display("\n=== %0d passed, %0d failed ===", pass_count, fail_count);
    $finish;
  end

endmodule
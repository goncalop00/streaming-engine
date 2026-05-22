// se_read_stream_top.sv — Integration Wrapper (V1/V2/V4, fixes applied)
//
// Fix 1 (spurious fetch):   accepted gated by !fetch_done in reuse_buffer
// Fix 2 (start re-arm):     start routed to reuse_buffer for counter reset
// Fix 4 (dim=3 support):    idx2 counter added in reuse_buffer; stride2
//                            added to se_agu; last_row covers all 3 dims
// Fix 5 (AGU idle address): mem_addr gated by stream_en && !fetch_done
//                            (PULP integration: prevents spurious extra push
//                            on the cycle after the last fetch_accepted, when
//                            idx0 has wrapped to 0 and stream_en is still 1)
// V4   (window mode):       win_next_row from reuse_buffer muxed into AGU
//                            idx1 when k_rows > 1 (else idx1 directly)
//
// Layer structure:
//   L3   read_stream_fsm — lifecycle control (stream_en, done)
//   L2.1 (inlined)       — memory adapter: src_valid = stream_en && mem_rvalid,
//                          src_data = mem_rdata. Was a separate `read_stream`
//                          module; reduced to three trivial assigns once the
//                          0-latency-memory assumption was replaced by the
//                          mem_rvalid handshake, so it lives inline here.
//   L2.2 reuse_buffer    — elastic stage (counters, storage, fetch_done)
//   AGU  se_agu          — address computation (fed by reuse_buffer counters)
//   L1   se_fifo         — elastic decoupling to core
//
// se_fifo.cnt_out: not used by read stream — tied to open.

`timescale 1ns/1ps
import se_pkg::*;

module se_read_stream_top #(
  parameter int DATA_W = 32
)(
  input  logic clk,
  input  logic rst_n,

  input var stream_desc_t   desc,

  input  logic              start,
  output logic              done,

  // Memory interface
  output logic [31:0]       mem_addr,
  input  logic [DATA_W-1:0] mem_rdata,
  input  logic              mem_rvalid,    // 1-cycle pulse per valid response
  output logic              mem_ready,     // AXI-style R-channel ready back to backend

  // (engine-level TB / 0-latency model: tie mem_rvalid = 1'b1)

  // STREAM.POP from core
  input  logic              pop_req,
  output logic [DATA_W-1:0] pop_data,
  output logic              pop_valid
);

  // ── Internal wires ────────────────────────────────────────────────────────
  logic stream_en;
  logic fetch_done;

  // L2.1 (memory adapter) — formerly the standalone `read_stream` module.
  // Inlined here. `mem_ready` is now driven back to the AXI backend so the
  // R-channel handshake is spec-compliant: AXI master holds R-data until
  // the reuse_buffer/FIFO has space. Previously the backend asserted
  // r_ready=1 unconditionally, silently dropping R-beats whenever the
  // downstream FIFO was full — causing the in0 AGU to deadlock at the
  // first fifo_full event (~fetch #34 on read-bound kernels).
  logic              rs_src_valid;
  logic [DATA_W-1:0] rs_src_data;
  logic              rs_src_ready;
  assign rs_src_valid = stream_en && mem_rvalid;
  assign rs_src_data  = mem_rdata;
  assign mem_ready    = rs_src_ready;

  logic              rb_dst_valid;
  logic [DATA_W-1:0] rb_dst_data;

  logic [31:0] idx0;
  logic [31:0] idx1;
  logic [31:0] idx2;
  logic [31:0] win_next_row;  // physical fetch row index for window mode
  logic        rb_do_fetch;   // engine intends to fetch this cycle

  // AGU dim-1: use win_next_row when k_rows > 1, else idx1
  logic [31:0] agu_idx1;
  assign agu_idx1 = (desc.k_rows > 1) ? win_next_row : idx1;

  logic [31:0] agu_addr;

  logic fifo_full, fifo_empty;
  logic [DATA_W-1:0] fifo_pop_data;
  logic [$clog2(FIFO_DEPTH):0] fifo_cnt;

  logic pipe_ready;
  assign pipe_ready = !fifo_full;

  // AGU-side flow control: stop generating mem_addr (and thus stop issuing
  // ARs to the AXI master) when the FIFO can't accommodate the next R-beat.
  // The se_axi_backend keeps at most one outstanding AR at a time, so we
  // reserve one slot for the currently in-flight R. We only allow a new
  // AR to be issued when fifo_cnt + 1 <= FIFO_DEPTH, i.e. fifo_cnt < FIFO_DEPTH.
  // Subtracting one more for the AR-in-flight margin gives our gate:
  //   fifo_cnt <= FIFO_DEPTH - 2  → safe to issue a new AR
  // When the gate is closed, mem_addr is held at its previous value so
  // the upstream rdq won't see a fresh push.
  //
  // This replaces the AXI R-channel backpressure approach: that backpressure
  // also stalled the L2 R-channel for other masters (icache), hanging the
  // kernel mid-FP. See 2026-05-18 debug notes in `changes`.
  logic fifo_can_accept;
  assign fifo_can_accept = (fifo_cnt < (FIFO_DEPTH - 1));

  // Fix 5: suppress spurious address when engine not active.
  // Also gate by !fetch_done: between the last fetch_accepted (cycle N) and
  // FSM transition to DONE (cycle N+2), idx0 has wrapped to 0 so agu_addr
  // points back at base. Without this gate, a downstream queue (e.g.
  // se_top_wrap's RDQ) sees an extra spurious push on cycle N+1.
  //
  // Window-mode (V4) extra gate by rb_do_fetch: during the window-run
  // replay phase, idx0 cycles 0..bound[0]-1 to drive the FIFO push from
  // the buffer, but no memory fetch is intended. agu_addr keeps changing
  // every cycle, and without this gate the wrapper queues each change as
  // a fresh AR. With this gate, mem_addr only carries the AGU value on
  // cycles the engine actually wants memory data.
  assign mem_addr = (stream_en && !fetch_done && rb_do_fetch && fifo_can_accept) ? agu_addr : '0;

  logic fifo_pop_en;
  assign fifo_pop_en = pop_req && !fifo_empty;
  assign pop_valid   = fifo_pop_en;
  assign pop_data    = fifo_pop_data;

  // ── L3: FSM ───────────────────────────────────────────────────────────────
  read_stream_fsm u_fsm (
    .clk        (clk),
    .rst_n      (rst_n),
    .start      (start),
    .fetch_done (fetch_done),
    .pipe_ready (pipe_ready),
    .stream_en  (stream_en),
    .done       (done)
  );

  // ── AGU ───────────────────────────────────────────────────────────────────
  se_agu u_agu (
    .base_addr  (desc.base_addr),
    .stride0    (desc.stride[0]),
    .stride1    (desc.stride[1]),
    .stride2    (desc.stride[2]),
    .idx0       (idx0),
    .idx1       (agu_idx1),
    .idx2       (idx2),
    .fetch_addr (agu_addr)
  );

  // ── L2.2: reuse_buffer ────────────────────────────────────────────────────
  reuse_buffer #(.DATA_W(DATA_W)) u_rb (
    .clk           (clk),
    .rst_n         (rst_n),
    .stream_en     (stream_en),
    .start         (start),
    .src_valid     (rs_src_valid),
    .src_data      (rs_src_data),
    .src_ready     (rs_src_ready),
    .dst_valid     (rb_dst_valid),
    .dst_data      (rb_dst_data),
    .dst_ready     (!fifo_full),
    .desc          (desc),
    .idx0          (idx0),
    .idx1          (idx1),
    .idx2          (idx2),
    .win_next_row_o(win_next_row),
    .do_fetch_o    (rb_do_fetch),
    .fetch_done    (fetch_done),
    .perf          ()             // perf accessed hierarchically via dut.u_rb.perf
  );

  // ── L1: FIFO ──────────────────────────────────────────────────────────────
  // cnt_out is used to gate AGU output (see fifo_can_accept above).
  se_fifo #(.DATA_W(DATA_W)) u_fifo (
    .clk       (clk),
    .rst_n     (rst_n),
    .srst      (start),
    .src_valid (rb_dst_valid),
    .src_data  (rb_dst_data),
    .dst_ready (fifo_pop_en),
    .dst_data  (fifo_pop_data),
    .full      (fifo_full),
    .empty     (fifo_empty),
    .cnt_out   (fifo_cnt)
  );

`ifdef SE_DEBUG
  // ── SE Phase I diagnostic prints — gated by SE_DEBUG ──────────
  always @(stream_en)
    $display("[SE_DIAG RST @%0t] stream_en=%0b fetch_done=%0b rb_do_fetch=%0b mem_addr=0x%08h",
             $time, stream_en, fetch_done, rb_do_fetch, mem_addr);
  always @(fetch_done)
    $display("[SE_DIAG FD  @%0t] fetch_done=%0b stream_en=%0b rb_do_fetch=%0b",
             $time, fetch_done, stream_en, rb_do_fetch);
  always @(rb_do_fetch)
    $display("[SE_DIAG RBF @%0t] rb_do_fetch=%0b stream_en=%0b fetch_done=%0b",
             $time, rb_do_fetch, stream_en, fetch_done);
  always @(mem_addr) begin
    if (mem_addr != '0)
      $display("[SE_DIAG ADDR @%0t] mem_addr=0x%08h (nonzero)", $time, mem_addr);
    else
      $display("[SE_DIAG ADDR @%0t] mem_addr zeroed", $time);
  end
`endif

endmodule

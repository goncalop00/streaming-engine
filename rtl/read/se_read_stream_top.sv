// se_read_stream_top.sv — read-stream wrapper.
//
// Wires together the four read-stream modules and holds no sequential logic
// of its own:
//   read_stream_fsm — lifecycle control (stream_en, done)
//   reuse_buffer    — elastic stage (counters, storage, fetch_done)
//   se_agu          — address computation, fed by the reuse_buffer counters
//   se_fifo         — decoupling queue to the core
//
// The memory adapter (src_valid = stream_en && mem_rvalid, src_data =
// mem_rdata) is three combinational assigns, small enough to live inline here
// rather than as a separate module. In window mode (k_rows > 1) win_next_row
// from the reuse_buffer is muxed into the AGU's idx1; otherwise idx1 is used
// directly. mem_addr is gated by stream_en && !fetch_done so the AGU's output
// only reaches the bus while a fetch is actually wanted.
//
// se_fifo.cnt_out is unused on the read side (only the write side needs it).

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

  // Memory adapter (inlined). mem_ready is driven back to the AXI backend so
  // the R-channel handshake holds R-data until the reuse_buffer/FIFO has
  // space; without it the backend would drop R-beats on a full FIFO and the
  // in0 AGU would deadlock at the first fifo_full event.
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

  // AGU-side flow control: stop generating mem_addr (and so stop issuing ARs)
  // when the FIFO cannot accommodate the next R-beat. The se_axi_backend keeps
  // at most one outstanding AR, so one FIFO slot is reserved for the in-flight
  // R; the gate fifo_cnt < FIFO_DEPTH - 1 is what remains. Gating here, rather
  // than on the AXI R-channel, avoids stalling the shared L2 R-channel for
  // other masters such as the icache.
  logic fifo_can_accept;
  assign fifo_can_accept = (fifo_cnt < (FIFO_DEPTH - 1));

  // mem_addr carries the AGU value only on cycles a memory fetch is wanted.
  // The !fetch_done gate suppresses the spurious address in the window between
  // the last fetch and the DONE transition, where idx0 has wrapped back to 0
  // and agu_addr points at the base. The rb_do_fetch gate covers window-mode
  // replay, where idx0 cycles to drive the FIFO push from the buffer but no
  // fetch is intended; without it each agu_addr change would queue a fresh AR.
  assign mem_addr = (stream_en && !fetch_done && rb_do_fetch && fifo_can_accept) ? agu_addr : '0;

  logic fifo_pop_en;
  assign fifo_pop_en = pop_req && !fifo_empty;
  assign pop_valid   = fifo_pop_en;
  assign pop_data    = fifo_pop_data;

  // ── FSM ────────────────────────────────────────────────────────────────────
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

  // ── reuse_buffer ───────────────────────────────────────────────────────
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

  // ── FIFO ───────────────────────────────────────────────────────────────────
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

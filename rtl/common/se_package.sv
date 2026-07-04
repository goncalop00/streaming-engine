// se_package.sv — types, constants, and enums for the streaming engine
// All modules import this package.
package se_pkg;

// ── Constants ────────────────────────────────────────────────────────────
localparam int MAX_DIM             = 3;
localparam int FIFO_DEPTH          = 32;
localparam int MAX_REUSE_BUF_ELEMS = 2048;
localparam int NUM_READ_STREAMS    = 2;
localparam int NUM_WRITE_STREAMS   = 1;

// ── Read stream FSM states ───────────────────────────────────────────────
typedef enum logic [1:0] {
  READ_IDLE  = 2'd0,
  READ_FETCH = 2'd1,
  READ_RUN   = 2'd2,
  READ_DONE  = 2'd3
} read_fsm_t;

// ── Control FSM states ─────────────────────────────────────────────────────
typedef enum logic [1:0] {
  STREAM_IDLE   = 2'd0,
  STREAM_ACTIVE = 2'd1,
  STREAM_DONE   = 2'd2
} stream_fsm_t;

// ── Stream descriptor ────────────────────────────────────────────────────
typedef struct {
  logic [31:0]        base_addr;
  logic [31:0]        element_size;
  logic [1:0]         dim;
  logic [31:0]        bound  [MAX_DIM];
  logic signed [31:0] stride [MAX_DIM];
  logic [31:0]        k_rows;
  logic [31:0]        k_cols;
  logic [31:0]        reuse_dim;   // MAX_DIM (3) = no reuse
} stream_desc_t;

// ── Read stream performance counters ─────────────────────────────────────
// Produced by reuse_buffer. Reset on rst_n only — accumulate across re-arms.
// Derived metrics (offline):
//   reuse_eff        = replay_count / fetch_count
//   memory_reduction = (fetch_count + replay_count) / fetch_count
typedef struct {
  logic [31:0] fetch_count;          // fetch_accepted pulses  → L2 reads
  logic [31:0] replay_count;         // replay_accepted pulses → buffer reads
  logic [31:0] active_cycles;        // fetch_accepted || replay_accepted
  logic [31:0] fetch_stall_cycles;   // wants to fetch but FIFO full
  logic [31:0] replay_stall_cycles;  // wants to replay but FIFO full
  logic [31:0] stream_done_count;    // all_done_now pulses
  logic [31:0] start_count;          // start pulses (re-arm count)
} perf_t;

// ── Write stream performance counters ────────────────────────────────────
// Produced by se_write_stream_top inline logic. Reset on rst_n only.
// Derived metrics (offline):
//   write_efficiency = active_cycles / (active_cycles + write_stall_cycles)
//   burst_utilization: verify write_count % BURST_LEN == 0 for aligned streams
typedef struct {
  logic [31:0] write_count;          // write_accepted pulses → L2 writes
  logic [31:0] write_stall_cycles;   // stream active, FIFO empty, engine waiting
  logic [31:0] active_cycles;        // write_accepted (= write_count here, kept for symmetry)
  logic [31:0] stream_done_count;    // write_complete rising edges
  logic [31:0] start_count;          // start pulses (re-arm count)
} write_perf_t;

endpackage

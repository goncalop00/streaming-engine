# Streaming Engine (SE)

A descriptor-driven memory access engine for the PULP cluster. It offloads
structured affine access patterns from the core's load-store path: two read
streams (`in0`, `in1`) and one write stream (`out0`), each with its own FSM
and an address-generation unit (AGU) that walks a multi-dimensional descriptor.

Built for the MSc dissertation *Configurable Streaming Engine for RISC-V
Systems* (Gonçalo Pereira, FEUP).

## What it does

- Bounds and strides for up to three nested loop dimensions
- `k_rows` sliding-window mode for stencil access patterns
- `reuse_dim` — the axis whose operand is held in the reuse buffer and
  replayed (`reuse_dim = MAX_DIM` disables reuse; `reuse_dim = 2` with
  `dim = 3` gives plane-level reuse for the dual-stream variant)
- Each read stream: 32-entry FIFO + 8 kB reuse buffer
- Write stream: 32-entry FIFO draining to AXI bursts, with partial-burst
  flush at descriptor completion
- Configured via MMIO registers on the peripheral bus; issues traffic on a
  dedicated AXI master port

## Layout

- `rtl/common/` — descriptor type, parameters, AGU, FIFO
- `rtl/read/` — read-stream FSM, reuse buffer, top
- `rtl/write/` — write-stream FSM, write controller, top
- `rtl/se_top.sv` — top-level wrapper
- `tb/` — per-submodule unit testbenches

## Where it sits

Cloned into `ips/se/` by the top-level
[`pulp_streaming_engine`](https://github.com/goncalop00/pulp_streaming_engine)
repo via its `ips_list.yml` manifest.

## License

Solderpad Hardware License v0.51.
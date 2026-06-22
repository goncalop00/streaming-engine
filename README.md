# Streaming Engine (SE)

Streaming Engine IP for the PULP cluster, authored for the master's
dissertation:

> **Configurable Streaming Engine for RISC-V Systems**
> Gonçalo Pereira — Faculdade de Engenharia da Universidade do Porto (FEUP)

## What it does

A descriptor-driven memory access engine that off-loads structured affine
access patterns from the core's load-store path. It exposes two read
streams (`in0`, `in1`) and one write stream (`out0`), each driven by an
independent finite-state machine and an address-generation unit (AGU) that
walks a multi-dimensional descriptor:

- **Bounds and strides** for up to three nested loop dimensions
- **`k_rows`** sliding-window mode for stencil access patterns
- **`reuse_dim`** marker that nominates the axis along which the captured
  operand is held in the reuse buffer and replayed; `reuse_dim = MAX_DIM`
  disables reuse, `reuse_dim = 2` with `dim = 3` activates plane-level
  reuse (used by the dual-stream variant)

Each read stream feeds a $32$-entry FIFO and an $8$\,kB reuse buffer; the
write stream drains a $32$-entry FIFO into AXI burst transactions, with
partial-burst flush at descriptor completion. The engine is configured
through an MMIO register file exposed on the cluster peripheral bus, and
issues its memory traffic on a dedicated AXI master port.

## Where it lives in the dissertation chain

This IP is cloned into `ips/se/` by the top-level
[`pulp_streaming_engine`](https://github.com/goncalop00/pulp_streaming_engine)
repository through its `ips_list.yml` manifest. See the top-level repo for
the full clone-and-build recipe and the cluster integration.

## Layout

- `rtl/` — synthesisable SystemVerilog
  - `common/se_package.sv` — descriptor type, parameters, register addresses
  - `read/` — read-stream FSM, AGU, FIFO, reuse buffer
  - `write/` — write-stream FSM, write controller
  - `se_ctrl.sv` — MMIO register file
  - `se_top.sv` — top-level wrapper
- `tb/` — unit testbenches per submodule

## License

Solderpad Hardware License v0.51.
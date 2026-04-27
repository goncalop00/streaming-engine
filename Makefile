# Makefile — Streaming Engine V3
# Run from the se/ root directory.
# Usage: make fifo | agu | reuse | stream | write | all | clean
#
# Folder structure:
#   rtl/common/  — se_package.sv, se_fifo.sv, se_agu.sv
#   rtl/read/    — read_stream_fsm.sv, read_stream.sv,
#                  reuse_buffer.sv, se_read_stream_top.sv
#   rtl/write/   — write_stream_fsm.sv, write_stream.sv,
#                  se_write_stream_top.sv
#   tb/read/     — tb_fifo.sv, tb_agu.sv,
#                  tb_reuse_buffer.sv, tb_read_stream.sv
#   tb/write/    — tb_write_stream.sv

VLOG = vlog
VSIM = vsim -c -voptargs=+acc

# ── RTL source lists ──────────────────────────────────────────────────────────

RTL_COMMON = rtl/common/se_package.sv  \
             rtl/common/se_fifo.sv      \
             rtl/common/se_agu.sv

RTL_READ   = $(RTL_COMMON)                        \
             rtl/read/read_stream_fsm.sv           \
             rtl/read/read_stream.sv               \
             rtl/read/reuse_buffer.sv              \
             rtl/read/se_read_stream_top.sv

RTL_WRITE  = $(RTL_COMMON)                        \
             rtl/write/write_stream_fsm.sv         \
             rtl/write/write_stream.sv             \
             rtl/write/write_ctrl.sv               \
             rtl/write/se_write_stream_top.sv

RTL_TOP    = $(RTL_READ)                          \
             $(RTL_WRITE)                          \
             rtl/se_top.sv

# ── Cluster wrapper smoke test ────────────────────────────────────────────────
# Compiles se_top_wrap and its cluster dependencies alongside the SE engine.
# Run from ips/se/ — paths to pulp_cluster RTL are relative.

PULP_RTL = ../pulp_cluster/rtl
PULP_IF  = ../pulp_soc/rtl/components/pulp_interfaces.sv
AXI_PKG  = ../axi/axi/src/axi_pkg.sv
AXI_INTF = ../axi/axi/src/axi_intf.sv

WRAP_INC = +incdir+../hier-icache/SIM +incdir+../pulp_cluster/rtl +incdir+../axi/axi/src +incdir+../axi/axi/include

RTL_WRAP = $(RTL_TOP)                              \
	           $(PULP_IF)                             \
	           $(AXI_PKG)                             \
	           $(AXI_INTF)                            \
	           $(PULP_RTL)/se_ctrl.sv                 \
	           $(PULP_RTL)/se_axi_backend.sv          \
	           $(PULP_RTL)/se_top_wrap.sv

.PHONY: all fifo agu reuse stream write top wrap clean

all: fifo agu reuse stream write top

# ── Read stream targets ───────────────────────────────────────────────────────

fifo:
	vlib work
	$(VLOG) $(RTL_COMMON) tb/read/tb_fifo.sv
	$(VSIM) tb_fifo -do "run -all; quit"

agu:
	vlib work
	$(VLOG) $(RTL_COMMON) tb/read/tb_agu.sv
	$(VSIM) tb_agu -do "run -all; quit"

reuse:
	vlib work
	$(VLOG) $(RTL_READ) tb/read/tb_reuse_buffer.sv
	$(VSIM) tb_reuse_buffer -do "run -all; quit"

stream:
	vlib work
	$(VLOG) $(RTL_READ) tb/read/tb_read_stream.sv
	$(VSIM) tb_read_stream -do "run -all; quit"

# ── Write stream targets ──────────────────────────────────────────────────────

write:
	vlib work
	$(VLOG) $(RTL_WRITE) tb/write/tb_write_stream.sv
	$(VSIM) tb_write_stream -do "run -all; quit"

# ── Top-level integration target ──────────────────────────────────────────────

top:
	vlib work
	$(VLOG) $(RTL_TOP) tb/tb_se_top.sv
	$(VSIM) tb_se_top -do "run -all; quit"

wrap:
	vlib work
	$(VLOG) $(WRAP_INC) $(RTL_WRAP) ../pulp_cluster/tb/tb_se_top_wrap.sv
	$(VSIM) tb_se_top_wrap -do "run -all; quit"

# ── Housekeeping ──────────────────────────────────────────────────────────────

clean:
	rm -rf work sim/*.vcd sim/*.wlf transcript vsim.wlf

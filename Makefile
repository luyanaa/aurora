# SX-RV integration checks. Requires verilator >= 5.020 and python3 >= 3.10.
#
#   make lint      strict lint of every SX-RV module
#   make sim       run the directed testbenches (sequencer, peripherals, lane, HBLSU, core)
#   make sim-geo   the register file at three element widths (64 / 32 / 16 bits)
#   make sim-fpu   the lane and core testbenches against the real cvfpu FMA
#   make sim-shim  the CV-X-IF shim against CVA6's own packed typedefs
#   make drivers   one driver per signal, which Verilator does not check for you
#   make area      check the CVA6 / SX-RV area budget
#   make anchors   verify the CVA6 integration anchors still exist
#   make generator regenerate the RTL header and reports/generated/*
#   make gen-check fail if the generated files are stale or an anchor drifts
#   make ppa-*     PPA flows in the IIC-OSIC-TOOLS / OpenXC7 containers (needs docker)
#   make ppa-repair buffer insertion, sizing and placed STA (host Yosys + IIC OpenROAD)
#   make check     all of the above except the ppa-* targets

VERILATOR ?= verilator
PYTHON    ?= python3
YOSYS     ?= yosys

BUILD := build

# Where the C++ compiler puts its temporaries. Verilator's generated code is large enough that /tmp as a
# tmpfs - 6 GB on this machine - runs out while linking tb_sxrv_core, and the failure looks like a compiler
# bug ("error writing to /tmp/cc....s: No space left on device") rather than like a full disk. Keeping the
# temporaries inside build/ makes the build depend on the workspace's disk, which is the one that has to
# have room anyway. Override TMPDIR on the command line to put them elsewhere.
TMPDIR ?= $(CURDIR)/$(BUILD)/tmp
export TMPDIR

# The machine's package, and the integer datapath's own. The order matters: the integer
# package imports the machine's, so the machine's has to be elaborated first.
PKG  := rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv
SEQ  := $(PKG) rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv rtl/sxrv/sxrv_vcsr.sv \
        rtl/sxrv/sxrv_sequencer.sv rtl/sxrv/sxrv_fu_null.sv
PER  := $(PKG) rtl/sxrv/sxrv_l2tlb.sv rtl/sxrv/sxrv_macrofusion.sv \
        rtl/sxrv/sxrv_vtype_cache.sv rtl/sxrv/sxrv_store_gate.sv \
        rtl/sxrv/sxrv_ptw.sv rtl/sxrv/sxrv_xlate.sv
SFU  := rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_coeff.sv \
        rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv \
        rtl/sxrv/sxrv_sfu_lane.sv rtl/sxrv/sxrv_sfu.sv rtl/sxrv/sxrv_sfu_reduce.sv
EXEC := $(PKG) $(SFU) rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_sram.sv rtl/sxrv/sxrv_fp_macro.sv rtl/sxrv/sxrv_int_adder.sv \
        rtl/sxrv/sxrv_int_alu.sv rtl/sxrv/sxrv_int_pipe.sv rtl/sxrv/sxrv_int_shift.sv rtl/sxrv/sxrv_int_mul.sv \
        rtl/sxrv/sxrv_int_mul_csa.sv rtl/sxrv/sxrv_int_fixed.sv rtl/sxrv/sxrv_int_div.sv \
        rtl/sxrv/sxrv_elem_policy.sv \
        rtl/sxrv/sxrv_groupscore.sv rtl/sxrv/sxrv_lane.sv
# The mask register's layout, shared by every consumer of a predicate.
MSK  := $(PKG) rtl/sxrv/sxrv_mask_unit.sv
# The integer datapath leaves. They are leaves for now: nothing in the core instantiates
# the adder or the shifter yet, so they carry their own benches, their own lint and their
# own formal targets, and the lane still uses the width-generic ALU.
INTD := rtl/sxrv/sxrv_int_alu.sv rtl/sxrv/sxrv_int_adder.sv rtl/sxrv/sxrv_int_shift.sv \
        rtl/sxrv/sxrv_int_mul.sv rtl/sxrv/sxrv_int_fixed.sv rtl/sxrv/sxrv_int_narrow.sv \
        rtl/sxrv/sxrv_int_widen.sv rtl/sxrv/sxrv_int_pipe.sv rtl/sxrv/sxrv_int_mul_csa.sv rtl/sxrv/sxrv_int_div.sv rtl/sxrv/sxrv_elem_policy.sv
# The matrix unit: formats and alignment, the fused dot product, the accumulator tile and the
# block that sequences them, and the FU adapter that decodes `vmmacc.k32` onto the block.
# `sxrv_mxu` is in `$(CORE)` because `sxrv_backend` instantiates it on the FU_MXU port, so every
# core-level target builds it; the pieces below it are reached through `sim-mx` as well, which
# is where their own benches live.
MX   := $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_pe.sv \
        rtl/sxrv/sxrv_mx_acc.sv rtl/sxrv/sxrv_mx_acc_pool.sv rtl/sxrv/sxrv_mx_operand.sv \
        rtl/sxrv/sxrv_mx_tilemap.sv rtl/sxrv/sxrv_mx_block.sv rtl/sxrv/sxrv_mx_bridge.sv \
        rtl/sxrv/sxrv_mx_feed.sv rtl/sxrv/sxrv_mxu.sv
# The operand store on its own: panels of A or B with an owner, a length and an epoch
# (reports/16 section 16.15).
MXO  := $(PKG) rtl/sxrv/sxrv_mx_operand.sv
# The 2D DMA: the engine and the AXI4 port built around it (reports/16 sections 16.9 and 16.10).
# Behind FU_DMA in `sxrv_backend`, which gates each launch with the queue's pre-retire commit
# grant and routes the completion bitmap to `sxrv_sequencer`'s `dma.wait`. `sim-dma` and
# `sim-dma-axi` exercise the engine and port on their own.
DMA  := $(PKG) rtl/sxrv/sxrv_dma.sv rtl/sxrv/sxrv_dma_pack.sv
# The engine plus its bus port. Both targets take the engine; only the port's own bench needs the
# wrapper, which is why there are two variables rather than one target with a longer file list.
DMAX := $(DMA) rtl/sxrv/sxrv_dma_axi.sv
# The tile transposer, which sits between the engine's write channel and its port when a descriptor
# asks for one (reports/16 section 16.12).
PACK := $(PKG) rtl/sxrv/sxrv_dma_pack.sv
CORE := $(PKG) rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv rtl/sxrv/sxrv_vcsr.sv \
        rtl/sxrv/sxrv_sequencer.sv \
        $(SFU) rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_sram.sv rtl/sxrv/sxrv_groupscore.sv \
        rtl/sxrv/sxrv_fp_macro.sv rtl/sxrv/sxrv_int_adder.sv rtl/sxrv/sxrv_int_alu.sv \
        rtl/sxrv/sxrv_int_pipe.sv rtl/sxrv/sxrv_int_shift.sv rtl/sxrv/sxrv_int_mul.sv \
        rtl/sxrv/sxrv_int_mul_csa.sv rtl/sxrv/sxrv_int_fixed.sv rtl/sxrv/sxrv_int_div.sv \
        rtl/sxrv/sxrv_int_narrow.sv rtl/sxrv/sxrv_int_widen.sv rtl/sxrv/sxrv_elem_policy.sv \
        rtl/sxrv/sxrv_lane.sv \
        rtl/sxrv/sxrv_mask_cache.sv \
        rtl/sxrv/sxrv_cvt.sv rtl/sxrv/sxrv_narrow.sv rtl/sxrv/sxrv_widen.sv \
        rtl/sxrv/sxrv_mask_unit.sv \
        rtl/sxrv/sxrv_perm.sv \
        rtl/sxrv/sxrv_vfu.sv rtl/sxrv/sxrv_fu_null.sv \
        rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_pe.sv rtl/sxrv/sxrv_mx_acc.sv \
        rtl/sxrv/sxrv_mx_acc_pool.sv rtl/sxrv/sxrv_mx_operand.sv \
        rtl/sxrv/sxrv_mx_tilemap.sv rtl/sxrv/sxrv_mx_block.sv \
        rtl/sxrv/sxrv_mx_bridge.sv rtl/sxrv/sxrv_mx_feed.sv rtl/sxrv/sxrv_mxu.sv \
        rtl/sxrv/sxrv_mx_group.sv rtl/sxrv/sxrv_mx_stream.sv \
        rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_holsu.sv rtl/sxrv/sxrv_xlate.sv \
        rtl/sxrv/sxrv_l2tlb.sv rtl/sxrv/sxrv_ptw.sv rtl/sxrv/sxrv_axi_ram.sv \
        rtl/sxrv/sxrv_dma.sv rtl/sxrv/sxrv_dma_axi.sv \
        rtl/sxrv/sxrv_backend.sv rtl/sxrv/sxrv_core.sv

# The cvfpu sources of the pinned CVA6 dependency supply the correctly rounded FP64/FP32
# FMA. They live in a nested submodule, so `make deps-fpu` initialises it once; without it
# the lanes fall back to host-double arithmetic and `make sim-fpu` refuses to run rather
# than quietly testing the wrong thing.
CVFPU_DIR := deps/cva6/core/cvfpu
CVFPU_INC := $(CVFPU_DIR)/src/common_cells/include
FPU_FLAGS := -DSXRV_USE_CVFPU -I$(CVFPU_INC) -f rtl/sxrv/cvfpu_filelist.f

# rtl/sxrv is on the include path for the generated sxrv_config.svh.
INC_DIRS   := +incdir+rtl/sxrv

LINT_FLAGS := --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
              -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-SYNCASYNCNET $(INC_DIRS)
SIM_FLAGS  := --binary --timing --assert -j 0 -Wno-fatal $(INC_DIRS)

# Extra arguments for a simulation binary, e.g. `make sim-mx-attn SIM_ARGS=+HD=32`.
SIM_ARGS  ?=
# Extra -D for the SoC build only. Used by the store-buffer depth sweep in reports/15 section
# 15.82, which needs the same recipe at several depths; empty means the RTL defaults.
# Example: make soc-build SOC_DEFS=-DSXRV_ST_FIFO=2
SOC_DEFS   ?=

.PHONY: all lint sim sim-geo sim-vrf-config sim-diff sim-fpu sim-shim sim-sfu sim-sfu-core-micro sim-sfu-micro-fpu sim-sfu-core-micro-fpu sfu-gen-check deps-fpu area anchors overlay drivers generator gen-test gen-check check clean \
        tc-encodings enc-manifest enc-gen-check sim-enc-manifest sim-diff-random spike-golden soc-build soc-stream soc-dual soc-pipe soc-prog-stream soc-prog-dual \
        soc-prog-pipe soc-prog-pipe8 soc-pipe8 soc-prog-chain soc-chain soc-prog-indep soc-indep soc-prog-indep16 soc-indep16 \
        soc-prog-satp soc-satp soc-prog-smode soc-smode soc-lat soc-prog-len soc-len soc-len-short \
        soc-prog-ulen soc-ulen soc-prog-urecov soc-urecov soc-prog-xlate soc-xlate \
        soc-stale-check soc-diff soc-diff-stream \
        soc-prog-gather soc-gather soc-diff-gather soc-prog-vs soc-vs soc-prog-trap soc-trap \
        soc-prog-irq soc-irq soc-prog-order soc-order sim-cvxif-wb ppa-repair \
        ppa-pdks ppa-inventory ppa-asic ppa-fpga ppa-cores ppa-check ppa-vrf ppa-sfu ppa-rename-group ppa-timing ppa-variants sim-mx sim-dma sim-dma-axi sim-dma-pack dma-sweep mx-elab sim-core32 sim-mx-attn \
        sim-int-alu sim-int-adder sim-int-shift sim-int-mul sim-int-narrow sim-int-widen sim-int-pipe sim-int-mul-csa sim-int-div sim-lmul sim-perm sim-mask-cache sim-int-core formal-int-adder formal-int-alu ppa-int-alu sim-hblsu-restart \
        regress-cva6 regress-cva6-prepare soc-target soc-elab soc-prog soc-sim sim-fp-owner-fpu

all: check

lint:
	@for top in sxrv_rat sxrv_viq sxrv_vcsr sxrv_sequencer; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(SEQ) || exit 1; \
	done
	@for top in sxrv_l2tlb sxrv_macrofusion sxrv_vtype_cache sxrv_store_gate; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(PER) || exit 1; \
	done
	@for top in sxrv_vrf sxrv_lane; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(EXEC) || exit 1; \
	done
	@for top in sxrv_hblsu sxrv_holsu; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top \
	    $(MSK) rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_holsu.sv || exit 1; \
	done
	@echo "lint sxrv_mask_unit"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mask_unit \
	  $(MSK) || exit 1
	@echo "lint sxrv_mask_cache"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mask_cache \
	  $(PKG) rtl/sxrv/sxrv_mask_cache.sv || exit 1
	@echo "lint sxrv_groupscore"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_groupscore \
	  $(PKG) rtl/sxrv/sxrv_groupscore.sv || exit 1
	@echo "lint sxrv_axi_ram"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_axi_ram \
	  $(PKG) rtl/sxrv/sxrv_axi_ram.sv || exit 1
	@echo "lint sxrv_memctx"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_memctx \
	  $(PKG) rtl/sxrv/sxrv_memctx.sv || exit 1
	@echo "lint sxrv_ptw"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_ptw $(PKG) \
	  rtl/sxrv/sxrv_ptw.sv || exit 1
	@echo "lint sxrv_xlate"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_xlate $(PKG) \
	  rtl/sxrv/sxrv_xlate.sv || exit 1
	@echo "lint sxrv_narrow"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_narrow \
	  $(PKG) rtl/sxrv/sxrv_elem_policy.sv rtl/sxrv/sxrv_int_narrow.sv rtl/sxrv/sxrv_narrow.sv || exit 1
	@echo "lint sxrv_widen"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_widen \
	  $(PKG) rtl/sxrv/sxrv_elem_policy.sv rtl/sxrv/sxrv_int_widen.sv rtl/sxrv/sxrv_widen.sv || exit 1
	@echo "lint sxrv_perm"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_perm \
	  $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_reduce.sv \
	  rtl/sxrv/sxrv_fp_macro.sv rtl/sxrv/sxrv_perm.sv || exit 1
	@echo "lint sxrv_core"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_core $(CORE) || exit 1
	@for top in sxrv_mx_pe sxrv_mx_acc; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(MX) || exit 1; \
	done
	@echo "lint sxrv_mx_block 4x4"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_block \
	  -GRM=4 -GRN=4 $(MX) || exit 1
	@echo "lint sxrv_mxu 4x4"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mxu \
	  -GN=4 $(MX) || exit 1
	@echo "lint sxrv_mx_operand"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_operand $(MXO) || exit 1
	@echo "lint sxrv_mx_acc_pool"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_acc_pool \
	  $(PKG) rtl/sxrv/sxrv_mx_acc.sv rtl/sxrv/sxrv_mx_acc_pool.sv || exit 1
	@echo "lint sxrv_mx_tilemap"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_tilemap \
	  $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_tilemap.sv || exit 1
	@echo "lint sxrv_mx_bridge"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_bridge \
	  $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_bridge.sv || exit 1
	@echo "lint sxrv_mx_feed"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_feed \
	  $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_feed.sv || exit 1
	@echo "lint sxrv_mx_group"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_group \
	  $(PKG) rtl/sxrv/sxrv_mx_group.sv || exit 1
	@echo "lint sxrv_mx_stream"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_stream \
	  $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_stream.sv || exit 1
	@echo "lint sxrv_dma"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_dma $(DMA) || exit 1
	@echo "lint sxrv_dma_axi"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_dma_axi $(DMAX) || exit 1
	@echo "lint sxrv_dma_pack"; $(VERILATOR) $(LINT_FLAGS) --top-module sxrv_dma_pack $(PACK) || exit 1
	@for top in sxrv_int_alu sxrv_int_adder sxrv_int_shift sxrv_int_mul sxrv_int_mul_csa sxrv_int_fixed sxrv_int_div sxrv_int_narrow sxrv_int_widen sxrv_int_pipe sxrv_elem_policy; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(PKG) $(INTD) || exit 1; \
	done

sim:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_sequencer --Mdir $(BUILD)/obj_seq \
	  -o sim_seq $(SEQ) verif/sxrv_fu_stub.sv verif/tb_sxrv_sequencer.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_seq/sim_seq
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_periph --Mdir $(BUILD)/obj_periph \
	  -o sim_periph $(PER) verif/tb_sxrv_periph.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_periph/sim_periph
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_lane --Mdir $(BUILD)/obj_lane \
	  -o sim_lane $(EXEC) verif/tb_sxrv_lane.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_lane/sim_lane
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_groupscore --Mdir $(BUILD)/obj_gsc \
	  -o sim_gsc $(PKG) rtl/sxrv/sxrv_groupscore.sv verif/tb_sxrv_groupscore.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_gsc/sim_gsc
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_ptw --Mdir $(BUILD)/obj_ptw \
	  -o sim_ptw $(PKG) rtl/sxrv/sxrv_ptw.sv verif/tb_sxrv_ptw.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_ptw/sim_ptw
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_xlate --Mdir $(BUILD)/obj_xl \
	  -o sim_xl $(PKG) rtl/sxrv/sxrv_xlate.sv verif/tb_sxrv_xlate.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_xl/sim_xl
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mask_unit --Mdir $(BUILD)/obj_mask \
	  -o sim_mask $(MSK) verif/tb_sxrv_mask_unit.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mask/sim_mask
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_hblsu_ar --Mdir $(BUILD)/obj_ar \
	  -o sim_ar $(MSK) rtl/sxrv/sxrv_hblsu.sv verif/tb_sxrv_hblsu_ar.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_ar/sim_ar
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_hblsu --Mdir $(BUILD)/obj_hblsu \
	  -o sim_hblsu $(MSK) rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_axi_ram.sv \
	  verif/tb_sxrv_hblsu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_hblsu/sim_hblsu
	# The same directed sequence at two other write-buffer depths, and the check count has to match
	# the run above at all three. Depth 2 is the case the unit used to forbid: half a lane burst, so
	# the buffer wraps before the operation ends. Depth 8 is past a lane burst, which is legal and
	# which the first attempt at this parameter got wrong by folding the depth into the count width
	# (reports/15 section 15.61).
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_hblsu --Mdir $(BUILD)/obj_hblsu_d2 \
	  -o sim_hblsu_d2 -GST_FIFO=2 $(MSK) rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_axi_ram.sv \
	  verif/tb_sxrv_hblsu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_hblsu_d2/sim_hblsu_d2
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_hblsu --Mdir $(BUILD)/obj_hblsu_d8 \
	  -o sim_hblsu_d8 -GST_FIFO=8 $(MSK) rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_axi_ram.sv \
	  verif/tb_sxrv_hblsu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_hblsu_d8/sim_hblsu_d8
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_holsu --Mdir $(BUILD)/obj_holsu \
	  -o sim_holsu $(PKG) rtl/sxrv/sxrv_holsu.sv rtl/sxrv/sxrv_axi_ram.sv \
	  verif/tb_sxrv_holsu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_holsu/sim_holsu
	$(MAKE) sim-hblsu-restart
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_core --Mdir $(BUILD)/obj_core \
	  -o sim_core $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_core/sim_core

# ---------------------------------------------------------------------------------------
# The integer datapath: the width-generic ALU, the partitioned adder with per-element
# flags, the shifter with guard and sticky, and the element policy that says which element
# of a granule is written.
#
# The leaves have their own benches because they are leaves: the adder and the shifter are
# not in the core yet, so what checks them is their own bench and their own formal proof.
# The lane bench and the core bench are the end-to-end checks, and they exercise the ALU
# through the policy.
# ---------------------------------------------------------------------------------------
# Store bus-error and restart semantics against a multi-outstanding write slave: RAM with several
# outstanding bursts and out-of-order BRESP, and a non-idempotent device region serialized by the
# unit's NONIDEM_BASE/LIMIT attribute. Every phase checks the transaction counts after restart.
sim-hblsu-restart:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_hblsu_restart --Mdir $(BUILD)/obj_hblsu_restart \
	  -o sim_hblsu_restart $(MSK) rtl/sxrv/sxrv_hblsu.sv verif/sxrv_axi_ram_multi.sv \
	  verif/tb_sxrv_hblsu_restart.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_hblsu_restart/sim_hblsu_restart

sim-int-alu:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_alu --Mdir $(BUILD)/obj_int_alu \
	  -o sim_int_alu $(PKG) rtl/sxrv/sxrv_int_adder.sv rtl/sxrv/sxrv_int_alu.sv \
	  rtl/sxrv/sxrv_int_shift.sv rtl/sxrv/sxrv_int_mul.sv rtl/sxrv/sxrv_int_fixed.sv verif/tb_sxrv_int_alu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_alu/sim_int_alu
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_elem_policy --Mdir $(BUILD)/obj_int_pol \
	  -o sim_int_pol $(PKG) rtl/sxrv/sxrv_elem_policy.sv verif/tb_sxrv_elem_policy.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_pol/sim_int_pol

sim-int-narrow:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_narrow --Mdir $(BUILD)/obj_int_narrow \
	  -o sim_int_narrow rtl/sxrv/sxrv_int_narrow.sv verif/tb_sxrv_int_narrow.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_narrow/sim_int_narrow

sim-int-widen:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_widen --Mdir $(BUILD)/obj_int_widen \
	  -o sim_int_widen rtl/sxrv/sxrv_int_widen.sv verif/tb_sxrv_int_widen.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_widen/sim_int_widen

sim-int-pipe:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_pipe --Mdir $(BUILD)/obj_int_pipe \
	  -o sim_int_pipe $(PKG) rtl/sxrv/sxrv_int_adder.sv rtl/sxrv/sxrv_int_alu.sv \
	  rtl/sxrv/sxrv_int_shift.sv rtl/sxrv/sxrv_int_mul.sv rtl/sxrv/sxrv_int_mul_csa.sv \
	  rtl/sxrv/sxrv_int_fixed.sv rtl/sxrv/sxrv_int_div.sv rtl/sxrv/sxrv_int_pipe.sv verif/tb_sxrv_int_pipe.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_pipe/sim_int_pipe

sim-mask-cache:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mask_cache --Mdir $(BUILD)/obj_mask_cache \
	  -o sim_mask_cache $(PKG) rtl/sxrv/sxrv_mask_cache.sv verif/tb_sxrv_mask_cache.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mask_cache/sim_mask_cache

sim-int-mul:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_mul --Mdir $(BUILD)/obj_int_mul \
	  -o sim_int_mul rtl/sxrv/sxrv_int_mul.sv verif/tb_sxrv_int_mul.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_mul/sim_int_mul

sim-lmul:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_lmul --Mdir $(BUILD)/obj_lmul \
	  -o sim_lmul $(PKG) rtl/sxrv/sxrv_rat.sv verif/tb_sxrv_lmul.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_lmul/sim_lmul

# The parallel allocator on its own. `sim-lmul` exercises grouping/rollback through the
# sequencer-facing model; this bench compares every allocation and bitmap status against a
# simple reference model, including exact first-free order, exhaustion, flush recovery and
# commit/remap interactions.
sim-rat:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_rat_alloc --Mdir $(BUILD)/obj_rat_alloc \
	  -o sim_rat_alloc $(PKG) rtl/sxrv/sxrv_rat.sv verif/tb_sxrv_rat_alloc.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_rat_alloc/sim_rat_alloc

# The issue queue's dependency bitmaps on their own.  The sequencer bench
# exercises the queue through the front end; this one drives it directly and
# checks the release rules - RAW on completion, chaining, the mask register,
# memory issue order, matrix accumulator order, flush - with the cycle budget
# each release is allowed.
sim-viq:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_viq --Mdir $(BUILD)/obj_viq \
	  -o sim_viq $(PKG) rtl/sxrv/sxrv_viq.sv verif/tb_sxrv_viq.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_viq/sim_viq

sim-perm:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_perm --Mdir $(BUILD)/obj_perm \
	  -o sim_perm $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_reduce.sv \
	  rtl/sxrv/sxrv_fp_macro.sv rtl/sxrv/sxrv_perm.sv verif/tb_sxrv_perm.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_perm/sim_perm

sim-int-div:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_div --Mdir $(BUILD)/obj_int_div \
	  -o sim_int_div $(PKG) rtl/sxrv/sxrv_int_div.sv verif/tb_sxrv_int_div.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_div/sim_int_div

sim-int-mul-csa:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_mul_csa --Mdir $(BUILD)/obj_int_mul_csa \
	  -o sim_int_mul_csa $(PKG) rtl/sxrv/sxrv_int_mul.sv rtl/sxrv/sxrv_int_mul_csa.sv \
	  verif/tb_sxrv_int_mul_csa.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_mul_csa/sim_int_mul_csa

sim-int-adder:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_adder --Mdir $(BUILD)/obj_int_adder \
	  -o sim_int_adder rtl/sxrv/sxrv_int_adder.sv verif/tb_sxrv_int_adder.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_adder/sim_int_adder

sim-int-shift:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_int_shift --Mdir $(BUILD)/obj_int_shift \
	  -o sim_int_shift rtl/sxrv/sxrv_int_shift.sv verif/tb_sxrv_int_shift.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_int_shift/sim_int_shift

# The integer path end to end: the lane bench (the datapath under the element policy), the
# core bench (the same thing with the sequencer, the queue and the register file around it)
# and the differential bench (the same thing against Spike).
sim-int-core:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_lane --Mdir $(BUILD)/obj_lane \
	  -o sim_lane $(EXEC) verif/tb_sxrv_lane.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_lane/sim_lane
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_core --Mdir $(BUILD)/obj_core \
	  -o sim_core $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_core/sim_core
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_diff --Mdir $(BUILD)/obj_diff \
	  -o sim_diff $(CORE) verif/tb_sxrv_diff.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_diff/sim_diff

# ---------------------------------------------------------------------------------------
# Formal: the equivalence of the adder's three structures, and of the ALU against a
# reference written the other way round.
#
# The flow is yosys' SAT solver rather than SymbiYosys: sby is not installed here, and a
# combinational equivalence between two structures is a single unbounded proof, which
# `sat -prove-asserts` does directly. The harnesses are combinational with free inputs, so
# "proved" means "for every input" and not "for the inputs the bench chose".
# ---------------------------------------------------------------------------------------
formal-int-adder:
	@mkdir -p $(BUILD)/formal
	$(YOSYS) -p "read_verilog -sv rtl/sxrv/sxrv_int_adder.sv verif/formal/fv_int_adder.sv; \
	  prep -top fv_int_adder -flatten; chformal -lower -assert; sat -verify -prove-asserts"

formal-int-alu:
	@mkdir -p $(BUILD)/formal
	$(PYTHON) scripts/run_formal_int_alu.py

# The integer leaves by gate count: the three adder structures and the ALU. Host yosys and
# no PDK, so the number answers which structure is smaller and not what the lane costs in
# square microns; the PDK flow is ppa/flows/asic_ppa.py.
ppa-int-alu:
	$(PYTHON) ppa/flows/int_alu_area.py

# The element-width geometry: the register file at 64, 32 and 16 bit elements, with the same
# 2048-bit capacity per register in all three. Nothing else in the suite can distinguish a
# datapath that follows the element width from one that has 64 baked in, because the two agree
# at 64 - this is the only check that looks at a second width.
sim-ptw:	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_ptw --Mdir $(BUILD)/obj_ptw \
	  -o sim_ptw $(PKG) rtl/sxrv/sxrv_ptw.sv verif/tb_sxrv_ptw.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_ptw/sim_ptw
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_xlate --Mdir $(BUILD)/obj_xl \
	  -o sim_xl $(PKG) rtl/sxrv/sxrv_xlate.sv verif/tb_sxrv_xlate.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_xl/sim_xl

sim-xl:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_xlate --Mdir $(BUILD)/obj_xl \
	  -o sim_xl $(PKG) rtl/sxrv/sxrv_xlate.sv verif/tb_sxrv_xlate.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_xl/sim_xl

sim-geo:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_vrf_geometry --Mdir $(BUILD)/obj_geo \
	  -o sim_geo $(PKG) rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_sram.sv verif/tb_sxrv_vrf_geometry.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_geo/sim_geo
	@echo "banks: the read-port hash, which the element-width walk cannot see"
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_vrf_banks --Mdir $(BUILD)/obj_banks \
	  -o sim_banks $(PKG) rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_sram.sv verif/tb_sxrv_vrf_banks.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_banks/sim_banks

# Three register-file memories behind one port list: the flop array, the 8 x 128x128
# 1RW SRAM and the 4 x 256x128 1R1W SRAM.  The same functional checks run on all
# three and the read-conflict/writeback/fill-denial numbers are the selection evidence
# for the two SRAM bank geometries (reports/21 section 21.62).
sim-vrf-config:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_vrf_config --Mdir $(BUILD)/obj_vrf_cfg \
	  -o sim_vrf_cfg $(PKG) rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_sram.sv verif/tb_sxrv_vrf_config.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_vrf_cfg/sim_vrf_cfg

# The matrix unit, three benches in the order the datapath is built: the fused dot product
# against exact integer arithmetic, the accumulator tile's row and column mapping and its banks,
# and the block that sequences load / k steps / store around them. The dot product is first
# because everything above it assumes one rounding per pass, and a rounding bug found at the
# top of a 32x32 array is found in the wrong module.
sim-mx:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_pe --Mdir $(BUILD)/obj_mx_pe \
	  -o sim_mx_pe $(MX) verif/tb_sxrv_mx_pe.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_pe/sim_mx_pe
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_acc --Mdir $(BUILD)/obj_mx_acc \
	  -o sim_mx_acc $(PKG) rtl/sxrv/sxrv_mx_acc.sv verif/tb_sxrv_mx_acc.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_acc/sim_mx_acc
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_block --Mdir $(BUILD)/obj_mx_block \
	  -o sim_mx_block $(MX) verif/tb_sxrv_mx_block.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_block/sim_mx_block
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_operand --Mdir $(BUILD)/obj_mx_operand \
	  -o sim_mx_operand $(MXO) verif/tb_sxrv_mx_operand.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_operand/sim_mx_operand
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_tilemap --Mdir $(BUILD)/obj_tilemap \
	  -o sim_tilemap $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_tilemap.sv \
	  verif/tb_sxrv_mx_tilemap.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_tilemap/sim_tilemap
	$(VERILATOR) $(SIM_FLAGS) -GNTILES=16 -GPHYS_TILES=8 --top-module tb_sxrv_mx_tilemap_dc \
	  --Mdir $(BUILD)/obj_tilemap_dc -o sim_tilemap_dc $(PKG) rtl/sxrv/sxrv_mx_pkg.sv \
	  rtl/sxrv/sxrv_mx_tilemap.sv verif/tb_sxrv_mx_tilemap_dc.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_tilemap_dc/sim_tilemap_dc
	$(VERILATOR) $(SIM_FLAGS) -GNTILES=32 -GPHYS_TILES=8 --top-module tb_sxrv_mx_tilemap_dc \
	  --Mdir $(BUILD)/obj_tilemap_dc32 -o sim_tilemap_dc32 $(PKG) rtl/sxrv/sxrv_mx_pkg.sv \
	  rtl/sxrv/sxrv_mx_tilemap.sv verif/tb_sxrv_mx_tilemap_dc.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_tilemap_dc32/sim_tilemap_dc32
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mxu --Mdir $(BUILD)/obj_mxu \
	  -o sim_mxu $(MX) verif/tb_sxrv_mxu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mxu/sim_mxu
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_vmrb --Mdir $(BUILD)/obj_vmrb \
	  -o sim_vmrb $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_bridge.sv \
	  verif/tb_sxrv_vmrb.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_vmrb/sim_vmrb
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_feed --Mdir $(BUILD)/obj_mx_feed \
	  -o sim_mx_feed $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_operand.sv \
	  rtl/sxrv/sxrv_mx_feed.sv verif/tb_sxrv_mx_feed.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_feed/sim_mx_feed

# The 2D DMA against a byte-addressable memory model: the descriptor fetch, the two strides, the
# partial last beat's strobes, the per-tag completion bitmap, six faulting descriptors, and both
# channels backpressured at once.
sim-dma:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_dma --Mdir $(BUILD)/obj_dma \
	  -o sim_dma $(DMA) verif/tb_sxrv_dma.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_dma/sim_dma

# The DMA through its AXI4 port: the port is instantiated with the engine inside it, so this runs
# the whole path - descriptor fetch, address generation, burst formation, page splitting, the write
# responses and the drain - against a slave that checks the four rules a burst can break instead of
# assuming them, and counts the address-channel handshakes the packing is measured by.
sim-dma-axi:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_dma_axi --Mdir $(BUILD)/obj_dma_axi \
	  -o sim_dma_axi $(DMAX) rtl/sxrv/sxrv_mx_feed.sv verif/tb_sxrv_dma_axi.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_dma_axi/sim_dma_axi

# The pack engine against a strided slab: the transpose is compared byte for byte against the
# transpose the bench computes, the second bank is shown to overlap the fill of the next tile with
# the drain of this one, a stalled drain is shown to stall the fill rather than overwrite a bank,
# and a kill is shown to drop a tile that was never visible.
# The DMA's three-dimensional design space, one elaboration per point: outstanding read bursts,
# burst length (the inner buffer's depth, which caps a run), and the bus latency the pipeline is
# supposed to cover (reports/16 section 16.17). Nothing here is a check - the bench's own checks run
# at every point, so a point that does not print is a point the design does not support - and the
# target is deliberately not part of `check`, because nine elaborations is minutes.
DMA_SWEEP_OUTST := 1 2 4
DMA_SWEEP_MAXB  := 8 16
DMA_SWEEP_RLAT  := 3
dma-sweep:
	@mkdir -p $(BUILD)
	@printf '%-6s %-6s %-6s %-8s %-8s %-8s\n' outst maxb rlat cycles rbeats beats/tx
	@for o in $(DMA_SWEEP_OUTST); do \
	  for m in $(DMA_SWEEP_MAXB); do \
	    $(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_dma_axi \
	      --Mdir $(BUILD)/obj_dma_sweep_$${o}_$${m} -o sim \
	      -GP_OUTST=$$o -GP_MAXB=$$m -GP_FIFO=$$m -GP_RLAT=$(DMA_SWEEP_RLAT) \
	      $(DMAX) rtl/sxrv/sxrv_mx_feed.sv verif/tb_sxrv_dma_axi.sv >/dev/null 2>&1 || { echo "build failed at outst=$$o maxb=$$m"; exit 1; }; \
	    line=$$($(BUILD)/obj_dma_sweep_$${o}_$${m}/sim | grep '^checks=' | tail -1); \
	    cyc=$$(echo "$$line" | sed -n 's/.*cyc=\([0-9]*\).*/\1/p'); \
	    rb=$$(echo "$$line" | sed -n 's/.*rbeats=\([0-9]*\).*/\1/p'); \
	    bptx=$$(echo "$$line" | sed -n 's/.*beats\/tx=\([0-9]*\).*/\1/p'); \
	    printf '%-6s %-6s %-6s %-8s %-8s %-8s\n' $$o $$m $(DMA_SWEEP_RLAT) $$cyc $$rb $$bptx; \
	  done; \
	done

sim-dma-pack:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_dma_pack --Mdir $(BUILD)/obj_dma_pack \
	  -o sim_dma_pack $(PACK) verif/tb_sxrv_dma_pack.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_dma_pack/sim_dma_pack

# The 32 x 32 shape of the block, which is the one reports/04 sizes and the one `sim-mx`
# deliberately does not build: it is 493 MB of generated C++ and 70 s of Verilator, and a bench
# that slow belongs where a bench that slow already is - outside `check`, like `sim-fpu`. What it
# buys is the one thing a 4 x 4 instance cannot say: that the tile the report sizes elaborates,
# all 1 024 FEDPs of it.
mx-elab:
	@echo "lint sxrv_mx_block 32x32 (the tile reports/04 sizes)"
	$(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_block $(MX)
	@echo "lint sxrv_mxu 32x32 (the unit, with the 32-wide panel store)"
	$(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mxu $(MX)
	@echo "lint sxrv_mx_feed 32x32 (the streaming frontend at the die row width)"
	$(VERILATOR) $(LINT_FLAGS) --top-module sxrv_mx_feed -GN=32 -GBYTES=64 \
	  $(PKG) rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_mx_feed.sv

# The full 32 x 32 core-level acceptance runs (reports/16 T28-T32): eight lanes, VLEN = 16 384,
# the 1 024-FEDP matrix block, expanded and packed DMA panels, GEMM, two RVV half-tile epilogues
# and stores, sixteen-block A/B double-buffer ping-pong clean and under random AXI backpressure,
# and the combined packed double-buffer K=4/K=8 comparison, all checked. Outside `check` for the same reason
# `mx-elab` is: hundreds of MB of generated C++ and minutes of compile time, while the routine
# benches exercise the reduced 8 x 8 geometry.
sim-core32:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_core32 --Mdir $(BUILD)/obj_core32 \
	  -o sim_core32 $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core32.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_core32/sim_core32

# Tensor Milestone 4: online Softmax with a resident output accumulator on the reduced 8 x 8
# tile.  The DMA fills the A/B panels, the MXU computes the score tile and then the P.V product,
# and the RVV/SFU side keeps the running row max, the running row sum and the rescaling factors
# in vector registers: the only probability block that ever exists is the 8 x 8 one the panel
# needs, and the output accumulator stays resident in the matrix unit from the first chunk to
# the last.  Outside `check` like `sim-core32`: a long program on the whole core.
sim-mx-attn:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_attn --Mdir $(BUILD)/obj_mx_attn \
	  -o sim_mx_attn $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_mx_attn.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_attn/sim_mx_attn $(SIM_ARGS)

# The CV-X-IF write-back collision bench (overlay/patches/0010).  It instantiates the
# *patched* CVA6 cvxif_fu, so it needs a materialised tree: `soc-target` applies every
# overlay patch to $(CVA6_TREE) and is the step that produces it.  The collision is the
# one CVA6's single X_WB port cannot express - a rejected issue and a returning result in
# the same cycle - so the bench drives the patched module directly with CVA6's own packed
# result typedefs.
sim-cvxif-wb: soc-target
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) -DSXRV_CVXIF \
	  +incdir+rtl/sxrv +incdir+$(CVA6_TREE)/core/include \
	  -Ideps/cva6/vendor/pulp-platform/obi/include \
	  -Ideps/cva6/vendor/pulp-platform/common_cells/include \
	  -Ideps/cva6/vendor/pulp-platform/axi/include \
	  -Ideps/cva6/core/cvfpu/src \
	  --top-module tb_sxrv_cvxif_wb --Mdir $(BUILD)/obj_cvxif_wb -o sim_cvxif_wb \
	  deps/cva6/core/cvfpu/src/common_cells/src/cf_math_pkg.sv \
	  deps/cva6/vendor/pulp-platform/obi/src/obi_pkg.sv \
	  deps/cva6/core/include/config_pkg.sv \
	  deps/cva6/config/target/cv32a60x/rtl_cfg_pkg.sv \
	  deps/cva6/core/include/riscv_pkg.sv deps/cva6/core/cvfpu/src/fpnew_pkg.sv \
	  deps/cva6/vendor/pulp-platform/axi/src/axi_pkg.sv \
	  deps/cva6/core/include/ariane_pkg.sv \
	  deps/cva6/core/include/build_config_pkg.sv \
	  $(CVA6_TREE)/core/cvxif_fu.sv verif/tb_sxrv_cvxif_wb.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_cvxif_wb/sim_cvxif_wb

# The VRF -> matrix operand bypass: `vmpanel.v` moves a vector register into an operand panel
# without touching memory at all, and the bench proves it by watching the AXI buses and the
# operand store while the matrix unit multiplies the bypassed panel.
sim-mx-v2p:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_mx_v2p --Mdir $(BUILD)/obj_mx_v2p \
	  -o sim_mx_v2p $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_mx_v2p.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_mx_v2p/sim_mx_v2p

# The differential run: a strip-mined STREAM triad produced by the toolchain, executed on the RTL
# and compared byte for byte against what Spike computed. The goldens are committed, so this needs
# neither the toolchain nor Spike to run; regenerating them does (`make spike-golden`).
diff-build:
	@test -f verif/toolchain/golden/triad_c.hex || \
	  { echo "missing goldens: run 'make spike-golden'"; exit 2; }
	@test -f verif/toolchain/golden/add32_c.hex || \
	  { echo "missing SEW-32 goldens: run 'make spike-golden'"; exit 2; }
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_diff --Mdir $(BUILD)/obj_diff \
	  -o sim_diff $(CORE) verif/tb_sxrv_diff.sv

sim-diff: diff-build
	./scripts/run_sim.sh ./$(BUILD)/obj_diff/sim_diff

# Same two execution testbenches, this time against the real cvfpu FMA instead of the
# behavioural macro-cell. Slow to build (the FPU is ~40 s of Verilator), so not in `check`.
sim-fpu:
	@test -f $(CVFPU_DIR)/src/fpnew_top.sv || \
	  { echo "cvfpu not initialised: run 'make deps-fpu'"; exit 2; }
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_fp_fma --Mdir $(BUILD)/obj_fp \
	  -o sim_fp rtl/sxrv/sxrv_fp_fma.sv verif/tb_sxrv_fp_fma.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_fp/sim_fp
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_lane --Mdir $(BUILD)/obj_lane_fpu \
	  -o sim_lane_fpu $(EXEC) verif/tb_sxrv_lane.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_lane_fpu/sim_lane_fpu
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_core --Mdir $(BUILD)/obj_core_fpu \
	  -o sim_core_fpu $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_core_fpu/sim_core_fpu

# Deterministic regeneration check for the SFU coefficient ROM and the 1586-row
# vector table.  Both scripts accept an output-directory override so the check
# never rewrites the tree.
sfu-gen-check:
	@mkdir -p $(TMPDIR)
	@tmp=$$(mktemp -d) || exit 1; \
	 SXRV_SFU_TABLE_OUT=$$tmp/sxrv_sfu_coeff.sv python3 scripts/gen_sfu_tables.py >/dev/null || { rm -rf $$tmp; exit 1; }; \
	 cmp -s $$tmp/sxrv_sfu_coeff.sv rtl/sxrv/sxrv_sfu_coeff.sv || { echo "STALE rtl/sxrv/sxrv_sfu_coeff.sv - run scripts/gen_sfu_tables.py"; rm -rf $$tmp; exit 1; }; \
	 SXRV_SFU_VECTOR_OUT=$$tmp/sfu_vectors.svh python3 scripts/gen_sfu_vectors.py >/dev/null || { rm -rf $$tmp; exit 1; }; \
	 cmp -s $$tmp/sfu_vectors.svh verif/sfu_vectors.svh || { echo "STALE verif/sfu_vectors.svh - run scripts/gen_sfu_vectors.py"; rm -rf $$tmp; exit 1; }; \
	 rm -rf $$tmp; echo "PASS SFU tables and vectors match their generators"

# Standalone SFU benches: the shared math/reference comb, the lane engine in
# both implementation options (path B PWL and path A micro-sequenced through the
# lane FP macro).  The full core acceptance is in sim (tb_sxrv_core).
sim-sfu:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) +incdir+verif --top-module tb_sxrv_sfu_math --Mdir $(BUILD)/obj_sfu_math \
	  -o sim_sfu_math $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_coeff.sv \
	  rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv verif/tb_sxrv_sfu_math.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_math/sim_sfu_math
	$(VERILATOR) $(SIM_FLAGS) +incdir+verif --top-module tb_sxrv_sfu_lane --Mdir $(BUILD)/obj_sfu_lane \
	  -o sim_sfu_lane $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_coeff.sv \
	  rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv rtl/sxrv/sxrv_sfu_lane.sv \
	  verif/tb_sxrv_sfu_lane.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_lane/sim_sfu_lane
	$(VERILATOR) $(SIM_FLAGS) +incdir+verif --top-module tb_sxrv_sfu_micro --Mdir $(BUILD)/obj_sfu_micro \
	  -o sim_sfu_micro $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_fp_macro.sv \
	  rtl/sxrv/sxrv_sfu_coeff.sv rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv \
	  rtl/sxrv/sxrv_sfu_lane.sv verif/tb_sxrv_sfu_micro.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_micro/sim_sfu_micro
	$(VERILATOR) $(SIM_FLAGS) +incdir+verif --top-module tb_sxrv_sfu_reduce --Mdir $(BUILD)/obj_sfu_red \
	  -o sim_sfu_red $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_reduce.sv \
	  verif/tb_sxrv_sfu_reduce.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_red/sim_sfu_red

# The SFU unit: the mask prefetch, the mask-cache path and the descriptor fetch, with the
# lane and the AXI port stubbed so the liveness boundaries are reachable.
sim-sfu-unit:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_sfu_unit --Mdir $(BUILD)/obj_sfu_unit \
	  -o sim_sfu_unit $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_sfu_coeff.sv \
	  rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv rtl/sxrv/sxrv_mask_unit.sv \
	  rtl/sxrv/sxrv_mask_cache.sv rtl/sxrv/sxrv_sfu.sv verif/tb_sxrv_sfu_unit.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_unit/sim_sfu_unit

# The same core-level SFU suite with the micro-sequenced SFU option selected:
# proves path A through the real lane FP macro and that the VFU and the SFU now
# overlap (the shared FP macro is arbitrated per cycle, so the old whole-operation
# serialisation and its zero-overlap cycles are gone) while producing identical
# results.
sim-sfu-core-micro:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_core -GSFU_MODE_MICRO=1 \
	  --Mdir $(BUILD)/obj_sfu_core_micro -o sim_sfu_core_micro \
	  $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_core_micro/sim_sfu_core_micro

# Path A (micro-sequenced SFU) against the real cvfpu/FPnew FMA rather than the
# behavioural macro.  Kept outside `check` for the same reason `sim-fpu` is: the
# FPnew sources add ~40 s to each Verilator build.
sim-sfu-micro-fpu:
	@test -f $(CVFPU_DIR)/src/fpnew_top.sv || \
	  { echo "cvfpu not initialised: run 'make deps-fpu'"; exit 2; }
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) +incdir+verif --top-module tb_sxrv_sfu_micro \
	  --Mdir $(BUILD)/obj_sfu_micro_fpu -o sim_sfu_micro_fpu \
	  $(PKG) rtl/sxrv/sxrv_sfu_pkg.sv rtl/sxrv/sxrv_fp_macro.sv \
	  rtl/sxrv/sxrv_sfu_coeff.sv rtl/sxrv/sxrv_sfu_range.sv rtl/sxrv/sxrv_sfu_pwl.sv \
	  rtl/sxrv/sxrv_sfu_lane.sv verif/tb_sxrv_sfu_micro.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_micro_fpu/sim_sfu_micro_fpu
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_sfu_fpu \
	  --Mdir $(BUILD)/obj_sfu_fpu -o sim_sfu_fpu rtl/sxrv/sxrv_pkg.sv \
	  rtl/sxrv/sxrv_fp_macro.sv verif/tb_sxrv_sfu_fpu.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_fpu/sim_sfu_fpu

sim-sfu-core-micro-fpu:
	@test -f $(CVFPU_DIR)/src/fpnew_top.sv || \
	  { echo "cvfpu not initialised: run 'make deps-fpu'"; exit 2; }
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_core -GSFU_MODE_MICRO=1 \
	  --Mdir $(BUILD)/obj_sfu_core_micro_fpu -o sim_sfu_core_micro_fpu \
	  $(CORE) verif/sxrv_soc_mem.sv verif/tb_sxrv_core.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_sfu_core_micro_fpu/sim_sfu_core_micro_fpu

# FP8 conversion instruction group end-to-end (widen/quantize): real core with
# the conversion engine, SFU validation/completion, and the AXI memory path.
sim-fp8cvt:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_fp8cvt --Mdir $(BUILD)/obj_fp8cvt \
	  -o sim_fp8cvt $(CORE) verif/tb_sxrv_fp8cvt.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_fp8cvt/sim_fp8cvt

sim-fp-owner:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_fp_owner --Mdir $(BUILD)/obj_fp_owner \
	  -o sim_fp_owner $(EXEC) verif/tb_sxrv_fp_owner.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_fp_owner/sim_fp_owner

# The same owner-FIFO bench against the real cvfpu/FPnew wrapper rather than the
# behavioural `real` model.  Kept outside `check` for the same reason `sim-fpu` is:
# the FPnew sources add a few minutes to the Verilator build.
sim-fp-owner-fpu:
	@test -f $(CVFPU_DIR)/src/fpnew_top.sv || \
	  { echo "cvfpu not initialised: run 'make deps-fpu'"; exit 2; }
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) $(FPU_FLAGS) --top-module tb_sxrv_fp_owner \
	  --Mdir $(BUILD)/obj_fp_owner_fpu -o sim_fp_owner_fpu \
	  $(EXEC) verif/tb_sxrv_fp_owner.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_fp_owner_fpu/sim_fp_owner_fpu

deps-fpu:
	git -C deps/cva6 submodule update --init --recursive core/cvfpu

# The shim testbench compiles CVA6's real CV-X-IF typedefs and the sequencer stack together,
# which is the only thing that proves the two worlds meet: the shim is otherwise in no
# compile. It needs the config package from the pinned submodule, not the whole core.
SHIM_PKGS := $(CVFPU_DIR)/src/common_cells/src/cf_math_pkg.sv \
             $(CVFPU_DIR)/src/fpnew_pkg.sv \
             deps/cva6/vendor/pulp-platform/obi/src/obi_pkg.sv \
             deps/cva6/core/include/config_pkg.sv \
             deps/cva6/config/target/cv32a60x/rtl_cfg_pkg.sv \
             deps/cva6/core/include/riscv_pkg.sv deps/cva6/core/include/ariane_pkg.sv \
             deps/cva6/vendor/pulp-platform/axi/src/axi_pkg.sv \
             deps/cva6/core/include/build_config_pkg.sv

sim-shim:
	@test -f $(CVFPU_DIR)/src/fpnew_pkg.sv || \
	  { echo "cvfpu not initialised: run 'make deps-fpu'"; exit 2; }
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) -Ideps/cva6/core/include +incdir+rtl/sxrv \
	  --top-module tb_sxrv_shim --Mdir $(BUILD)/obj_shim -o sim_shim \
	  $(SHIM_PKGS) rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv \
	  rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv \
	  rtl/sxrv/sxrv_sequencer.sv rtl/sxrv/sxrv_fu_null.sv overlay/sxrv_cvxif_shim.sv \
	  verif/tb_sxrv_shim.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_shim/sim_shim

area:
	$(PYTHON) scripts/check_area.py

# One driver per signal. Verilator accepts two always_ff blocks assigning the same register without a
# word - it is not a rule it implements - so this is checked here rather than trusted.
drivers:
	@$(PYTHON) scripts/check_drivers.py

anchors:
	$(PYTHON) scripts/check_anchors.py

# The anchor map says where the integration attaches; the patches say what it does there,
# in the only form a compiler can answer for. A map can still be accurate while a diff has
# drifted, so the dry run belongs in `check` next to the anchor count.
overlay:
	$(PYTHON) scripts/apply_overlay.py --check

generator:
	PYTHONPATH=generator $(PYTHON) -m sxrvgen all

gen-test:
	PYTHONPATH=generator $(PYTHON) -m unittest discover -s generator/tests -t generator -v

gen-check:
	PYTHONPATH=generator $(PYTHON) -m sxrvgen check

# PPA flows. Deliberately not part of `check`: they need docker, a 20 GB image and the
# open PDKs, none of which a plain clone has.
ppa-pdks:
	ppa/tools/fetch_pdks.sh

ppa-inventory:
	$(PYTHON) ppa/tools/inventory.py

ppa-asic:
	$(PYTHON) ppa/flows/asic_ppa.py

ppa-fpga:
	$(PYTHON) ppa/flows/fpga_ppa.py

ppa-cores:
	$(PYTHON) ppa/flows/riscv_core.py --list

ppa-check:
	$(PYTHON) ppa/tools/check_results.py

# The vector register file at geometries small enough to map. The block flow cannot measure this
# module at the baseline size - `synth` does not finish 8 kbit of it and ABC dies on 4 kbit with four
# ports - so the sweep holds storage at 2 kbit and varies ports and banks instead; reports/15 section
# 15.81 says what that is and is not good for.
ppa-vrf:
	$(PYTHON) ppa/flows/vrf_area.py

# SFU VRF-port (V0-V4) and coefficient-ROM option comparison from the measured
# small-geometry slices in ppa/results/sfu_*_sky130.csv (host sky130, no docker).
ppa-sfu:
	$(PYTHON) ppa/flows/sfu_options.py

# Generic-gate breakdown of the RAT/VIQ group-rename slices (no PDK/ABC dependency).
ppa-rename-group:
	$(PYTHON) ppa/flows/rename_group_generic.py

# Static timing on the mapped netlists: OpenSTA with a synthetic SDC, one row per
# (block, PDK, parameter) point.  The period is the PDK's ABC delay target, so the slack
# is the mapper's own target - it is not a frequency the design achieves.
ppa-timing:
	$(PYTHON) ppa/flows/asic_ppa_timing.py --csv ppa/results/asic_ppa_timing.csv

# The implementation-variant sweep: SFU path A against path B, the segmented against the
# shared-CSA multiplier, the group-score block and the register file at a reduced count.
ppa-variants:
	$(PYTHON) ppa/flows/asic_ppa_variants.py --csv ppa/results/asic_ppa_variants.csv

# Repair and placement-aware timing: maps each block with the host Yosys (reusing an
# existing point when its sidecar matches), ranks high-fanout nets, runs OpenROAD
# repair_design (buffer insertion + gate sizing), then placed timing.  Needs the IIC
# container for OpenROAD; the table is ppa/results/asic_ppa_repair.csv.
ppa-repair:
	$(PYTHON) ppa/flows/asic_ppa_repair.py

# CVA6 regression: runs the upstream core itself, not just our anchors inside it.
regress-cva6:
	$(PYTHON) regression/cva6/run.py

regress-cva6-prepare:
	$(PYTHON) regression/cva6/run.py --prepare

# The integer leaves' own benches and proofs are in `check`: they are cheap and they are the
# only checks that look at the adder's three structures or at the ALU per width. The
# end-to-end integer run (sim-int-core) is not, because `sim` and `sim-diff` already cover it.
check: lint drivers sim sim-geo sim-diff sim-mx sim-dma sim-dma-axi sim-dma-pack sim-sfu sim-sfu-core-micro sim-fp8cvt sfu-gen-check enc-gen-check sim-enc-manifest area anchors overlay gen-check tc-encodings \
      sim-int-alu sim-int-adder sim-int-shift sim-int-mul sim-int-mul-csa sim-int-narrow sim-int-widen sim-int-pipe sim-int-div sim-lmul sim-perm sim-mask-cache formal-int-adder formal-int-alu

# The decode table's encodings come from the RISC-V assembler, not from this repository:
# verif/toolchain/rvv_encodings.S is the source and the script fails if the two disagree. Skips
# cleanly when no RISC-V assembler is installed, so `make check` still works without one.
tc-encodings:
	@./scripts/check_toolchain_encodings.sh

# The encoding manifest is generated from the vendored riscv-opcodes extension tables
# (verif/opcodes/, pinned in PROVENANCE.md) and verif/opcodes/sxrv_custom.opcodes.
# The generated testbench checks the intersection of every custom mask/match with every
# standard mask/match and checks the RTL decoder does not route standard words to the
# SX FP8 conversion path. `enc-gen-check` fails if either generated file is stale.
enc-manifest:
	@python3 scripts/gen_encoding_manifest.py

enc-gen-check:
	@mkdir -p $(TMPDIR)
	@tmp=$$(mktemp -d) || exit 1; \
	 SXRV_ENC_MANIFEST_OUT=$$tmp/encoding_manifest.json \
	 SXRV_ENC_TB_OUT=$$tmp/tb_sxrv_encoding_manifest.sv \
	 python3 scripts/gen_encoding_manifest.py >/dev/null || { rm -rf $$tmp; exit 1; }; \
	 cmp -s $$tmp/encoding_manifest.json reports/generated/encoding_manifest.json || { echo "STALE reports/generated/encoding_manifest.json - run make enc-manifest"; rm -rf $$tmp; exit 1; }; \
	 cmp -s $$tmp/tb_sxrv_encoding_manifest.sv verif/tb_sxrv_encoding_manifest.sv || { echo "STALE verif/tb_sxrv_encoding_manifest.sv - run make enc-manifest"; rm -rf $$tmp; exit 1; }; \
	 rm -rf $$tmp; echo "PASS encoding manifest and conflict test match their generator"

sim-enc-manifest:
	@mkdir -p $(BUILD) $(TMPDIR)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_encoding_manifest --Mdir $(BUILD)/obj_enc_manifest \
	  -o sim_enc_manifest $(PKG) verif/tb_sxrv_encoding_manifest.sv
	./scripts/run_sim.sh ./$(BUILD)/obj_enc_manifest/sim_enc_manifest

# ---------------------------------------------------------------------------------------
# The SoC: CVA6 with the overlay applied, our RV64 target, the SX-RV backend, one memory.
#
# Three steps, deliberately separate, because they fail for different reasons and a single
# target would hide which one broke:
#
#   soc-target  materialise build/cva6/tree (pristine pinned copy + 4 patches) and install
#               soc/sxrv_c64a6 into its config/target/, where ${TARGET_CFG} looks for it
#   soc-elab    lint-only elaboration of the whole SoC: the patched core, the vector backend,
#               the two-master memory and verif/tb_sxrv_soc.sv, all in one compile
#   soc-build   build the simulation binary (every kernel shares it)
#   soc-sim     run the twelve-instruction smoke program
#   soc-stream  run the loop kernel: four strips of 256 binary64 elements at VLMAX, C = A + B
#   soc-dual    the same with a second output stream, C = A + B and D = A - B
#   soc-pipe    the same arithmetic, software-pipelined: a strip's store is issued after the next
#               strip's loads, so the memory unit and the lanes overlap (reports/15 section 15.55)
#
# None of these are part of `check`: the CVA6 sources are a submodule plus a prepared tree, so a
# machine without them must still be able to run the unit suite.
CVA6_TREE ?= build/cva6/tree

# Deterministic, not incremental: `core/` is restored to upstream and every patch is applied in
# name order. The two patches that write `core/cva6.sv` sit in the same port list, so a tree where
# the later one was applied by hand cannot be "already applied" - `git apply --reverse --check`
# compares three lines of context and the earlier patch's own added lines now sit between them.
# That check used to print a spurious error for 0004 whenever 0005 was present, and a spurious
# error next to a real one is worse than no check. Restoring `core/` first costs a second, makes
# the result independent of how the tree was left, and turns any real failure into a hard stop.
soc-target:
	@test -d $(CVA6_TREE)/.git || { echo "missing $(CVA6_TREE): run 'make regress-cva6-prepare'"; exit 2; }
	@git -C $(CVA6_TREE) checkout -- core/ 2>/dev/null || true
	@for p in overlay/patches/*.patch; do \
	  git -C $(CVA6_TREE) apply -p1 "$$PWD/$$p" || { echo "FAILED $$p"; exit 1; }; \
	  echo "applied $$p"; \
	done
	@python3 scripts/install_soc_target.py --tree $(CVA6_TREE)

# The file list is CVA6's own, plus the SX-RV sources it cannot know about. TARGET_CFG is what
# core/Flist.cva6 reads to find config/target/<cfg>/rtl_cfg_pkg.sv, so it has to be exported
# rather than passed as an argument.
# The packages go first, before CVA6's own file list: core/cva6.sv references sxrv_pkg in its port
# declaration, and Verilator wants a package declared before the file that uses it (PKGNODECL).
# sxrv_mx_pkg is here rather than left to the wildcard for the same reason the wildcard cannot be
# trusted with it: `sxrv_mx_block.sv` sorts before `sxrv_mx_pkg.sv`, so the block was compiled first
# and the whole SoC stopped with PKGNODECL. The order of an unordered list is not an interface.
SOC_PKG  := rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv rtl/sxrv/sxrv_mx_pkg.sv rtl/sxrv/sxrv_sfu_pkg.sv
SOC_SRCS := $(filter-out $(SOC_PKG),$(wildcard rtl/sxrv/*.sv)) overlay/sxrv_cvxif_shim.sv \
            verif/sxrv_soc_mem.sv verif/tb_sxrv_soc.sv

soc-elab: soc-target
	@CVA6_REPO_DIR=$(CURDIR)/$(CVA6_TREE) TARGET_CFG=sxrv_c64a6 \
	  HPDCACHE_DIR=$(CURDIR)/$(CVA6_TREE)/core/cache_subsystem/hpdcache \
	  $(VERILATOR) --lint-only --timing -DSXRV_CVXIF \
	  -Wall -Werror-IMPLICIT -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME \
	  -Wno-UNOPTFLAT -Wno-BLKANDNBLK -Wno-ASSIGNDLY -Wno-PINCONNECTEMPTY -Wno-style \
	  +incdir+rtl/sxrv +incdir+$(CVA6_TREE)/core/include \
	  $(SOC_PKG) $(CVA6_TREE)/verilator_config.vlt soc/sxrv_c64a6/verilator.vlt \
	  -f $(CVA6_TREE)/config/target/sxrv_c64a6/Flist.cva6 \
	  $(SOC_SRCS) \
	  --top-module tb_sxrv_soc && echo "elaborated tb_sxrv_soc"

soc-prog:
	@./scripts/build_soc_prog.sh soc_smoke

soc-prog-stream:
	@./scripts/build_soc_prog.sh soc_stream

soc-prog-dual:
	@./scripts/build_soc_prog.sh soc_dual

soc-prog-pipe:
	@./scripts/build_soc_prog.sh soc_pipe

# The gather kernel and its VL=64 image: the same source built at a length Spike can reach, which
# is what the per-instruction differential needs (reports/15 sections 15.85 and 15.87).
soc-prog-gather:
	@./scripts/build_soc_prog.sh soc_gather
	@SRC_NAME=soc_gather SOC_CFLAGS="-DVL=64 -DNSTRIP=16" ./scripts/build_soc_prog.sh soc_gather_vl64

# The build and the run are separate targets because the same binary runs both kernels: one
# instruction stream of twelve instructions, and one loop of sixteen strips. Rebuilding between
# them would cost five minutes per run and, worse, would hide which of the two changed.
soc-build: soc-target
	@mkdir -p $(BUILD) $(TMPDIR)
	CVA6_REPO_DIR=$(CURDIR)/$(CVA6_TREE) TARGET_CFG=sxrv_c64a6 \
	  HPDCACHE_DIR=$(CURDIR)/$(CVA6_TREE)/core/cache_subsystem/hpdcache \
	  $(VERILATOR) --binary --timing --assert -j 0 -Wno-fatal -DSXRV_CVXIF $(SOC_DEFS) \
	  +incdir+rtl/sxrv +incdir+$(CVA6_TREE)/core/include \
	  --Mdir $(BUILD)/obj_soc -o sim_soc --top-module tb_sxrv_soc \
	  $(SOC_PKG) $(CVA6_TREE)/verilator_config.vlt soc/sxrv_c64a6/verilator.vlt \
	  -f $(CVA6_TREE)/config/target/sxrv_c64a6/Flist.cva6 \
	  $(SOC_SRCS)

# A run does not rebuild. `soc-build` is explicit because a Verilator rebuild of the whole SoC is
# six minutes and iterating on a kernel must not pay it - but a run against a binary older than the
# sources is the one mistake this project has made twice, so it is refused rather than warned about.
SOC_BIN := $(BUILD)/obj_soc/sim_soc

soc-stale-check:
	@test -x $(SOC_BIN) || { echo "missing $(SOC_BIN): run 'make soc-build'"; exit 2; }
	@newest=$$(ls -t $(SOC_SRCS) $(SOC_PKG) | head -1); \
	 if [ "$$newest" -nt $(SOC_BIN) ]; then \
	   echo "REFUSING: $$newest is newer than $(SOC_BIN) - run 'make soc-build'"; exit 2; \
	 fi

soc-sim: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_smoke.hex \
	  +data=verif/toolchain/golden/soc_smoke_data.hex +kernel=smoke

# The first loop: four strips of 256 binary64 elements at VLMAX, C = A + B, with the pointers
# advanced by the *active* length vsetvli returned. Twelve allocations against a free list of 32, so a
# rename leak shows up within the first few strips - which is the reason the loop exists at all. The
# strip length is VLMAX because anything shorter never leaves lane 0 (reports/15 section 15.43).
soc-stream: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_stream.hex +kernel=stream

# The same shape with two independent output streams: C = A + B and D = A - B. One chain cannot
# exercise the second dispatch port - a store may not overtake the compute it depends on - and this
# kernel puts a ready compute and a ready store in reach of the two ports at once.
soc-dual: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_dual.hex +kernel=dual

# The same arithmetic as `stream`, scheduled so that a strip's store is issued after the next
# strip's loads: when that store finally becomes the oldest entry and dispatches, the next
# computation is already eligible on the second port. Same arrays, same checks; what it adds is the
# measurement the two-port dispatch exists for (reports/15 section 15.55).
soc-pipe: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_pipe.hex +kernel=pipe

# The same image with its four strips repeated, so seven store-completion intervals instead of three
# (reports/15 section 15.91). The second pass reuses the addresses and therefore re-writes data the
# first pass may still be draining; the values are identical, so the array check is unchanged and the
# run measures a cadence instead of a pass boundary.
soc-prog-pipe8:
	@SRC_NAME=soc_pipe SOC_CFLAGS="-DREPEAT2" ./scripts/build_soc_prog.sh soc_pipe8

soc-pipe8: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_pipe8.hex +kernel=pipe +osd=4

# The MMU witness of reports/15 section 15.94: the same `stream` program with `satp` set to Sv39 and no
# page table. A machine that honours `satp` page-faults on the first access; this run shows what the
# DUT does instead, and the `satp:` line counts the cycles the mode was on and the vector bursts
# issued under it.
# The dependent chain of reports/15 section 15.95: eight adds a strip, each reading the register the
# previous one writes. Same three arrays as `stream`, so the `chain` kernel branch checks C = 17i.
soc-prog-chain:
	@./scripts/build_soc_prog.sh soc_chain

soc-chain: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_chain.hex +kernel=chain +osd=4

# The control for the chain: the same eight adds a strip into eight destinations, so the datapath work
# is identical and no add reads what another writes. C = A + B = 3i, the expectation `stream` uses.
soc-prog-indep:
	@./scripts/build_soc_prog.sh soc_indep

soc-indep: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_indep.hex +kernel=indep +osd=4

# Sixteen adds instead of eight (reports/15 section 15.96): a strip that costs exactly twice as much says
# the per-operation cost is not being amortized, which is the difference between an operand-collector
# problem and a missing op-level pipeline.
soc-prog-indep16:
	@./scripts/build_soc_prog.sh soc_indep16

soc-indep16: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_indep16.hex +kernel=indep16 +osd=4

soc-prog-satp:
	@SRC_NAME=soc_stream SOC_CFLAGS="-DSET_SATP" ./scripts/build_soc_prog.sh soc_stream_satp

soc-satp: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_stream_satp.hex +kernel=stream +osd=4

# The matrix row the M-mode `soc-satp` image above cannot be (reports/15 section 15.100): supervisor mode,
# Sv39, a page table that maps the text and the flag page and *not* the arrays. One scalar load and one
# scalar store are aimed at an unmapped array page and must fault; the vector loop then uses the same
# unmapped addresses and must still produce C = A + B. The second half is the witness and the first half
# is what stops the witness from also being produced by a machine that cannot translate at all.
soc-prog-smode:
	@SRC_NAME=soc_stream SOC_CFLAGS="-DSMODE" ./scripts/build_soc_prog.sh soc_stream_smode

soc-smode: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_stream_smode.hex +kernel=smode +osd=4

# OS-visible vector state: mstatus.VS/sstatus.VS, VS=Off precise traps, Dirty
# update, user-mode vector CSR access and vector register/CSR save-restore.
soc-prog-vs:
	@./scripts/build_soc_prog.sh soc_vs

soc-vs: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_vs.hex \
	  +data=verif/toolchain/golden/soc_vs_data.hex +kernel=vs

# User-mode vector context switch: two U-mode tasks with different vl and vector
# state yield through ecall; the M-mode trap handler saves/restores scalar and
# vector state and mrets back to the other task.
soc-prog-ctx:
	@./scripts/build_soc_prog.sh soc_ctx

soc-ctx: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_ctx.hex \
	  +data=verif/toolchain/golden/soc_ctx_data.hex +kernel=ctx

# Precise vector access fault, nonzero-vstart re-execution through a trap
# handler, and ordering against older/younger scalar exceptions.
soc-prog-trap:
	@./scripts/build_soc_prog.sh soc_trap

soc-trap: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_trap.hex \
	  +data=verif/toolchain/golden/soc_trap_data.hex +kernel=trap

# Interrupt/fault ordering, speculative VIQ kill on a scalar trap, and older
# vector survival across a mispredicted redirect. Reuses the trap data image
# (OLD at 0x80002000, NEW at 0x80002800).
soc-prog-irq:
	@./scripts/build_soc_prog.sh soc_irq

# +lat=16 makes the older 256-element HBLSU load outlast the younger VFU vadd in
# section 3, so the speculative entry is completed and ready at the trap edge.
soc-irq: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_irq.hex \
	  +data=verif/toolchain/golden/soc_trap_data.hex +kernel=irq +lat=16

# The commit-order reproducer. An older scalar load takes a late Sv39 page fault while
# younger vector instructions wait behind it, and the kernel checks that nothing younger
# retired and that no store beat reached the bus before the trap resolved. Two programs:
# one with a register-writing vector instruction behind the faulting load, one with only a
# vector store, so the register side and the memory side fail separately. +lat=128 makes
# the page walk slow enough that the younger vector work is ready first.
soc-prog-order:
	@./scripts/build_soc_prog.sh soc_order
	@SRC_NAME=soc_order_store ./scripts/build_soc_prog.sh soc_order_store

soc-order: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_order.hex \
	  +data=verif/toolchain/golden/soc_trap_data.hex +kernel=order +lat=128
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_order_store.hex \
	  +data=verif/toolchain/golden/soc_trap_data.hex +kernel=order +lat=128

# The memory latency sweep of reports/15 section 15.104, which is what decides whether a second load context
# pays: the kernel cycles, the load operation's own wait, and the cycles a *ready* load spends behind another
# load (the number a second context converts into overlap) against the cycles it spends behind a store (the
# number Store Park was for). `+lat` is the memory model's read latency, per accepted address.
soc-lat: soc-target soc-stale-check
	@for lat in 0 28 110 250; do for k in stream dual pipe; do \
	  $(SOC_BIN) +prog=verif/toolchain/golden/soc_$$k.hex +kernel=$$k +osd=4 +lat=$$lat \
	    | grep -E "^(kernel=|load: head=|hblsu: ready-load)" | sed "s/^/[lat$$lat $$k] /"; \
	done; done

# The first kernel that uses both memory units (reports/15 section 15.87): C[i] = A[idx[i]] + B[i], with
# the offsets loaded unit-stride and the gather indexed, so the HBLSU and the HOLSU are both asked for
# work in every strip and the mutual exclusion between them is measured rather than argued.
soc-gather: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_gather.hex +kernel=gather

# The same kernel at a vector length Spike can reach, compared instruction by instruction.
soc-diff-gather: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_gather_vl64.hex +kernel=gather +ctrace
	@$(PYTHON) scripts/check_commit_trace.py --src verif/toolchain/soc/soc_gather.S \
	  --cflags "-DVL=64 -DNSTRIP=16" --hex verif/toolchain/golden/soc_gather_vl64.hex \
	  --isa rv64gcv_zvl4096b --dut $(BUILD)/ctrace.log

# The length sweep (reports/15 section 15.76). One source, four images: 1K / 4K / 16K / 64K elements
# of the same loop, so that the kernel's cost can be split into a fixed part and a per-element rate
# instead of being quoted as one number. The 1K image is built from the same source as the other
# three and must be byte-identical to soc_stream.hex, which is what makes the four points comparable.
LEN_CFLAGS_4K  := -DNSTRIP=16 -DA_ADDR=0x80020000 -DB_ADDR=0x80040000 -DC_ADDR=0x80060000
LEN_CFLAGS_16K := -DNSTRIP=64 -DA_ADDR=0x80020000 -DB_ADDR=0x80080000 -DC_ADDR=0x800E0000
LEN_CFLAGS_64K := -DNSTRIP=256 -DA_ADDR=0x80100000 -DB_ADDR=0x80200000 -DC_ADDR=0x80300000

soc-prog-len:
	@SRC_NAME=soc_len ./scripts/build_soc_prog.sh soc_len1k
	@cmp verif/toolchain/golden/soc_len1k.hex verif/toolchain/golden/soc_stream.hex \
	  && echo "PASS the 1K image is byte-identical to soc_stream.hex"
	@SRC_NAME=soc_len SOC_CFLAGS="$(LEN_CFLAGS_4K)" ./scripts/build_soc_prog.sh soc_len4k
	@SRC_NAME=soc_len SOC_CFLAGS="$(LEN_CFLAGS_16K)" ./scripts/build_soc_prog.sh soc_len16k
	@SRC_NAME=soc_len SOC_CFLAGS="$(LEN_CFLAGS_64K)" ./scripts/build_soc_prog.sh soc_len64k
	@SRC_NAME=soc_len SOC_CFLAGS="-DVL=64 -DNSTRIP=16" ./scripts/build_soc_prog.sh soc_len_vl64

# The short-strip point of section 15.78: the same 1024 elements in sixteen strips of 64 instead of
# four of 256, which is the only length at which the element-to-lane mapping matters (2 260 cycles
# against 1 126, three lanes dark).
soc-len-short: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len_vl64.hex +kernel=len +n=1024 +osd=4 \
	  +abase=0x80002000 +bbase=0x80004000 +cbase=0x80006000

# The four points, at the canonical memory model (zero latency, four-deep read path). Each run
# prints `len: n=... cycles=... elements_per_cycle=...`; the fixed cost and the rate come from
# fitting those four numbers, not from any single one of them.
soc-len: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len1k.hex  +kernel=len +n=1024   +osd=4 \
	  +abase=0x80002000 +bbase=0x80004000 +cbase=0x80006000
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len4k.hex  +kernel=len +n=4096   +osd=4 \
	  +abase=0x80020000 +bbase=0x80040000 +cbase=0x80060000
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len16k.hex +kernel=len +n=16384  +osd=4 \
	  +abase=0x80020000 +bbase=0x80080000 +cbase=0x800E0000 +max_cycles=2000000
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len64k.hex +kernel=len +n=65536  +osd=4 \
	  +abase=0x80100000 +bbase=0x80200000 +cbase=0x80300000 +max_cycles=8000000

# Long user-mode stream (P2): the same strip-mined loop as soc_len, built with -DUMODE so
# M-mode sets PMP and mrets to U-mode at the loop entry.  Two lengths: the 1K default and the
# 64K long image.  The bench checks the array, the U-mode privilege transition and no traps.
soc-prog-ulen:
	@SRC_NAME=soc_len SOC_CFLAGS="-DUMODE" ./scripts/build_soc_prog.sh soc_ulen1k
	@SRC_NAME=soc_len SOC_CFLAGS="-DUMODE $(LEN_CFLAGS_64K)" ./scripts/build_soc_prog.sh soc_ulen64k

soc-ulen: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_ulen1k.hex +kernel=ulen +n=1024 +osd=4 \
	  +abase=0x80002000 +bbase=0x80004000 +cbase=0x80006000
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_ulen64k.hex +kernel=ulen +n=65536 +osd=4 \
	  +abase=0x80100000 +bbase=0x80200000 +cbase=0x80300000 +max_cycles=8000000

# Linux-shaped recovery (P2): U-mode scalar load/store page faults are delegated to an
# S-mode handler that writes the leaf PTE, flushes the D$ and issues sfence.vma; a U-mode
# vector load access fault at vstart=128 is recovered by the same handler changing the base.
soc-prog-urecov:
	@./scripts/build_soc_prog.sh soc_urecov

soc-urecov: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_urecov.hex +kernel=urecov +osd=4 +max_cycles=4000000

# Vector-translation integration: same VA/different ASID, U-mode supervisor-page
# faults, cross-page non-contiguous vector load/store, masked-off last page, sfence
# invalidation after a leaf rewrite, and translated non-idempotent device store
# with prestart. See verif/toolchain/soc/soc_xlate.S.
soc-prog-xlate:
	@./scripts/build_soc_prog.sh soc_xlate

soc-xlate: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_xlate.hex +kernel=xlate +osd=4 +max_cycles=4000000

# The per-retired-instruction differential (reports/15 section 15.85). `sim-diff` compares the array
# a kernel leaves in memory; this compares the stream that produced it, every PC in order and every
# integer writeback, against the same source run in Spike. Both targets are outside `check` for the
# same reason `spike-golden` is: they need the RISC-V toolchain and Spike, and skip cleanly without
# them.
#
# Two programs, because Spike's ceiling is a 4096-bit VLEN and Aurora's is 16384: at SEW=64 that is
# 64 elements against 256, so `vsetvli` returns a different vl unless the program asks for a length
# both can honor. `soc_len_vl64` asks for 64 and gets the full comparison; `soc_stream` asks for
# 256, which only Aurora has, so there the PC stream is compared and the values are left to
# `sim-diff`'s goldens.
soc-diff: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_len_vl64.hex +kernel=len +n=1024 +osd=4 \
	  +abase=0x80002000 +bbase=0x80004000 +cbase=0x80006000 +ctrace
	@$(PYTHON) scripts/check_commit_trace.py --src verif/toolchain/soc/soc_len.S \
	  --cflags "-DVL=64 -DNSTRIP=16" --hex verif/toolchain/golden/soc_len_vl64.hex \
	  --isa rv64gcv_zvl4096b --dut $(BUILD)/ctrace.log

soc-diff-stream: soc-target soc-stale-check
	./$(SOC_BIN) +prog=verif/toolchain/golden/soc_stream.hex +kernel=stream +ctrace
	@$(PYTHON) scripts/check_commit_trace.py --src verif/toolchain/soc/soc_stream.S \
	  --hex verif/toolchain/golden/soc_stream.hex --pcs-only --dut $(BUILD)/ctrace.log

# The reference result of verif/toolchain/rvv_triad.S, produced by Spike. Not part of `check`:
# it needs the RISC-V GNU toolchain and a Spike binary, and the upstream build is a fifteen-minute
# `make -j` on two cores. Skips cleanly when either is missing.
spike-golden:
	@./scripts/run_spike_golden.sh
	@./scripts/run_spike_golden32.sh

# Random RVV programs against Spike: scripts/gen_random_diff.py picks an element width and a
# short op sequence from the seed, builds the program with the toolchain, runs it in Spike and
# writes the loop body and Spike's answer; the diff testbench then executes that loop body in
# the RTL and compares every byte of the answer array.  The +rand_only plusarg runs only this
# section, so each seed is one small loop rather than the full directed bench.  Needs the
# RISC-V toolchain, Spike and dtc; not part of `check`.
RAND_SEEDS ?= 0 1 2 3
sim-diff-random: diff-build
	@for s in $(RAND_SEEDS); do \
	  $(PYTHON) scripts/gen_random_diff.py --seed $$s --out-dir $(BUILD)/rand_diff/seed$$s || exit $$?; \
	  ./scripts/run_sim.sh ./$(BUILD)/obj_diff/sim_diff +rand_only $$(cat $(BUILD)/rand_diff/seed$$s/args) || exit $$?; \
	done

clean:
	rm -rf $(BUILD)

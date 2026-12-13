# SX-RV integration checks. Requires verilator >= 5.020 and python3 >= 3.10.
#
#   make lint      strict lint of every SX-RV module
#   make sim       run the two directed testbenches
#   make area      check the CVA6 / SX-RV area budget
#   make anchors   verify the CVA6 integration anchors still exist
#   make check     all of the above

VERILATOR ?= verilator
PYTHON    ?= python3

BUILD := build

PKG  := rtl/sxrv/sxrv_pkg.sv
SEQ  := $(PKG) rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv rtl/sxrv/sxrv_sequencer.sv
PER  := $(PKG) rtl/sxrv/sxrv_l2tlb.sv rtl/sxrv/sxrv_macrofusion.sv \
        rtl/sxrv/sxrv_vtype_cache.sv rtl/sxrv/sxrv_store_gate.sv

LINT_FLAGS := --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
              -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-SYNCASYNCNET
SIM_FLAGS  := --binary --timing --assert -j 0 -Wno-fatal

.PHONY: all lint sim area anchors check clean

all: check

lint:
	@for top in sxrv_rat sxrv_viq sxrv_sequencer; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(SEQ) || exit 1; \
	done
	@for top in sxrv_l2tlb sxrv_macrofusion sxrv_vtype_cache sxrv_store_gate; do \
	  echo "lint $$top"; $(VERILATOR) $(LINT_FLAGS) --top-module $$top $(PER) || exit 1; \
	done

sim:
	@mkdir -p $(BUILD)
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_sequencer --Mdir $(BUILD)/obj_seq \
	  -o sim_seq $(SEQ) verif/sxrv_fu_stub.sv verif/tb_sxrv_sequencer.sv
	./$(BUILD)/obj_seq/sim_seq
	$(VERILATOR) $(SIM_FLAGS) --top-module tb_sxrv_periph --Mdir $(BUILD)/obj_periph \
	  -o sim_periph $(PER) verif/tb_sxrv_periph.sv
	./$(BUILD)/obj_periph/sim_periph

area:
	$(PYTHON) scripts/check_area.py

anchors:
	$(PYTHON) scripts/check_anchors.py

check: lint sim area anchors

clean:
	rm -rf $(BUILD)

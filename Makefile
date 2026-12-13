# SX-RV integration checks. Requires verilator >= 5.020 and python3 >= 3.10.
#
#   make lint      strict lint of every SX-RV module
#   make sim       run the two directed testbenches
#   make area      check the CVA6 / SX-RV area budget
#   make anchors   verify the CVA6 integration anchors still exist
#   make generator regenerate the RTL header and reports/generated/*
#   make gen-check fail if the generated files are stale or an anchor drifts
#   make ppa-*     PPA flows in the IIC-OSIC-TOOLS / OpenXC7 containers (needs docker)
#   make check     all of the above except the ppa-* targets

VERILATOR ?= verilator
PYTHON    ?= python3

BUILD := build

PKG  := rtl/sxrv/sxrv_pkg.sv
SEQ  := $(PKG) rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv rtl/sxrv/sxrv_sequencer.sv
PER  := $(PKG) rtl/sxrv/sxrv_l2tlb.sv rtl/sxrv/sxrv_macrofusion.sv \
        rtl/sxrv/sxrv_vtype_cache.sv rtl/sxrv/sxrv_store_gate.sv

# rtl/sxrv is on the include path for the generated sxrv_config.svh.
INC_DIRS   := +incdir+rtl/sxrv

LINT_FLAGS := --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
              -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-SYNCASYNCNET $(INC_DIRS)
SIM_FLAGS  := --binary --timing --assert -j 0 -Wno-fatal $(INC_DIRS)

.PHONY: all lint sim area anchors generator gen-test gen-check check clean \
        ppa-pdks ppa-inventory ppa-asic ppa-fpga ppa-cores ppa-check \
        regress-cva6 regress-cva6-prepare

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

# CVA6 regression: runs the upstream core itself, not just our anchors inside it.
regress-cva6:
	$(PYTHON) regression/cva6/run.py

regress-cva6-prepare:
	$(PYTHON) regression/cva6/run.py --prepare

check: lint sim area anchors gen-check

clean:
	rm -rf $(BUILD)

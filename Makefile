# SPDX-License-Identifier: GPL-3.0-only
IVERILOG ?= iverilog
VVP      ?= vvp
VERILATOR ?= verilator
YOSYS    ?= yosys
RTL = rtl/alu.sv rtl/regfile.sv rtl/branch_predictor.sv rtl/core.sv \
      rtl/cache.sv rtl/gpu.sv rtl/systolic.sv rtl/soc.sv

.PHONY: all test lint synth clean
all: test

build/core_test.hex: tests/core_test.s tools/asm.py
	mkdir -p build && python3 tools/asm.py $< > $@
build/soc_test.hex: tests/soc_test.s tools/asm.py
	mkdir -p build && python3 tools/asm.py $< > $@

build/tb_soc: tb/tb_soc.sv $(RTL)
	mkdir -p build && $(VERILATOR) --binary --timing -Wno-fatal -O2 \
		--top-module tb_soc --Mdir build/obj_soc -o tb_soc \
		tb/tb_soc.sv $(RTL) >/dev/null && cp build/obj_soc/tb_soc $@
build/tb_units: tb/tb_units.sv rtl/cache.sv rtl/gpu.sv rtl/systolic.sv
	mkdir -p build && $(IVERILOG) -g2012 -o $@ tb/tb_units.sv \
		rtl/cache.sv rtl/gpu.sv rtl/systolic.sv

test: build/tb_soc build/tb_units build/core_test.hex build/soc_test.hex
	$(VVP) build/tb_units | tee build/units.log; grep -q '^PASS' build/units.log
	./build/tb_soc +PROG=build/core_test.hex | tee build/core.log; \
		grep -q '^PASS' build/core.log
	./build/tb_soc +PROG=build/soc_test.hex | tee build/soc.log; \
		grep -q '^PASS' build/soc.log

lint:
	$(VERILATOR) --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
		-Wno-UNUSEDPARAM -Wno-BLKSEQ -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC --top-module soc $(RTL)

synth:
	mkdir -p build
	$(YOSYS) -q -p 'read_verilog -sv $(RTL); hierarchy -top soc; proc; opt; stat' \
		-l build/yosys.log && tail -30 build/yosys.log

clean:
	rm -rf build

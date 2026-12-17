# SPDX-License-Identifier: GPL-3.0-only
IVERILOG ?= iverilog
VVP      ?= vvp
VERILATOR ?= verilator
YOSYS    ?= yosys
LLVM_OBJCOPY ?= $(shell command -v llvm-objcopy || command -v llvm-objcopy-23 || echo llvm-objcopy)
RTL = rtl/alu.sv rtl/regfile.sv rtl/branch_predictor.sv rtl/fpu.sv rtl/mmu.sv \
      rtl/core.sv rtl/cache.sv rtl/gpu.sv rtl/systolic.sv \
      rtl/systolic_fp64.sv rtl/soc.sv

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
build/tb_units: tb/tb_units.sv rtl/cache.sv rtl/gpu.sv rtl/systolic.sv rtl/mmu.sv
	mkdir -p build && $(IVERILOG) -g2012 -o $@ tb/tb_units.sv \
		rtl/cache.sv rtl/gpu.sv rtl/systolic.sv rtl/mmu.sv
build/tb_fpu: tb/tb_fpu.sv rtl/fpu.sv
	mkdir -p build && $(IVERILOG) -g2012 -o $@ tb/tb_fpu.sv rtl/fpu.sv
build/tb_systolic_fp64: tb/tb_systolic_fp64.sv rtl/systolic_fp64.sv
	mkdir -p build && $(IVERILOG) -g2012 -o $@ tb/tb_systolic_fp64.sv rtl/systolic_fp64.sv
build/upgrade_test.hex: tests/upgrade_test.s tests/upgrade_link.ld
	mkdir -p build && clang -target riscv64 -march=rv64imfd -mabi=lp64d \
		-nostdlib -fuse-ld=lld -T tests/upgrade_link.ld $< -o build/upgrade_test.elf && \
		$(LLVM_OBJCOPY) -O binary build/upgrade_test.elf build/upgrade_test.bin && \
		python3 -c "import pathlib; d=pathlib.Path('build/upgrade_test.bin').read_bytes(); d+=b'\x13\x00\x00\x00'*((4-len(d)%4)%4); pathlib.Path('$@').write_text(''.join(f'{int.from_bytes(d[i:i+4],chr(108)+chr(105)+chr(116)+chr(116)+chr(108)+chr(101)):08x}\n' for i in range(0,len(d),4)))" 

test: build/tb_soc build/tb_units build/tb_fpu build/tb_systolic_fp64 build/core_test.hex build/soc_test.hex build/upgrade_test.hex
	$(VVP) build/tb_units | tee build/units.log; grep -q '^PASS' build/units.log
	./build/tb_soc +PROG=build/core_test.hex | tee build/core.log; \
		grep -q '^PASS' build/core.log
	./build/tb_soc +PROG=build/soc_test.hex | tee build/soc.log; \
		grep -q '^PASS' build/soc.log
	$(VVP) build/tb_fpu | tee build/fpu.log; grep -q '^PASS' build/fpu.log
	$(VVP) build/tb_systolic_fp64 | tee build/ai64.log; grep -q '^PASS' build/ai64.log
	./build/tb_soc +PROG=build/upgrade_test.hex +TIMEOUT=2000000 | tee build/upgrade.log; \
		grep -q '^PASS' build/upgrade.log

lint:
	$(VERILATOR) --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
		-Wno-UNUSEDPARAM -Wno-BLKSEQ -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC --top-module soc $(RTL)

# Yosys check with RAM/cache shrunk and the combinational FPU / FP64 array
# replaced by black-box stubs: their exact-arithmetic datapaths make Yosys
# AST processing run for many minutes (verified by lint + simulation
# instead). This checks the rest of the SoC elaborates and synthesises.
synth:
	mkdir -p build
	printf '%s\n' 'module fpu(input logic [4:0] op, input logic [63:0] a, b, c,' \
	  '  input logic is_double, input logic [2:0] rm,' \
	  '  output logic [63:0] result, output logic result_is_int,' \
	  '  output logic [4:0] flags, output logic illegal);' \
	  '  assign result = 0; assign result_is_int = 0;' \
	  '  assign flags = 0; assign illegal = 0; endmodule' \
	  'module systolic_fp64(input logic clk, rst_n, w_load,' \
	  '  input logic [2:0] w_row, w_col, input logic [63:0] w_data,' \
	  '  input logic in_valid, input logic [511:0] a_in,' \
	  '  output logic out_valid, output logic [511:0] y_out,' \
	  '  output logic [63:0] mac_count);' \
	  '  assign out_valid = 0; assign y_out = 0;' \
	  '  assign mac_count = 0; endmodule' > build/synth_stubs.sv
	$(YOSYS) -q -p 'read_verilog -sv rtl/alu.sv rtl/regfile.sv rtl/branch_predictor.sv rtl/mmu.sv rtl/core.sv rtl/cache.sv rtl/gpu.sv rtl/systolic.sv rtl/soc.sv build/synth_stubs.sv; chparam -set RAM_WORDS 1024 -set CACHE_SETS 16 soc; hierarchy -top soc; proc; opt; stat' \
		-l build/yosys.log && tail -30 build/yosys.log

clean:
	rm -rf build

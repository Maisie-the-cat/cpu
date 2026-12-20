# cpu — RISC-V core with GPU and AI accelerators

A high-performance-oriented RISC-V processor design in SystemVerilog, with a
built-in GPU for basic display output and systolic-array accelerators
(INT8 and FP64) for AI workloads. Everything in this repository is verified
in simulation; nothing here has been taped out, run on an FPGA, or
timing-closed for any physical target, and no claim below should be read as
silicon performance.

## What is implemented

### CPU core (`rtl/core.sv`, `rtl/fpu.sv`, `rtl/mmu.sv`)

- **ISA: RV64IMFD + Zicsr, with M/S/U privilege modes and Sv39 virtual
  memory.** This is deliberately not claimed as RV64GC: there is no C
  (compressed) or A (atomics) extension, no PMP, no hypervisor, and no
  vector extension. `misa` reports RV64IMFDSU.
- **Floating point (F + D):** 32×64-bit FP register file with NaN-boxed
  singles, FLW/FLD/FSW/FSD, fused multiply-add (FMADD/FMSUB/FNMSUB/FNMADD),
  add/sub/mul/div/sqrt, sign-inject, min/max, compares, integer↔FP and
  S↔D conversions, FMV/FCLASS, and the `fflags`/`frm`/`fcsr` CSRs with all
  five rounding modes. The FPU (`rtl/fpu.sv`) is combinational integer
  arithmetic, correctly rounded including subnormals and
  tininess-after-rounding underflow. FP instructions trap as illegal when
  `mstatus.FS` is off, and set FS dirty (and SD) when they retire.
- **Privilege:** M, S and U modes; supervisor CSRs (`sstatus` as a masked
  view of `mstatus`, `sie`/`sip` as delegated views, `stvec`, `sscratch`,
  `sepc`, `scause`, `stval`, `satp`); `medeleg`/`mideleg` trap and
  interrupt delegation; `mret` and `sret`; ecall causes per mode.
  Counter/envcfg CSRs (`mcounteren`, `scounteren`, `menvcfg`, `senvcfg`,
  `mcountinhibit`, `mhpmevent*`, `cycle`/`time`/`instret` reads) exist as
  minimal storage/readback, not a full counter implementation.
- **Sv39 MMU (`rtl/mmu.sv`):** three-level page-table walk with 4 KiB,
  2 MiB and 1 GiB leaves, permission/U/S/SUM/MXR checks, and
  instruction/load/store page faults. There is **no TLB**: the walk is
  combinational against the on-chip RAM read ports, which is a simulation
  convenience, not a hardware-realistic PTW. Accessed/dirty bits are
  checked but never set by hardware (Svade-style: clear A/D faults).
  ASID is stored in `satp` but ignored. `sfence.vma` is a NOP, which is
  architecturally fine only because there is no TLB to flush.
- **Interrupts:** machine/supervisor software, timer and external
  interrupts with delegation, driven by a CLINT-style block in the SoC
  (`msip`, `mtime`/`mtimecmp`, plus software-set `meip`/`seip` registers).
  Trap vectors are direct mode only; vectored `mtvec`/`stvec` is not
  implemented (low bits are masked off).
- **5-stage in-order pipeline** (IF/ID/EX/MEM/WB) with EX forwarding from
  MEM and WB, load-use stall, FP RAW stalls (no FP forwarding), and a
  global stall input that freezes the pipeline on cache misses.
- **Branch prediction:** 256-entry 2-bit saturating-counter BHT plus a
  64-entry BTB, resolved in EX with flush on mispredict. Jumps are not
  predicted in this revision.
- **Multiply/divide and the FPU are combinational.** Correct in
  simulation, but pipelining/multi-cycle units are required before any
  clock-frequency claim; the FPU in particular is a correctness-first
  exact-arithmetic design, not an area/timing-feasible one.

Measured in simulation: the self-checking core test retires **393
instructions in 502 cycles (IPC 0.783)** and the SoC test (GPU + INT8 AI
driven from RISC-V code) **15,792 in 21,083 cycles (IPC 0.749)**. These are
small hand-written tests including cache-miss stalls, not benchmarks.

### Caches (`rtl/cache.sv`) — 128 KiB, integrated

Split instruction and data caches, **64 KiB each (128 KiB total)**, each
256 sets × 4 ways × 64-byte lines, round-robin replacement, write-through
with write-allocate. Both are in the running SoC datapath: a miss stalls
the whole pipeline while the line refills from on-chip RAM. Stores
invalidate a matching I-cache line, and `fence.i` flushes the I-cache.
MMIO bypasses the D-cache. There is no coherence protocol (single core),
no prefetcher, and the refill path assumes combinational-read backing RAM.

### GPU (`rtl/gpu.sv`)

Basic display output only: 160×120 RGB565 framebuffer, solid clear, filled
rectangle, filled triangle by edge-function rasterisation at one pixel per
bounding-box cycle, and textured triangle sampling a 16×16 RGB565 texture
with nearest-neighbour barycentric interpolation. Memory-mapped registers,
busy status with last-command cycle count, and pixel readback for testing.
No shaders, no blending, no depth buffer, no display timing generator — a
framebuffer engine a display controller could scan out, not a modern GPU.
A full-screen clear takes 19,200 cycles (one per pixel).

### AI accelerators (`rtl/systolic.sv`, `rtl/systolic_fp64.sv`)

Two 8×8 weight-stationary systolic arrays with the same shape: activations
flow left-to-right, partial sums top-to-bottom, caller skews inputs by row,
outputs are deskewed in hardware. Peak throughput for each is **64
MACs/cycle** (one 8-wide vector accepted per cycle once full).

- **INT8** weights/activations with INT32 accumulation, for quantised
  inference. An 8×8×8 GEMM (512 MACs) verifies against a software
  reference in the unit test.
- **FP64** weights/activations/accumulation (`rtl/systolic_fp64.sv`): each
  PE is a single-cycle combinational FP64 FMA with one round-to-nearest-even
  rounding, subnormal and inf/NaN handling. Latency is 15 cycles from
  `in_valid` to `out_valid` at one vector per cycle sustained. Partial sums
  round to FP64 at every row, so a column result is eight correctly-rounded
  FMAs, not an exactly-rounded dot product. RNE only, no exception flags,
  NaN payloads are canonicalised. 64 combinational FP64 FMAs is very large
  with a long critical path — functional/low-clock unless pipelined.

The MMIO paths process one vector at a time with hardware skew/deskew;
streaming back-to-back vectors through MMIO would need a queued interface.

### SoC (`rtl/soc.sv`)

Core + caches + **8 MiB on-chip RAM** + CLINT + GPU + both AI arrays, all
memory-mapped:

| Address | Device |
|---|---|
| `0x0000_0000` | RAM, 8 MiB (cached) |
| `0x0200_0000` | CLINT: `+0` msip, `+0x4000` mtimecmp, `+0xBFF8` mtime, `+0xC000` meip, `+0xC008` seip |
| `0x4000_0000` | GPU |
| `0x4001_0000` | INT8 AI accelerator |
| `0x4002_0000` | FP64 AI accelerator |
| `0x8000_0000` | Simulation exit port |

The upgrade test (`tests/upgrade_test.s`) exercises FP32/FP64 arithmetic
and `fflags`, the top of the 8 MiB RAM and cache-stride accesses, the FP64
accelerator through MMIO (2·I weights, x = [1..8], y = [2,4,…,16] as
FP64), a machine timer interrupt, and an M→S→U privilege drop with Sv39
identity mapping, delegated ecall and load page fault.

## Building and testing

Requirements: Icarus Verilog, Verilator, Yosys, Clang/LLD (for the upgrade
test program), Python 3.

```sh
make test    # unit tests (Icarus) + core, SoC and upgrade programs (Verilator)
make lint    # Verilator -Wall lint (width/blocking-seq warnings waived)
make synth   # Yosys generic synthesis check, no target technology
             # (RAM/cache shrunk via parameters and the FPU/FP64 array
             #  black-boxed: their exact-arithmetic datapaths make Yosys
             #  run for many minutes; they are lint/simulation-verified)
```

Unit tests cover the INT8 array, cache geometry/eviction, MMU translation
and permission faults, the FPU (1,370 directed/random checks against an
exact-rational reference), and the FP64 array (830 checks including an
exact 8×8×8 GEMM, RNE ties, subnormals, overflow and inf/NaN cases).

The official RISC-V architectural tests
([riscv-arch-test](https://github.com/riscv-non-isa/riscv-arch-test), ACT4
framework, expected results from the Sail reference model) have been run
against the core in Verilator simulation:

- **RV64I 51/51 and RV64M 13/13 passed.**
- **F 84/84 and D 116/116 passed** (200/200).
- **Privileged Sm suite: 15/28 passed.** The failures are in CSR
  walk/access/counter tests, `mstatus` SD behaviour, shadow CSRs,
  `satp` from S-mode, and `xret` details — the privilege implementation is
  functional (delegation, Sv39, interrupts and mode drops are exercised by
  the upgrade test and by the F/D suites running in U-mode under an Sv39
  identity map) but not yet fully conformant. The Sv suite could not be
  generated: Sail signature generation trap-loops on one Sv39 test with
  the current Sail configuration, so Sv results are unverified rather than
  failing.

The DUT configuration (UDB configs, linker script, `rvmodel_macros.h`,
Sail config) is in `tests/arch-test/`, with `run_arch_tests.py` to execute
generated ELFs on the SoC testbench. Passing these suites is evidence of
ISA conformance for the tested coverpoints, not RISC-V certification.

## Honest limits and next steps

- No C/A extensions, PMP, hypervisor, or vector — RV64IMFD + M/S/U + Sv39.
- Privileged conformance is partial (Sm 15/28, Sv unverified); vectored
  trap mode, full counter CSRs and `mstatus` WARL details are incomplete.
- No TLB and a combinational page-table walk; A/D bits are never set by
  hardware; ASID is ignored.
- Combinational multiply/divide/FPU/FP64-PEs; no timing closure for any
  FPGA/ASIC target, and the FPU/FP64 array are not area-reasonable as-is.
- GPU is a framebuffer rasteriser: no shaders, depth, blending, or scanout.
- AI MMIO paths are single-vector; no sparsity, no FP16/BF16.
- Verification is simulation-only (Icarus + Verilator) plus a Yosys generic
  synthesis check. No formal verification, no FPGA run, no silicon.

Natural next steps, in order: finish privileged conformance (CSR walks,
SD/shadow/`xret`, then the Sv suite); add a TLB with a real PTW FSM;
pipeline the multiplier/FPU and make divide iterative; add the C extension;
target a real FPGA board for timing; add display scanout; queue the AI MMIO
paths for streaming GEMM.

## Licence

GPL-3.0-only. See [LICENSE](LICENSE).

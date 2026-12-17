# cpu — RISC-V core with GPU and AI accelerator

A high-performance-oriented RISC-V processor design in SystemVerilog, with a
built-in GPU for basic display output and a systolic-array accelerator for AI
inference workloads. Everything in this repository is verified in simulation;
nothing here has been taped out, run on an FPGA, or timing-closed for any
physical target, and no claim below should be read as silicon performance.

## What is implemented

### CPU core (`rtl/core.sv`)

- **ISA: RV64IM + Zicsr subset.** This is deliberately not claimed as
  RV64GC: there is no C (compressed), F/D (floating point), or A (atomics)
  extension, no supervisor/user privilege modes, no MMU or virtual memory,
  and no interrupts. Machine-mode CSRs implemented: `mstatus`, `misa`
  (reports RV64IM), `mtvec`, `mscratch`, `mepc`, `mcause`, `mhartid`.
  `ecall`/`ebreak`/illegal-instruction/misaligned-access traps and `mret`
  work; `fence` is a NOP.
- **5-stage in-order pipeline** (IF/ID/EX/MEM/WB) with EX forwarding from MEM
  and WB, load-use stall, and write-first register-file bypass.
- **Branch prediction:** 256-entry 2-bit saturating-counter BHT plus a
  64-entry BTB, resolved in EX with flush on mispredict. Jumps are not
  predicted in this revision.
- **Multiply/divide** are combinational in the ALU. Correct in simulation,
  including divide-by-zero and overflow cases, but a pipelined multiplier
  and iterative divider are required before any clock-frequency claim.
- Memory ports are combinational-read (on-chip RAM style); stores commit in
  MEM. Misaligned accesses trap rather than being handled in hardware.

Measured in simulation on the self-checking core test (arithmetic, M
extension, memory, a 100-iteration predicted loop, call/return, CSR and trap
handling): **393 instructions retired in 413 cycles, IPC 0.952**. That is a
small hand-written test, not a benchmark suite; treat it as a pipeline sanity
number, not a performance claim.

### Caches (`rtl/cache.sv`)

Direct-mapped, 32-byte lines, 4 KiB default, write-through with
write-no-allocate, verified standalone for miss/hit/write-through/eviction.
**Integration boundary:** the SoC in this revision runs the core directly
against on-chip RAM and does not yet insert the cache into the pipeline;
doing so needs a stall-capable memory interface on the core. The cache is a
verified unit, not yet part of the running SoC datapath.

### GPU (`rtl/gpu.sv`)

Basic display output only: 160×120 RGB565 framebuffer, solid clear, filled
rectangle, filled triangle by edge-function rasterisation at one pixel per
bounding-box cycle, and textured triangle sampling a 16×16 RGB565 texture
with nearest-neighbour barycentric interpolation. Memory-mapped registers,
busy status with last-command cycle count, and pixel readback for testing.
No shaders, no blending, no depth buffer, no display timing generator — a
framebuffer engine a display controller could scan out, not a modern GPU.
A full-screen clear takes 19,200 cycles (one per pixel).

### AI accelerator (`rtl/systolic.sv`)

8×8 weight-stationary systolic array, INT8 weights and activations, INT32
accumulation — the standard shape for quantised neural-network inference.
Activations flow left-to-right, partial sums top-to-bottom; the caller skews
inputs by row and outputs are deskewed in hardware. Peak throughput is
**64 MACs/cycle** (one 8-wide vector accepted per cycle once full); an 8×8×8
GEMM (512 MACs) verifies against a software reference in the unit test, with
first output 17 cycles after the first skewed input in the testbench timing.
FP16 is not implemented. The MMIO path in the SoC processes one vector at a
time with hardware skew/deskew; streaming back-to-back vectors through MMIO
would need a queued interface.

### SoC (`rtl/soc.sv`)

Core + 256 KiB on-chip RAM + GPU at `0x4000_0000` + AI accelerator at
`0x4001_0000`, all memory-mapped. The SoC test drives the GPU (clear,
triangle, pixel readback) and the accelerator (2·I weights, x = [1..8],
y = [2,4,…,16]) from RISC-V code.

## Building and testing

Requirements: Icarus Verilog, Verilator, Yosys, Python 3.

```sh
make test    # unit tests (Icarus) + core and SoC programs (Verilator)
make lint    # Verilator -Wall lint (width/blocking-seq warnings waived)
make synth   # Yosys generic synthesis check, no target technology
```

Test programs in `tests/` are assembled by `tools/asm.py`, a minimal RV64IM
assembler written for this repo. They are self-checking and report pass/fail
through the SoC exit port. They are compliance-*style* checks, not the
official RISC-V architectural test suite, and passing them does not certify
ISA compliance.

## Honest limits and next steps

- No C/F/D/A extensions, privilege modes, MMU, or interrupts — RV64IM only.
- Combinational multiply/divide; no timing closure for any FPGA/ASIC target.
- Cache verified standalone, not integrated into the pipeline.
- GPU is a framebuffer rasteriser: no shaders, depth, blending, or scanout.
- AI array is INT8 only; no FP16, no sparsity, single-vector MMIO path.
- Verification is simulation-only (Icarus + Verilator) plus a Yosys generic
  synthesis check. No formal verification, no FPGA run, no silicon.

Natural next steps, in order: integrate the cache with a stallable memory
interface; pipeline the multiplier and make divide iterative; add the C
extension; run the official riscv-arch-test suite; target a real FPGA board
for timing; add display scanout; queue the AI MMIO path for streaming GEMM.

## Licence

GPL-3.0-only. See [LICENSE](LICENSE).

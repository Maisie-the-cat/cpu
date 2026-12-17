# riscv-arch-test (ACT4) configuration

DUT configuration for running the official
[riscv-arch-test](https://github.com/riscv-non-isa/riscv-arch-test)
architectural certification tests against this RV64IM core.

- `cpu-rv64im.yaml` — UDB configuration: RV64 I + M + Zicsr + Zmmul,
  machine mode parameters describing the implemented CSR subset,
  no interrupts, no PMP, misaligned load/store traps.
- `link.ld` — tests linked at RAM base `0x0`, 256 KiB on-chip RAM.
- `rvmodel_macros.h` — pass/fail write 1/3 to the SoC exit port
  `0x80000000`; console output is discarded.
- `sail.json` — Sail reference-model configuration matching the above
  (RAM at `0x0`, 256 KiB; M extension enabled).
- `test_config.yaml` — ACT4 framework config. Privileged tests are
  excluded (`include_priv_tests: False`): the core has no privilege
  modes, MMU, or interrupts.
- `run_arch_tests.py` — runs generated self-checking ELFs on the SoC
  testbench and tallies pass/fail per suite.

## Reproducing

Requires: ACT4 framework (Python venv with `framework`, `generators/testgen`,
`generators/coverage` installed), Sail reference model 0.17.1
(`sail_riscv_sim` on PATH), Clang with RISC-V target, and
`riscv64-unknown-elf-objcopy` for the runner.

```sh
git clone https://github.com/riscv-non-isa/riscv-arch-test
cd riscv-arch-test
CONFIG_FILES=<cpu-repo>/tests/arch-test/test_config.yaml \
  EXTENSIONS=I,M make -j4
cd <cpu-repo>
make build/tb_soc
python3 tests/arch-test/run_arch_tests.py \
  <riscv-arch-test>/work/cpu-rv64im/elfs build/tb_soc
```

## Results

2026-12-17, ACT4 at riscv-arch-test commit `5207ef9`, Sail 0.17.1,
Clang 23: **I 51/51 passed, M 13/13 passed** (Verilator simulation).

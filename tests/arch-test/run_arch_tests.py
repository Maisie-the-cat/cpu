#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Run riscv-arch-test (ACT4) self-checking ELFs on the SoC testbench.

Usage: run_arch_tests.py <elf-dir> [tb_soc binary]
Each ELF is converted to a hex image loaded at RAM base 0; the DUT
rvmodel macros write 1 (pass) or 3 (fail) to the exit port 0x80000000.
"""
import subprocess, sys, pathlib, collections
elf_dir = pathlib.Path(sys.argv[1])
tb = sys.argv[2] if len(sys.argv) > 2 else "build/tb_soc"
results = collections.defaultdict(lambda: [0, 0, []])
for elf in sorted(elf_dir.rglob("*.elf")):
    suite = elf.parent.name
    hexf = elf.with_suffix(".hex")
    subprocess.run(["riscv64-unknown-elf-objcopy", "-O", "binary", str(elf), str(elf)+".bin"], check=True)
    data = pathlib.Path(str(elf)+".bin").read_bytes()
    data += b"\x13\x00\x00\x00" * ((4 - len(data) % 4) % 4)
    hexf.write_text("".join(f"{int.from_bytes(data[i:i+4],'little'):08x}\n" for i in range(0, len(data), 4)))
    try:
        out = subprocess.run([tb, f"+PROG={hexf}", "+TIMEOUT=5000000"],
                             capture_output=True, text=True, timeout=120).stdout
    except subprocess.TimeoutExpired:
        out = "FAIL host-timeout"
    ok = "\nPASS" in "\n" + out
    results[suite][0 if ok else 1] += 1
    if not ok:
        results[suite][2].append(elf.name + ": " + out.strip().splitlines()[-1] if out.strip() else elf.name)
    print(("PASS " if ok else "FAIL ") + str(elf.relative_to(elf_dir)))
total_p = total_f = 0
for suite in sorted(results):
    p, f, fails = results[suite]; total_p += p; total_f += f
    print(f"{suite}: {p} passed, {f} failed")
    for x in fails: print("  FAIL", x)
print(f"TOTAL: {total_p} passed, {total_f} failed")
sys.exit(1 if total_f else 0)

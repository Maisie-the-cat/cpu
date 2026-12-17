#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Minimal RV64IM assembler for this repo's test programs.

Supports the instruction subset the core implements, labels, and a few
pseudo-instructions (nop, mv, li, ret, j, beqz, bnez, csrr, csrw).
Output is $readmemh format, one 32-bit word per line.
"""
import re
import sys

REGS = {f"x{i}": i for i in range(32)}
REGS.update({"zero": 0, "ra": 1, "sp": 2, "gp": 3, "tp": 4, "t0": 5,
             "t1": 6, "t2": 7, "s0": 8, "fp": 8, "s1": 9, "a0": 10,
             "a1": 11, "a2": 12, "a3": 13, "a4": 14, "a5": 15, "a6": 16,
             "a7": 17, "s2": 18, "s3": 19, "s4": 20, "s5": 21, "s6": 22,
             "s7": 23, "s8": 24, "s9": 25, "s10": 26, "s11": 27,
             "t3": 28, "t4": 29, "t5": 30, "t6": 31})
CSRS = {"mstatus": 0x300, "misa": 0x301, "mtvec": 0x305, "mscratch": 0x340,
        "mepc": 0x341, "mcause": 0x342, "mhartid": 0xF14}


def reg(s):
    return REGS[s.strip()]


def num(s):
    return int(s.strip(), 0)


def r_type(f7, rs2, rs1, f3, rd, op):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def i_type(imm, rs1, f3, rd, op):
    return ((imm & 0xFFF) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op


def s_type(imm, rs2, rs1, f3):
    return (((imm >> 5) & 0x7F) << 25) | (rs2 << 20) | (rs1 << 15) | \
           (f3 << 12) | ((imm & 0x1F) << 7) | 0x23


def b_type(imm, rs2, rs1, f3):
    return (((imm >> 12) & 1) << 31) | (((imm >> 5) & 0x3F) << 25) | \
           (rs2 << 20) | (rs1 << 15) | (f3 << 12) | \
           (((imm >> 1) & 0xF) << 8) | (((imm >> 11) & 1) << 7) | 0x63


def u_type(imm, rd, op):
    return (imm & 0xFFFFF000) | (rd << 7) | op


def j_type(imm, rd):
    return (((imm >> 20) & 1) << 31) | (((imm >> 1) & 0x3FF) << 21) | \
           (((imm >> 11) & 1) << 20) | (((imm >> 12) & 0xFF) << 12) | \
           (rd << 7) | 0x6F


def li_words(rd, value):
    """Expand li for 32-bit signed values (lui+addiw) and small values."""
    value &= (1 << 64) - 1
    if value >= (1 << 63):
        value -= 1 << 64
    if -2048 <= value <= 2047:
        return [i_type(value, 0, 0, rd, 0x13)]
    hi = (value + 0x800) >> 12
    lo = value - (hi << 12)
    words = [u_type((hi << 12) & 0xFFFFFFFF, rd, 0x37)]
    if lo:
        words.append(i_type(lo, rd, 0, rd, 0x1B))  # addiw
    return words


def assemble(src):
    # Pass 1: expand li (size depends on value), collect labels.
    items = []  # (addr, text)
    labels = {}
    addr = 0
    for raw in src.splitlines():
        line = raw.split("#")[0].strip()
        if not line:
            continue
        while ":" in line and re.match(r"^[A-Za-z_][\w]*:", line):
            name, line = line.split(":", 1)
            labels[name.strip()] = addr
            line = line.strip()
            if not line:
                break
        if not line:
            continue
        if line.startswith(".org"):
            addr = num(line.split()[1])
            continue
        if line.startswith(".word"):
            items.append((addr, line))
            addr += 4
            continue
        parts = line.replace(",", " ").split()
        if parts[0] == "li":
            n = len(li_words(reg(parts[1]), num(parts[2])))
            items.append((addr, line))
            addr += 4 * n
        else:
            items.append((addr, line))
            addr += 4

    def target(s, pc):
        s = s.strip()
        return (labels[s] - pc) if s in labels else num(s)

    words = {}
    for pc, line in items:
        parts = line.replace(",", " ").split()
        op, a = parts[0], parts[1:]
        w = None
        if op == ".word":
            w = [num(a[0]) & 0xFFFFFFFF]
        elif op == "nop":
            w = [i_type(0, 0, 0, 0, 0x13)]
        elif op == "mv":
            w = [i_type(0, reg(a[1]), 0, reg(a[0]), 0x13)]
        elif op == "li":
            w = li_words(reg(a[0]), num(a[1]))
        elif op == "ret":
            w = [i_type(0, 1, 0, 0, 0x67)]
        elif op == "j":
            w = [j_type(target(a[0], pc), 0)]
        elif op == "jal":
            if len(a) == 1:
                w = [j_type(target(a[0], pc), 1)]
            else:
                w = [j_type(target(a[1], pc), reg(a[0]))]
        elif op == "jalr":
            m = re.match(r"(-?\w+)\((\w+)\)", a[1])
            w = [i_type(num(m.group(1)), reg(m.group(2)), 0, reg(a[0]), 0x67)]
        elif op in ("beq", "bne", "blt", "bge", "bltu", "bgeu"):
            f3 = {"beq": 0, "bne": 1, "blt": 4, "bge": 5, "bltu": 6, "bgeu": 7}[op]
            w = [b_type(target(a[2], pc), reg(a[1]), reg(a[0]), f3)]
        elif op in ("beqz", "bnez"):
            w = [b_type(target(a[1], pc), 0, reg(a[0]), 0 if op == "beqz" else 1)]
        elif op in ("lb", "lh", "lw", "ld", "lbu", "lhu", "lwu"):
            f3 = {"lb": 0, "lh": 1, "lw": 2, "ld": 3, "lbu": 4, "lhu": 5, "lwu": 6}[op]
            m = re.match(r"(-?[\w]+)\((\w+)\)", a[1])
            w = [i_type(num(m.group(1)), reg(m.group(2)), f3, reg(a[0]), 0x03)]
        elif op in ("sb", "sh", "sw", "sd"):
            f3 = {"sb": 0, "sh": 1, "sw": 2, "sd": 3}[op]
            m = re.match(r"(-?[\w]+)\((\w+)\)", a[1])
            w = [s_type(num(m.group(1)), reg(a[0]), reg(m.group(2)), f3)]
        elif op in ("addi", "slti", "sltiu", "xori", "ori", "andi", "addiw"):
            f3 = {"addi": 0, "slti": 2, "sltiu": 3, "xori": 4, "ori": 6,
                  "andi": 7, "addiw": 0}[op]
            w = [i_type(num(a[2]), reg(a[1]), f3, reg(a[0]),
                        0x1B if op == "addiw" else 0x13)]
        elif op in ("slli", "srli", "srai", "slliw", "srliw", "sraiw"):
            shamt = num(a[2])
            f3 = 1 if "sll" in op else 5
            imm = shamt | (0x400 if op.startswith("sra") else 0)
            w = [i_type(imm, reg(a[1]), f3, reg(a[0]),
                        0x1B if op.endswith("w") else 0x13)]
        elif op in ("lui", "auipc"):
            w = [u_type(num(a[1]) << 12, reg(a[0]), 0x37 if op == "lui" else 0x17)]
        elif op in ("add", "sub", "sll", "slt", "sltu", "xor", "srl", "sra",
                    "or", "and", "mul", "mulh", "mulhsu", "mulhu", "div",
                    "divu", "rem", "remu", "addw", "subw", "sllw", "srlw",
                    "sraw", "mulw", "divw", "divuw", "remw", "remuw"):
            table = {"add": (0, 0), "sub": (0x20, 0), "sll": (0, 1),
                     "slt": (0, 2), "sltu": (0, 3), "xor": (0, 4),
                     "srl": (0, 5), "sra": (0x20, 5), "or": (0, 6),
                     "and": (0, 7), "mul": (1, 0), "mulh": (1, 1),
                     "mulhsu": (1, 2), "mulhu": (1, 3), "div": (1, 4),
                     "divu": (1, 5), "rem": (1, 6), "remu": (1, 7),
                     "addw": (0, 0), "subw": (0x20, 0), "sllw": (0, 1),
                     "srlw": (0, 5), "sraw": (0x20, 5), "mulw": (1, 0),
                     "divw": (1, 4), "divuw": (1, 5), "remw": (1, 6),
                     "remuw": (1, 7)}
            f7, f3 = table[op]
            w = [r_type(f7, reg(a[2]), reg(a[1]), f3, reg(a[0]),
                        0x3B if op.endswith("w") else 0x33)]
        elif op in ("csrrw", "csrrs", "csrrc", "csrrwi", "csrrsi", "csrrci"):
            f3 = {"csrrw": 1, "csrrs": 2, "csrrc": 3,
                  "csrrwi": 5, "csrrsi": 6, "csrrci": 7}[op]
            csr = CSRS.get(a[1], None)
            if csr is None:
                csr = num(a[1])
            src = num(a[2]) if op.endswith("i") else reg(a[2])
            w = [i_type(csr, src, f3, reg(a[0]), 0x73)]
        elif op == "csrr":
            w = [i_type(CSRS[a[1]], 0, 2, reg(a[0]), 0x73)]
        elif op == "csrw":
            w = [i_type(CSRS[a[0]], reg(a[1]), 1, 0, 0x73)]
        elif op == "ecall":
            w = [0x00000073]
        elif op == "ebreak":
            w = [0x00100073]
        elif op == "mret":
            w = [0x30200073]
        elif op == "fence":
            w = [0x0FF0000F]
        else:
            raise ValueError(f"unknown instruction: {line}")
        for i, word in enumerate(w):
            words[pc + 4 * i] = word & 0xFFFFFFFF
    if not words:
        return []
    out = []
    for a in range(0, max(words) + 4, 4):
        out.append(words.get(a, 0x00000013))
    return out


if __name__ == "__main__":
    src = open(sys.argv[1]).read()
    for word in assemble(src):
        print(f"{word:08x}")

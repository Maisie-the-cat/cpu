# SPDX-License-Identifier: GPL-3.0-only
# Upgrade test: F/D floating point, 128 KiB cache + 8 MiB RAM, FP64 AI
# accelerator, timer interrupt, M->S->U privilege with Sv39 and trap
# delegation. Exit 1 = pass, other codes identify the failing check.
    .text
    .globl _start
_start:
    li      sp, 0x700000
    # ---------- FP64 arithmetic ----------
    la      t0, dvals
    fld     fa0, 0(t0)          # 1.5
    fld     fa1, 8(t0)          # 2.25
    fadd.d  fa2, fa0, fa1       # 3.75
    fld     fa3, 16(t0)
    feq.d   t1, fa2, fa3
    beqz    t1, fail1
    fmul.d  fa2, fa0, fa1       # 3.375
    fld     fa3, 24(t0)
    feq.d   t1, fa2, fa3
    beqz    t1, fail2
    fld     fa4, 32(t0)         # 0.5
    fmadd.d fa2, fa0, fa1, fa4  # 1.5*2.25+0.5 = 3.875
    fld     fa3, 40(t0)
    feq.d   t1, fa2, fa3
    beqz    t1, fail3
    fdiv.d  fa2, fa1, fa0       # 1.5
    feq.d   t1, fa2, fa0
    beqz    t1, fail4
    fsqrt.d fa2, fa1           # 1.5
    feq.d   t1, fa2, fa0
    beqz    t1, fail5
    fcvt.l.d t1, fa2           # 2 (RNE)
    li      t2, 2
    bne     t1, t2, fail6
    li      t1, 7
    fcvt.d.l fa2, t1
    fld     fa3, 48(t0)         # 7.0
    feq.d   t1, fa2, fa3
    beqz    t1, fail7
    # FP32
    flw     fa0, 56(t0)         # 1.5f
    flw     fa1, 60(t0)         # 2.25f
    fadd.s  fa2, fa0, fa1
    flw     fa3, 64(t0)         # 3.75f
    feq.s   t1, fa2, fa3
    beqz    t1, fail8
    fcvt.d.s fa4, fa2
    fld     fa3, 16(t0)         # 3.75
    feq.d   t1, fa4, fa3
    beqz    t1, fail9
    # fflags: 1/0 sets DZ
    csrw    fflags, zero
    fld     fa0, 72(t0)         # 1.0
    fld     fa1, 80(t0)         # 0.0
    fdiv.d  fa2, fa0, fa1
    csrr    t1, fflags
    andi    t1, t1, 8           # DZ bit
    beqz    t1, fail10
    # ---------- 8 MiB RAM + cache exercise ----------
    li      t0, 0x7FF000
    li      t1, 0x1122334455667788
    sd      t1, 0(t0)
    ld      t2, 0(t0)
    bne     t1, t2, fail11
    # Stride through 512 KiB (4x cache) writing then verifying.
    li      t0, 0x200000
    li      t3, 0x280000
    li      t4, 0
1:  sd      t4, 0(t0)
    addi    t4, t4, 1
    addi    t0, t0, 64
    blt     t0, t3, 1b
    li      t0, 0x200000
    li      t4, 0
2:  ld      t2, 0(t0)
    bne     t2, t4, fail12
    addi    t4, t4, 1
    addi    t0, t0, 64
    blt     t0, t3, 2b
    # ---------- FP64 AI accelerator ----------
    li      s0, 0x40020000
    li      t0, 0               # row k
3:  li      t1, 0               # col n
4:  sd      t0, 0(s0)
    sd      t1, 8(s0)
    la      t2, dvals
    fld     fa0, 72(t2)         # 1.0
    fadd.d  fa0, fa0, fa0       # 2.0
    bne     t0, t1, 5f
    fmv.x.d t2, fa0
    j       6f
5:  li      t2, 0
6:  sd      t2, 16(s0)          # w_data, loads W[k][n]
    addi    t1, t1, 1
    li      t3, 8
    blt     t1, t3, 4b
    addi    t0, t0, 1
    li      t3, 8
    blt     t0, t3, 3b
    # x = 1..8 as doubles at +0x18..
    li      t0, 1
    li      t1, 24
7:  fcvt.d.l fa0, t0
    fmv.x.d t2, fa0
    add     t3, s0, t1
    sd      t2, 0(t3)
    addi    t0, t0, 1
    addi    t1, t1, 8
    li      t3, 9
    blt     t0, t3, 7b
    li      t0, 1
    sd      t0, 88(s0)          # start (+0x58)
8:  ld      t0, 96(s0)          # status (+0x60)
    andi    t0, t0, 2
    beqz    t0, 8b
    li      t0, 1
    li      t1, 104             # results +0x68
9:  add     t3, s0, t1
    ld      t2, 0(t3)
    slli    t4, t0, 1           # expected 2,4,6,... as integer value
    fcvt.d.l fa0, t4
    fmv.x.d t5, fa0
    bne     t2, t5, fail13
    addi    t0, t0, 1
    addi    t1, t1, 8
    li      t3, 9
    blt     t0, t3, 9b
    # ---------- Timer interrupt in M ----------
    la      t0, m_handler
    csrw    mtvec, t0
    li      t0, 0x200BFF8
    ld      t1, 0(t0)           # mtime
    addi    t1, t1, 50
    li      t0, 0x2004000
    sd      t1, 0(t0)           # mtimecmp
    li      t0, 0x80
    csrw    mie, t0             # MTIE
    csrsi   mstatus, 8          # MIE
    la      t0, timer_flag
    li      t3, 100000
10: ld      t1, 0(t0)
    bnez    t1, 11f
    addi    t3, t3, -1
    bnez    t3, 10b
    j       fail14
11: csrci   mstatus, 8
    csrw    mie, zero
    # ---------- Privilege: M -> S -> U with Sv39 ----------
    # Root page table at 0x100000: [0]=1GiB leaf PA0 S RWXAD (S code),
    # [1]=1GiB leaf PA0 U RWXAD (U code at VA 0x40000000),
    # [2]=1GiB leaf PA 0x80000000 U RWXAD (exit port), rest invalid.
    li      t0, 0x100000
    li      t1, 0xCF            # V R W X A D (S page)
    sd      t1, 0(t0)
    li      t1, 0xDF            # V R W X U A D
    sd      t1, 8(t0)
    li      t1, 0x200000DF      # PPN 0x80000 (=0x80000000>>12) <<10 | flags
    sd      t1, 16(t0)
    sfence.vma
    li      t0, (1 << 8) | (1 << 13)   # medeleg: ecall-U, load page fault
    csrw    medeleg, t0
    la      t0, s_handler
    csrw    stvec, t0
    li      t0, 0x8000000000000100 # satp: Sv39, root PPN 0x100
    csrw    satp, t0
    la      t0, s_entry
    csrw    mepc, t0
    li      t0, 0x800           # MPP = S (01 << 11)
    csrw    mstatus, t0
    mret
s_entry:
    ecall                       # S ecall -> M handler (not delegated)
    la      t0, u_entry
    li      t1, 0x40000000
    add     t0, t0, t1          # U VA = PA + 1 GiB
    csrw    sepc, t0
    csrr    t0, sstatus
    li      t1, ~0x100
    and     t0, t0, t1
    csrw    sstatus, t0
    sret
u_entry:
    ecall                       # U ecall -> delegated to S handler
    li      t0, 0xC0000000
    ld      t1, 0(t0)           # load page fault -> S handler skips
    # Verify counters: s_ecall=1, s_fault=1, m_ecall=1
    la      t0, counters        # auipc is already U VA here
    ld      t1, 0(t0)
    li      t2, 1
    bne     t1, t2, fail15
    ld      t1, 8(t0)
    bne     t1, t2, fail16
    ld      t1, 16(t0)
    bne     t1, t2, fail17
    li      t0, 0x80000000
    li      t1, 1
    sd      t1, 0(t0)
1:  j       1b

    .align 2
m_handler:
    csrr    t6, mcause
    li      t5, 9               # ecall from S
    beq     t6, t5, m_ecall
    # timer interrupt (cause 0x8000...7): clear by pushing mtimecmp out
    li      t5, 0x2004000
    li      t6, -1
    sd      t6, 0(t5)
    la      t5, timer_flag
    li      t6, 1
    sd      t6, 0(t5)
    mret
m_ecall:
    la      t5, counters
    ld      t6, 16(t5)
    addi    t6, t6, 1
    sd      t6, 16(t5)
    csrr    t5, mepc
    addi    t5, t5, 4
    csrw    mepc, t5
    mret

    .align 2
s_handler:
    csrr    t6, scause
    li      t5, 8               # ecall from U
    beq     t6, t5, s_ecall
    li      t5, 13              # load page fault
    beq     t6, t5, s_fault
    li      t5, 0x80000000
    li      t6, 90
    sd      t6, 0(t5)
1:  j       1b
s_ecall:
    la      t5, counters
    ld      t6, 0(t5)
    addi    t6, t6, 1
    sd      t6, 0(t5)
    j       s_skip
s_fault:
    la      t5, counters
    ld      t6, 8(t5)
    addi    t6, t6, 1
    sd      t6, 8(t5)
s_skip:
    csrr    t5, sepc
    addi    t5, t5, 4
    csrw    sepc, t5
    sret

fail1:  li a0, 101; j fail
fail2:  li a0, 102; j fail
fail3:  li a0, 103; j fail
fail4:  li a0, 104; j fail
fail5:  li a0, 105; j fail
fail6:  li a0, 106; j fail
fail7:  li a0, 107; j fail
fail8:  li a0, 108; j fail
fail9:  li a0, 109; j fail
fail10: li a0, 110; j fail
fail11: li a0, 111; j fail
fail12: li a0, 112; j fail
fail13: li a0, 113; j fail
fail14: li a0, 114; j fail
fail15: li a0, 115; j fail
fail16: li a0, 116; j fail
fail17: li a0, 117; j fail
fail:
    li      t0, 0x80000000
    sd      a0, 0(t0)
1:  j       1b

    .section .rodata
    .align 3
dvals:
    .double 1.5, 2.25, 3.75, 3.375, 0.5, 3.875, 7.0
    .float 1.5, 2.25, 3.75
    .word 0
    .double 1.0, 0.0
    .section .data
    .align 3
timer_flag: .dword 0
counters:   .dword 0, 0, 0

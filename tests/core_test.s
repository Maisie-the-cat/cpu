# Self-checking RV64IM core test. Exit port 0x80000000: 1 = pass, else
# the failing check number. Data scratch at 0x10000.
start:
    li   sp, 0x20000
    # --- arithmetic + forwarding ---
    li   t0, 100
    li   t1, 23
    add  t2, t0, t1          # 123, forwarded operands
    li   t3, 123
    bne  t2, t3, fail1
    sub  t2, t0, t1          # 77
    li   t3, 77
    bne  t2, t3, fail2
    slli t2, t1, 3           # 184
    li   t3, 184
    bne  t2, t3, fail3
    srai t2, t0, 2           # 25
    li   t3, 25
    bne  t2, t3, fail4
    # --- M extension ---
    li   t0, -7
    li   t1, 6
    mul  t2, t0, t1          # -42
    li   t3, -42
    bne  t2, t3, fail5
    li   t0, 100
    li   t1, 7
    div  t2, t0, t1          # 14
    li   t3, 14
    bne  t2, t3, fail6
    rem  t2, t0, t1          # 2
    li   t3, 2
    bne  t2, t3, fail7
    div  t2, t0, zero        # div by zero = -1
    li   t3, -1
    bne  t2, t3, fail8
    # --- memory + load-use stall ---
    li   s0, 0x10000
    li   t0, 0x12345678
    sd   t0, 0(s0)
    ld   t1, 0(s0)
    addi t1, t1, 1           # load-use
    li   t3, 0x12345679
    bne  t1, t3, fail9
    lb   t1, 1(s0)           # 0x56
    li   t3, 0x56
    bne  t1, t3, fail10
    li   t0, -1
    sb   t0, 8(s0)
    lbu  t1, 8(s0)           # 255
    li   t3, 255
    bne  t1, t3, fail11
    lb   t1, 8(s0)           # -1 sign extended
    li   t3, -1
    bne  t1, t3, fail12
    # --- loop: sum 1..100 = 5050 (branch prediction) ---
    li   t0, 0
    li   t1, 1
    li   t2, 101
loop:
    add  t0, t0, t1
    addi t1, t1, 1
    blt  t1, t2, loop
    li   t3, 5050
    bne  t0, t3, fail13
    # --- jal / jalr call-return ---
    li   a0, 21
    jal  ra, double_it
    li   t3, 42
    bne  a0, t3, fail14
    # --- CSR + trap: ecall handled, counter incremented ---
    j    set_mtvec
handler:
    csrr t5, mepc
    addi t5, t5, 4
    csrw mepc, t5
    li   t6, 0x10040
    ld   t5, 0(t6)
    addi t5, t5, 1
    sd   t5, 0(t6)
    mret
set_mtvec:
    auipc t0, 0              # pc of this instruction
    # handler is 36 bytes before set_mtvec (8 handler instructions + jump)
    addi t0, t0, -36
    csrw mtvec, t0
    li   t6, 0x10040
    sd   zero, 0(t6)
    ecall
    ld   t1, 0(t6)
    li   t3, 1
    bne  t1, t3, fail15
    csrr t1, mcause
    li   t3, 11
    bne  t1, t3, fail16
    # --- W instructions ---
    li   t0, 0x7fffffff
    addiw t1, t0, 1          # wraps to -2^31 sign extended
    li   t3, -2147483648
    bne  t1, t3, fail17
    # --- pass ---
    li   t0, 0x80000000
    li   t1, 1
    sd   t1, 0(t0)
hang:
    j    hang
double_it:
    add  a0, a0, a0
    ret
fail1:  li t1, 101
    j do_fail
fail2:  li t1, 102
    j do_fail
fail3:  li t1, 103
    j do_fail
fail4:  li t1, 104
    j do_fail
fail5:  li t1, 105
    j do_fail
fail6:  li t1, 106
    j do_fail
fail7:  li t1, 107
    j do_fail
fail8:  li t1, 108
    j do_fail
fail9:  li t1, 109
    j do_fail
fail10: li t1, 110
    j do_fail
fail11: li t1, 111
    j do_fail
fail12: li t1, 112
    j do_fail
fail13: li t1, 113
    j do_fail
fail14: li t1, 114
    j do_fail
fail15: li t1, 115
    j do_fail
fail16: li t1, 116
    j do_fail
fail17: li t1, 117
    j do_fail
do_fail:
    li   t0, 0x80000000
    sd   t1, 0(t0)
fail_hang:
    j    fail_hang

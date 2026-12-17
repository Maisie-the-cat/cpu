# SoC test: GPU clear + triangle + pixel readback, AI identity GEMV.
# Exit port: 1 = pass, else failing check.
start:
    li   sp, 0x20000
    li   s0, 0x40000000      # GPU base
    # clear to blue (RGB565 0x001F)
    li   t0, 0x001F
    sd   t0, 8(s0)           # COLOUR
    li   t0, 1
    sd   t0, 0(s0)           # CMD clear
gpu_wait1:
    ld   t1, 64(s0)          # STATUS
    andi t1, t1, 1
    bnez t1, gpu_wait1
    # triangle (10,10) (50,10) (10,50), colour green 0x07E0
    li   t0, 0x07E0
    sd   t0, 8(s0)
    li   t0, 10
    sd   t0, 16(s0)          # X0
    sd   t0, 24(s0)          # Y0
    li   t0, 50
    sd   t0, 32(s0)          # X1
    li   t0, 10
    sd   t0, 40(s0)          # Y1
    li   t0, 10
    sd   t0, 48(s0)          # X2
    li   t0, 50
    sd   t0, 56(s0)          # Y2
    li   t0, 3
    sd   t0, 0(s0)           # CMD triangle
gpu_wait2:
    ld   t1, 64(s0)
    andi t1, t1, 1
    bnez t1, gpu_wait2
    # read pixel (15,15): inside triangle, expect green
    li   t0, 15
    sd   t0, 16(s0)
    sd   t0, 24(s0)
    ld   t1, 72(s0)          # PIXEL
    li   t3, 0x07E0
    bne  t1, t3, fail1
    # read pixel (100,100): outside, expect blue
    li   t0, 100
    sd   t0, 16(s0)
    sd   t0, 24(s0)
    ld   t1, 72(s0)
    li   t3, 0x001F
    bne  t1, t3, fail2
    # --- AI: weights = 2*I, x = [1..8], expect y = [2,4,6,8,10,12,14,16] ---
    li   s1, 0x40010000      # AI base
    li   t2, 0               # k
    li   t4, 8
wloop:
    sd   t2, 0(s1)           # row select
    li   t0, 2
    slli t1, t2, 3           # 8k
    sll  t0, t0, t1          # 2 << 8k
    sd   t0, 8(s1)           # weight row
    addi t2, t2, 1
    blt  t2, t4, wloop
    # x packed little-endian bytes 1..8
    li   t0, 0x08070605
    slli t0, t0, 32
    li   t1, 0x04030201
    or   t0, t0, t1
    sd   t0, 16(s1)          # start
ai_wait:
    ld   t1, 24(s1)          # status
    andi t1, t1, 2           # done bit
    beqz t1, ai_wait
    ld   t1, 32(s1)          # y0
    li   t3, 2
    bne  t1, t3, fail3
    ld   t1, 64(s1)          # y4
    li   t3, 10
    bne  t1, t3, fail4
    ld   t1, 88(s1)          # y7
    li   t3, 16
    bne  t1, t3, fail5
    li   t0, 0x80000000
    li   t1, 1
    sd   t1, 0(t0)
hang:
    j    hang
fail1: li t1, 201
    j do_fail
fail2: li t1, 202
    j do_fail
fail3: li t1, 203
    j do_fail
fail4: li t1, 204
    j do_fail
fail5: li t1, 205
    j do_fail
do_fail:
    li   t0, 0x80000000
    sd   t1, 0(t0)
fail_hang:
    j    fail_hang

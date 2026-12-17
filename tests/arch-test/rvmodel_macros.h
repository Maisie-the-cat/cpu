#ifndef _RVMODEL_MACROS_H
#define _RVMODEL_MACROS_H
// SoC test exit port at 0x80000000: write 1 = pass, 3 = fail (tb_soc observes).
#define RVMODEL_DATA_SECTION .pushsection .tohost,"aw",@progbits; .balign 8; .global tohost; tohost: .dword 0; .balign 8; .global fromhost; fromhost: .dword 0; .popsection;
#define RVMODEL_HALT_PASS \
  li x1, 1; li t0, 0x80000000; sd x1, 0(t0); 1: j 1b
#define RVMODEL_HALT_FAIL \
  li x1, 3; li t0, 0x80000000; sd x1, 0(t0); 1: j 1b
#define RVMODEL_IO_WRITE_STR(_R1, _R2, _R3, _STR_PTR)
#define RVMODEL_ACCESS_FAULT_ADDRESS 0x00000000
#endif

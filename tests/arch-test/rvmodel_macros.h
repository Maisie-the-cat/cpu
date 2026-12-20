#ifndef _RVMODEL_MACROS_H
#define _RVMODEL_MACROS_H
#define STANDARD_SM_SUPPORTED
// SoC test exit port at 0x80000000: write 1 = pass, 3 = fail (tb_soc observes).
#define RVMODEL_DATA_SECTION .pushsection .tohost,"aw",@progbits; .balign 8; .global tohost; tohost: .dword 0; .balign 8; .global fromhost; fromhost: .dword 0; .popsection;
#define RVMODEL_HALT_PASS \
  li x1, 1; li t0, 0x80000000; sd x1, 0(t0); 1: j 1b
#define RVMODEL_HALT_FAIL \
  li x1, 3; li t0, 0x80000000; sd x1, 0(t0); 1: j 1b
#define RVMODEL_IO_WRITE_STR(_R1, _R2, _R3, _STR_PTR)
#define RVMODEL_ACCESS_FAULT_ADDRESS 0x00000000
#define RVMODEL_INTERRUPT_LATENCY 10
#define RVMODEL_TIMER_INT_SOON_DELAY 200
#define CLINT_BASE_ADDRESS 0x02000000
#define RVMODEL_MTIME_ADDRESS    (CLINT_BASE_ADDRESS + 0xBFF8)
#define RVMODEL_MTIMECMP_ADDRESS (CLINT_BASE_ADDRESS + 0x4000)
#define RVMODEL_MSIP_ADDRESS (CLINT_BASE_ADDRESS + 0x0)
#define RVMODEL_MEIP_ADDRESS (CLINT_BASE_ADDRESS + 0xC000)
#define RVMODEL_SEIP_ADDRESS (CLINT_BASE_ADDRESS + 0xC008)
#define RVMODEL_SET_MEXT_INT(_R1, _R2) \
  li _R1, 1                   ;\
  li _R2, RVMODEL_MEIP_ADDRESS ;\
  sd _R1, 0(_R2)              ;
#define RVMODEL_CLR_MEXT_INT(_R1, _R2) \
  li _R2, RVMODEL_MEIP_ADDRESS ;\
  sd x0, 0(_R2)               ;
#define RVMODEL_SET_SEXT_INT(_R1, _R2) \
  li _R1, 1                   ;\
  li _R2, RVMODEL_SEIP_ADDRESS ;\
  sd _R1, 0(_R2)              ;
#define RVMODEL_CLR_SEXT_INT(_R1, _R2) \
  li _R2, RVMODEL_SEIP_ADDRESS ;\
  sd x0, 0(_R2)               ;
#define RVMODEL_SET_MSW_INT(_R1, _R2) \
  li _R1, 1                   ;\
  li _R2, RVMODEL_MSIP_ADDRESS ;\
  sd _R1, 0(_R2)              ;
#define RVMODEL_CLR_MSW_INT(_R1, _R2) \
  li _R2, RVMODEL_MSIP_ADDRESS ;\
  sd x0, 0(_R2)               ;
#endif

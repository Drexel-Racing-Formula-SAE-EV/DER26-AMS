/* cmb_cfg.h - settings of CmBacktrace for this board. The other files of the library
 * are unchanged: https://github.com/armink/CmBacktrace, commit 3be35d99673805f2, MIT.
 * Only its search for return addresses is used, by shared/diag/call_stack.c: nothing is
 * printed, and it does not handle the faults. */
#ifndef _CMB_CFG_H_
#define _CMB_CFG_H_
#define cmb_println(...)
#define CMB_USING_BARE_METAL_PLATFORM
#define CMB_CPU_PLATFORM_TYPE CMB_CPU_ARM_CORTEX_M7
#define CMB_CSTACK_BLOCK_START _end     /* the main stack ends at _estack */
#endif

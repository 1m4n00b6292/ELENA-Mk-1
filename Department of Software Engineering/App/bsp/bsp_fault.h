/**
 * @file    bsp_fault.h
 * @brief   L1 BSP: CPU fault capture. HardFault, MemManage, BusFault and UsageFault are
 *          handled here (CubeMX no longer generates them). On a fault the stacked registers
 *          and fault status registers are printed on USART1 and saved in backup SRAM, so the
 *          next boot can report them even after a reset.
 */
#ifndef ELENA_BSP_FAULT_H
#define ELENA_BSP_FAULT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FAULT_HARD = 0,
    FAULT_MEMMANAGE,
    FAULT_BUS,
    FAULT_USAGE,
} fault_type_t;

typedef struct {
    uint32_t magic;
    uint32_t type;           /**< fault_type_t */
    uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr;   /**< Stacked by the CPU */
    uint32_t cfsr, hfsr, mmfar, bfar;             /**< SCB fault status */
    uint32_t exc_return;     /**< LR on entry: which stack, FPU frame or not */
    uint32_t uptime_ms;
    uint32_t check;          /**< ~magic, guards against random backup-SRAM content */
} fault_record_t;

/** Enable backup SRAM, the separate fault handlers and (optionally) divide-by-zero trap. */
void fault_init(void);
/** True if a fault record from an earlier run is in backup SRAM; copies it to *out. */
bool fault_last(fault_record_t *out);
/** Print the earlier record (if any) on USART1 and clear it. */
void fault_print_last(void);
void fault_clear_last(void);
const char *fault_type_str(uint32_t type);

#endif /* ELENA_BSP_FAULT_H */

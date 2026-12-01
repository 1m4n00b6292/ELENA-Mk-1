/**
 * @file    bsp_fault.c
 * @brief   Fault handlers. The naked entry stubs pick MSP or PSP from EXC_RETURN bit 2
 *          (thread code under FreeRTOS runs on PSP) and pass the stacked frame to C.
 */
#include "bsp_fault.h"
#include "bsp_dbg.h"
#include "bsp_leds.h"
#include "config.h"
#include "main.h"

#define FAULT_MAGIC        0xFA017EC0u
#define RAM_START          0x20000000u
#define RAM_END            (0x20000000u + 640u * 1024u)

/* 4 KB backup SRAM survives a system reset (not a power cycle). The record sits at its start. */
#define FAULT_RECORD       ((volatile fault_record_t *)BKPSRAM_BASE)

void bsp_fault_report(const uint32_t *frame, uint32_t exc_return, uint32_t type);

/* ------------------------------------------------------------------ entry stubs */

#define FAULT_STUB(name, type_no)                         \
    __attribute__((naked)) void name(void)                \
    {                                                     \
        __asm volatile(                                   \
            "tst   lr, #4            \n"                  \
            "ite   eq                \n"                  \
            "mrseq r0, msp           \n"                  \
            "mrsne r0, psp           \n"                  \
            "mov   r1, lr            \n"                  \
            "movs  r2, #" #type_no " \n"                  \
            "b     bsp_fault_report  \n");                \
    }

FAULT_STUB(HardFault_Handler,  0)
FAULT_STUB(MemManage_Handler,  1)
FAULT_STUB(BusFault_Handler,   2)
FAULT_STUB(UsageFault_Handler, 3)

/* ------------------------------------------------------------------ report */

static void print_reg(const char *name, uint32_t v)
{
    dbg_puts(name);
    dbg_hex32(v);
    dbg_puts("\n");
}

static void print_record(const volatile fault_record_t *r)
{
    dbg_puts("\n*** ");
    dbg_puts(fault_type_str(r->type));
    dbg_puts(" ***\n");
    print_reg("  PC    ", r->pc);
    print_reg("  LR    ", r->lr);
    print_reg("  xPSR  ", r->xpsr);
    print_reg("  R0    ", r->r0);
    print_reg("  R1    ", r->r1);
    print_reg("  R2    ", r->r2);
    print_reg("  R3    ", r->r3);
    print_reg("  R12   ", r->r12);
    print_reg("  CFSR  ", r->cfsr);
    print_reg("  HFSR  ", r->hfsr);
    if (r->cfsr & SCB_CFSR_MMARVALID_Msk) { print_reg("  MMFAR ", r->mmfar); }
    if (r->cfsr & SCB_CFSR_BFARVALID_Msk) { print_reg("  BFAR  ", r->bfar); }
    print_reg("  EXC_RETURN ", r->exc_return);
    print_reg("  uptime ms  ", r->uptime_ms);
    dbg_puts("  Find the line: arm-none-eabi-addr2line -e ELENA_Mk1_FW_V1.elf <PC>\n");
}

void bsp_fault_report(const uint32_t *frame, uint32_t exc_return, uint32_t type)
{
    volatile fault_record_t *r = FAULT_RECORD;
    const uint32_t f = (uint32_t)frame;
    const bool frame_ok = (f >= RAM_START) && (f + 32u <= RAM_END) && ((f & 3u) == 0u);

    r->magic      = FAULT_MAGIC;
    r->type       = type;
    r->r0         = frame_ok ? frame[0] : 0u;
    r->r1         = frame_ok ? frame[1] : 0u;
    r->r2         = frame_ok ? frame[2] : 0u;
    r->r3         = frame_ok ? frame[3] : 0u;
    r->r12        = frame_ok ? frame[4] : 0u;
    r->lr         = frame_ok ? frame[5] : 0u;
    r->pc         = frame_ok ? frame[6] : 0u;
    r->xpsr       = frame_ok ? frame[7] : 0u;
    r->cfsr       = SCB->CFSR;
    r->hfsr       = SCB->HFSR;
    r->mmfar      = SCB->MMFAR;
    r->bfar       = SCB->BFAR;
    r->exc_return = exc_return;
    r->uptime_ms  = HAL_GetTick();
    r->check      = ~FAULT_MAGIC;

    print_record(r);
    dbg_flush();
    led_set(LED_FAULT, true);

#if CFG_FAULT_RESET
    NVIC_SystemReset();
#else
    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0u) {
        __BKPT(0);                       /* debugger attached: stop here */
    }
    for (;;) {                           /* bench: blink LED_3, wait for the debugger or IWDG */
        led_toggle(LED_FAULT);
        for (volatile uint32_t i = 0; i < 4000000u; i++) { }
    }
#endif
}

/* ------------------------------------------------------------------ boot side */

void fault_init(void)
{
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_BKPRAM_CLK_ENABLE();

    /* Route MemManage, BusFault and UsageFault to their own handlers instead of HardFault. */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
#if CFG_TRAP_DIV_BY_ZERO
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;
#endif
}

bool fault_last(fault_record_t *out)
{
    const volatile fault_record_t *r = FAULT_RECORD;
    if ((r->magic != FAULT_MAGIC) || (r->check != ~FAULT_MAGIC)) {
        return false;
    }
    if (out != NULL) {
        const volatile uint32_t *src = (const volatile uint32_t *)r;
        uint32_t *dst = (uint32_t *)out;
        for (unsigned i = 0; i < sizeof(fault_record_t) / 4u; i++) { dst[i] = src[i]; }
    }
    return true;
}

void fault_clear_last(void)
{
    FAULT_RECORD->magic = 0u;
    FAULT_RECORD->check = 0u;
}

void fault_print_last(void)
{
    if (!fault_last(NULL)) {
        return;
    }
    dbg_puts("Previous run ended in a fault:");
    print_record(FAULT_RECORD);
    fault_clear_last();
}

const char *fault_type_str(uint32_t type)
{
    switch (type) {
    case FAULT_HARD:      return "HardFault";
    case FAULT_MEMMANAGE: return "MemManage fault";
    case FAULT_BUS:       return "BusFault";
    case FAULT_USAGE:     return "UsageFault";
    default:              return "Fault";
    }
}

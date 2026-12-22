/**
 * @file    params_flash.c
 * @brief   Parameter storage in the last 8 KB sector of flash (bank 2). Bank 1 holds the code, so
 *          erasing and programming bank 2 does not stall the CPU (read-while-write across banks).
 *          Every save erases the sector and writes one block (about 100 bytes, quad-word aligned).
 *          Flash endurance is 10k cycles per sector: fine for occasional tuning, not for every frame.
 */
#include "params.h"
#include <string.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

float *params_values_rw(void);
const param_info_t *params_table(void);

#define PARAMS_ADDR   (FLASH_BASE + FLASH_SIZE - FLASH_SECTOR_SIZE)

static bool     invalid;
static uint32_t stored_count;

extern uint32_t _sidata, _sdata, _edata;   /* linker script: .data initialisers are the last thing in flash */

void params_init(void)
{
    float *v = params_values_rw();
    uint8_t blob[PARAMS_BLOB_LEN];
    params_defaults();
    const uint32_t image_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
    configASSERT(image_end <= PARAMS_ADDR);              /* the image must never grow into the param sector */
    memcpy(blob, (const void *)PARAMS_ADDR, sizeof(blob));
    float tmp[P_COUNT];
    if (params_blob_parse(blob, tmp, &stored_count)) {
        for (unsigned i = 0; i < P_COUNT; i++) {
            /* re-check ranges: a value saved by an older table may be out of today's range */
            if (param_set((uint16_t)i, tmp[i]) != PRM_OK) { v[i] = params_table()[i].def; }
        }
        v[P_TABLE_VERSION] = params_table()[P_TABLE_VERSION].def;
        invalid = false;
    } else {
        stored_count = 0;
        invalid = true;
    }
}

bool params_invalid(void) { return invalid; }
uint32_t params_save_count(void) { return stored_count; }

static bool write_block(const float *v)
{
    static uint8_t blob[PARAMS_BLOB_LEN] __attribute__((aligned(16)));
    params_blob_build(blob, v, stored_count + 1u);

    const uint32_t sectors_per_bank = FLASH_BANK_SIZE / FLASH_SECTOR_SIZE;
    FLASH_EraseInitTypeDef er = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Banks     = FLASH_BANK_2,
        .Sector    = sectors_per_bank - 1u,
        .NbSectors = 1,
    };
    uint32_t bad_sector = 0;
    bool ok = HAL_FLASH_Unlock() == HAL_OK;
    if (ok) { ok = HAL_FLASHEx_Erase(&er, &bad_sector) == HAL_OK; }
    for (uint32_t off = 0; ok && off < PARAMS_BLOB_LEN; off += 16u) {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, PARAMS_ADDR + off, (uint32_t)&blob[off]) == HAL_OK;
    }
    (void)HAL_FLASH_Lock();
    (void)HAL_ICACHE_Invalidate();                       /* the next read must see the new data */

    if (ok) {
        uint32_t cnt;
        float check[P_COUNT];
        ok = params_blob_parse((const uint8_t *)PARAMS_ADDR, check, &cnt) && cnt == stored_count + 1u;
    }
    if (ok) {
        stored_count++;
        invalid = false;
    }
    return ok;
}

bool params_save(void) { return write_block(params_values_rw()); }

bool params_save_one(param_id_t id, float value)
{
    if (param_set((uint16_t)id, value) != PRM_OK) { return false; }
    float v[P_COUNT];
    uint32_t cnt;
    if (invalid || !params_blob_parse((const uint8_t *)PARAMS_ADDR, v, &cnt)) { return false; }
    v[id] = value;
    return write_block(v);
}

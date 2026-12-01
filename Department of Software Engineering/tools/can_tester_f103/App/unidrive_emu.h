/**
 * @file    unidrive_emu.h
 * @brief   UNIDRIVE V1 emulator for the F103 CAN tester (L3 bench tests).
 *
 * Behaves like up to four wheel drivers on the bus, per the ELENA frame spec:
 *   - BOOT (0x700+n, DLC 4) when a node is switched on
 *   - FEEDBACK (0x280+n) right after every valid SPEED_CMD (0x200+n), echoing its COUNTER
 *   - STATUS (0x300+n) at 10 Hz, FAULT_EVENT (0x080+n) the moment a fault appears
 *   - CONTROL (0x000) enable / disable / e-stop / clear, PARAM_REQ (0x600+n) on a 16-entry table
 * Speed follows the setpoint with a 600 rpm/s ramp. The encoder runs at 8192 counts per wheel turn,
 * so at 160 rpm the 16-bit count wraps about every 3 s, which exercises the H562's unwrap.
 * Faults like a real driver: bad CRC on SPEED_CMD, frozen COUNTER, and no SPEED_CMD for 100 ms
 * while enabled (can be switched off with "emu timeout off").
 */
#ifndef UNIDRIVE_EMU_H
#define UNIDRIVE_EMU_H

#include <stdbool.h>
#include <stdint.h>

/* Provided by can_tester.c */
bool tester_can_send(uint16_t id, const uint8_t *data, uint8_t dlc);
void tester_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** Look at a received standard data frame. @return true if the emulator used it. */
bool emu_on_frame(uint32_t id, const uint8_t *data, uint8_t dlc);
/** Call every loop: 1 ms physics, 10 Hz STATUS, timeouts. */
void emu_poll(void);
/** Console command "emu ...". argv[0] is "emu". */
void emu_command(int argc, char **argv);
bool emu_any_active(void);

#endif /* UNIDRIVE_EMU_H */

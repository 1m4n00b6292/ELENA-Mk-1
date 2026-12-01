/**
 * @file    can_tester.h
 * @brief   ELENA Mk1 CAN bench tester for the VolRemote F103 board (STM32F103C8 + TJA1051T).
 *          A second CAN node for the L2 bench tests: ACKs and logs every frame, sends test frames,
 *          checks the H562's `canburst` sequence, and (L3) emulates the four UNIDRIVE wheel drivers
 *          (unidrive_emu.c). Driven from a terminal on USART2 (PA2 TX, PA3 RX), 115200 8N1.
 *
 * Hook into the CubeMX main.c:
 *   USER CODE Includes : #include "can_tester.h"
 *   USER CODE 2        : tester_init();
 *   USER CODE 3        : tester_poll();      (inside while (1))
 */
#ifndef CAN_TESTER_H
#define CAN_TESTER_H

void tester_init(void);
void tester_poll(void);

#endif /* CAN_TESTER_H */

/**
 * @file    bringup_shell.h
 * @brief   Temporary L2 bring-up shell on the UART (type `help`). Replaced by the L4 console.
 */
#ifndef ELENA_BRINGUP_SHELL_H
#define ELENA_BRINGUP_SHELL_H

void bringup_shell_run(void) __attribute__((noreturn));

#endif /* ELENA_BRINGUP_SHELL_H */

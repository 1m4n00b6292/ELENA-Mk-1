/**
 * @file    link_console.h
 * @brief   L4 console commands: link, linkmon, param, status. Called from the bring-up shell.
 */
#ifndef ELENA_LINK_CONSOLE_H
#define ELENA_LINK_CONSOLE_H

#include <stdbool.h>

/** @return true if argv[0] was one of the L4 commands (and it ran). */
bool link_console_execute(int argc, char **argv);
/** Prints new link log entries while `linkmon` is on. Call from the shell loop. */
void link_console_poll(void);
/** Prints the TEST MODE warning at boot if not all four drivers are fitted (parameter drv_fitted). */
void link_console_boot_notice(void);
/** Help lines for the L4 commands. */
void link_console_help(void);

#endif /* ELENA_LINK_CONSOLE_H */

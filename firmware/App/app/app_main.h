/**
 * @file    app_main.h
 * @brief   Creates the tasks and starts FreeRTOS. Called once from main() after bsp_init()/wdt_init().
 */
#ifndef ELENA_APP_MAIN_H
#define ELENA_APP_MAIN_H

void app_main(void) __attribute__((noreturn));

#endif /* ELENA_APP_MAIN_H */

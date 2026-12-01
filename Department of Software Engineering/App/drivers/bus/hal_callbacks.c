/**
 * @file    hal_callbacks.c
 * @brief   L2: the one place that implements the HAL's weak completion callbacks.
 *          Each callback only routes by peripheral instance to the owning driver, so no other file
 *          defines a HAL_..._Callback and two drivers can never fight over one.
 *          The SPI1 (Pi link) hooks are weak here and get their real bodies in L4.
 *          HAL_TIM_PeriodElapsedCallback stays in main.c (CubeMX owns it for the TIM6 timebase).
 */
#include "main.h"
#include "can_bus.h"
#include "spi_bus.h"
#include "uart_dma.h"

/* ------------------------------------------------------------------ L4 hooks (Pi SPI link) */
__attribute__((weak)) void spi_link_on_done(bool error) { (void)error; }

/* ------------------------------------------------------------------ UART */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) { uart_dma_on_tx_cplt(); }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance == USART1) { uart_dma_on_rx_event(size); }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) { uart_dma_on_error(); }
}

/* ------------------------------------------------------------------ SPI */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI3)      { spi_bus_on_done(false); }
    else if (hspi->Instance == SPI1) { spi_link_on_done(false); }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI3)      { spi_bus_on_done(true); }
    else if (hspi->Instance == SPI1) { spi_link_on_done(true); }
}

/* ------------------------------------------------------------------ FDCAN */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
    if (hfdcan->Instance != FDCAN1) { return; }
    if (its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) { can_bus_on_fifo_lost(); }
    if (its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)  { can_bus_on_rx(0); }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
    if (hfdcan->Instance != FDCAN1) { return; }
    if (its & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) { can_bus_on_fifo_lost(); }
    if (its & FDCAN_IT_RX_FIFO1_NEW_MESSAGE)  { can_bus_on_rx(1); }
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t buffers)
{
    (void)buffers;
    if (hfdcan->Instance == FDCAN1) { can_bus_on_tx_complete(); }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
    if (hfdcan->Instance == FDCAN1) { can_bus_on_error_status(its); }
}

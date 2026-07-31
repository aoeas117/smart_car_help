#ifndef STUB_UART_H
#define STUB_UART_H
#include <stdint.h>
#include <stdbool.h>
typedef enum { UART_0, UART_1, UART_2, UART_3 } uart_index_enum;
typedef enum { UART2_TX_P33_9 } uart_tx_pin_enum;
typedef enum { UART2_RX_P33_8 } uart_rx_pin_enum;
void uart_init(uart_index_enum, uint32_t, uart_tx_pin_enum, uart_rx_pin_enum);
void uart_rx_interrupt(uart_index_enum, uint8_t);
uint8_t uart_query_byte(uart_index_enum, uint8_t*);
void uart_write_buffer(uart_index_enum, const uint8_t*, uint32_t);
#endif

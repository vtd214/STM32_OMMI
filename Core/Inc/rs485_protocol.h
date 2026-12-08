
#ifndef RS485_PROTOCOL_H
#define RS485_PROTOCOL_H

#include "main.h"

#include <stdint.h>

/* ================= FUNCTIONS ================= */

void RS485_Init(void);
void RS485_Process(void);

void RS485_SendFeedback(void);
void RS485_SendImuFeedback(void);
void RS485_SendPidFeedback(void);

uint32_t RS485_GetLastCommandTime(void);
uint8_t RS485_HasVelocityCommand(void);

/* ================= TARGET DEBUG ================= */

extern volatile float uart_target_m1;
extern volatile float uart_target_m2;
extern volatile float uart_target_m3;
extern volatile float uart_target_m4;

/* ================= UART DEBUG ================= */

extern volatile uint32_t debug_uart_rx_count;
extern volatile uint32_t debug_uart_parse_ok;
extern volatile uint32_t debug_uart_parse_fail;
extern volatile uint32_t debug_uart_crc_fail;

extern volatile uint32_t debug_uart_error_count;
extern volatile uint32_t debug_uart_tx_ok;
extern volatile uint32_t debug_uart_tx_fail;
extern volatile uint32_t debug_uart_overflow;

extern volatile uint8_t debug_uart_watchdog;

#endif

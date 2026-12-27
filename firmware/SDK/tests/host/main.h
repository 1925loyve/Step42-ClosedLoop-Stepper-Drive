/* Host-only stub for the HAL includes in Step42SlaveProtocol and the UART SDK. */
#ifndef ST42_TEST_MAIN_H
#define ST42_TEST_MAIN_H
#include <stdint.h>

typedef struct { uint8_t unused; } UART_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout);
#endif

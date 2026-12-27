#include "step42_stm32_hal.h"

extern UART_HandleTypeDef huart2;

static Step42_STM32HAL_Handle stepper;

void Step42_STM32HAL_DemoInit(void)
{
    Step42_STM32HAL_Init(&stepper, &huart2, 100U);
}

/* Polling example for a dedicated UART, with streaming disabled.
 * Call immediately after transmission. Do not run a second RX handler.
 */
static int wait_reply(uint8_t cmd, uint8_t seq, Step42_Response *reply)
{
    uint32_t start = HAL_GetTick();
    uint8_t byte, status;
    Step42_Response r;
    Step42_ParserInit(&stepper.parser);
    while (HAL_GetTick() - start < stepper.timeout_ms) {
        HAL_StatusTypeDef rx = HAL_UART_Receive(stepper.huart, &byte, 1U, 2U);
        if (rx == HAL_TIMEOUT) continue;
        if (rx != HAL_OK) return -1;
        Step42_ParseResult result = Step42_STM32HAL_ParseByte(&stepper, byte, &r);
        if (result < 0) return -1;
        if (result != STEP42_PARSE_FRAME || r.cmd != cmd || r.seq != seq) continue;
        if (r.cmd == STEP42_CMD_STREAM && r.seq == 0 && r.len > 1) continue;
        if (Step42_ResponseStatus(&r, &status) != 0) return -1;
        if (reply) *reply = r;
        return status;
    }
    return -2;
}

/* 0: acknowledged, positive: device status, negative: local error or timeout. */
int Step42_UART_ExampleExchange(const uint8_t *raw, uint16_t len, Step42_Response *reply)
{
    if (!stepper.huart || !raw || len < 6U || len > STEP42_MAX_FRAME_SIZE ||
        raw[2] + 6U != len)
        return -1;
    if (HAL_UART_Transmit(stepper.huart, (uint8_t *)raw, len, stepper.timeout_ms) != HAL_OK)
        return -1;
    return wait_reply(raw[3], raw[4], reply);
}

int Step42_UART_ExampleQuery(Step42_Status *status)
{
    Step42_Response r;
    if (Step42_STM32HAL_Query(&stepper) != STEP42_HAL_OK) return -1;
    int rc = wait_reply(STEP42_CMD_QUERY, stepper.seq, &r);
    return rc ? rc : Step42_DecodeQueryStatus(&r, status);
}

void Step42_STM32HAL_DemoRun(void)
{
    if (Step42_STM32HAL_SetMode(&stepper, STEP42_MODE_CLOSED_POSITION) ||
        wait_reply(STEP42_CMD_MODE, stepper.seq, 0)) return;
    if (Step42_STM32HAL_Enable(&stepper, 1U) ||
        wait_reply(STEP42_CMD_ENABLE, stepper.seq, 0)) return;
    if (!Step42_STM32HAL_SetAngle(&stepper, 90.0f))
        (void)wait_reply(STEP42_CMD_ANGLE, stepper.seq, 0);
}

void Step42_STM32HAL_DemoSpeed(void)
{
    if (Step42_STM32HAL_SetMode(&stepper, STEP42_MODE_OPEN_SPEED) ||
        wait_reply(STEP42_CMD_MODE, stepper.seq, 0)) return;
    if (Step42_STM32HAL_Enable(&stepper, 1U) ||
        wait_reply(STEP42_CMD_ENABLE, stepper.seq, 0)) return;
    if (!Step42_STM32HAL_SetSpeed(&stepper, 1000, 3000U))
        (void)wait_reply(STEP42_CMD_SPEED, stepper.seq, 0);
}

void Step42_STM32HAL_DemoStop(void)
{
    if (!Step42_STM32HAL_Stop(&stepper))
        (void)wait_reply(STEP42_CMD_STOP, stepper.seq, 0);
}

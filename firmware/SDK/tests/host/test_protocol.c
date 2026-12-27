/* Build from the SDK directory as described in README.md. No motor required. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "step42_stm32_hal.h"
#include "step42_can_transport.h"
#include "Step42SlaveProtocol.h"

static Step42Slave_Frame_t request;
static uint8_t raw[STEP42_MAX_FRAME_SIZE];

static Step42Slave_Frame_t parse_request(const uint8_t *bytes, uint16_t n)
{
    Step42Slave_Parser_t parser;
    Step42Slave_Frame_t frame = {0};
    Step42Slave_ParserInit(&parser);
    assert(n >= 6 && n <= CTRL_MAX_FRAME_SIZE);
    for (uint16_t i = 0; i < n; ++i)
        assert(Step42Slave_ProcessByte(&parser, bytes[i], &frame) == (i + 1 == n));
    return frame;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data,
                                   uint16_t len, uint32_t timeout)
{
    assert(uart && timeout == 100);
    request = parse_request(data, len);
    return HAL_OK;
}

static void can_roundtrip(const uint8_t *bytes, uint16_t n)
{
    Step42_CAN_Reassembler rx;
    Step42_CAN_Packet packets[STEP42_CAN_MAX_SEGMENTS];
    uint8_t out[STEP42_MAX_FRAME_SIZE];
    uint16_t got = 0;
    uint8_t count = Step42_CAN_Encode(bytes, n, packets, STEP42_CAN_MAX_SEGMENTS);
    /* The first packet holds six bytes and each continuation holds seven. */
    assert(count == 1 + n / 7);
    Step42_CAN_ReassemblerInit(&rx);
    if (count > 2) {
        assert(Step42_CAN_ReassemblerPush(&rx, packets[0].data, packets[0].len,
                                          out, sizeof(out), &got) == 0);
        assert(Step42_CAN_ReassemblerPush(&rx, packets[2].data, packets[2].len,
                                          out, sizeof(out), &got) == -1);
    }
    for (uint8_t i = 0; i < count; ++i) {
        assert(packets[i].len <= 8);
        assert(packets[i].data[0] == (i ? 0xB0 + i : 0xA0));
        assert(Step42_CAN_ReassemblerPush(&rx, packets[i].data, packets[i].len,
                                          out, sizeof(out), &got) == (i + 1 == count));
    }
    assert(got == n && memcmp(bytes, out, n) == 0);
}

static Step42_Response reply(uint8_t cmd, uint8_t seq, uint8_t *payload, uint8_t len)
{
    Step42_Parser parser;
    Step42_Response r = {0};
    uint8_t n = Step42Slave_BuildResponse(raw, sizeof(raw), cmd, seq, payload, len);
    assert(n == len + 6);
    can_roundtrip(raw, n);
    Step42_ParserInit(&parser);
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n - 1; ++i)
            assert(Step42_ParseByte(&parser, raw[i], &r) == STEP42_PARSE_NONE);
        if (!pass)
            assert(Step42_ParseByte(&parser, raw[n - 1] ^ 1, &r) == STEP42_PARSE_CRC_ERROR);
        else
            assert(Step42_ParseByte(&parser, raw[n - 1], &r) == STEP42_PARSE_FRAME);
    }
    assert(r.cmd == cmd && r.seq == seq && r.len == len);
    assert(memcmp(r.payload, payload, len) == 0);
    return r;
}

static void check_readme_examples(void)
{
    const uint8_t ping[] = {0xA5, 0x5A, 0, 1, 1, 0x12};
    const uint8_t pong[] = {0x5A, 0xA5, 2, 0x81, 1, 0, 0x14, 0xE4};
    const uint8_t query[] = {0xA5, 0x5A, 0, 7, 2, 0x65};
    const uint8_t signal[] = {0xA5, 0x5A, 5, 0x27, 3, 5, 0x85, 0xFF, 45, 0, 0x68};
    const uint8_t ack[] = {0x5A, 0xA5, 1, 0xA7, 3, 0, 0x77};
    uint8_t version[] = {CTRL_STATUS_OK, CTRL_PROTO_VERSION};

    assert(Step42_BuildPing(raw, sizeof(raw), 1) == sizeof(ping));
    assert(memcmp(raw, ping, sizeof(ping)) == 0);
    reply(CTRL_CMD_PING, 1, version, 2);
    assert(memcmp(raw, pong, sizeof(pong)) == 0);
    assert(Step42_BuildQuery(raw, sizeof(raw), 2) == sizeof(query));
    assert(memcmp(raw, query, sizeof(query)) == 0);
    assert(Step42_BuildSignalInput(raw, sizeof(raw), 3, 1, 0, 1, -123, 45) == sizeof(signal));
    assert(memcmp(raw, signal, sizeof(signal)) == 0);
    reply(CTRL_CMD_SIGNAL_INPUT, 3, version, 1);
    assert(memcmp(raw, ack, sizeof(ack)) == 0);
}

int main(void)
{
    Step42_Status status = {0};
    Step42_Telemetry t;
    Step42_STM32HAL_Handle motor;
    UART_HandleTypeDef uart = {0};
    uint8_t payload[CTRL_MAX_PAYLOAD] = {0};
    uint16_t n;

    assert(CTRL_PROTO_VERSION == 20 && STEP42_MAX_FRAME_SIZE == CTRL_MAX_FRAME_SIZE);
    check_readme_examples();
    for (uint8_t len = 0; len <= CTRL_MAX_PAYLOAD; ++len) {
        n = Step42_BuildFrame(raw, sizeof(raw), STEP42_CMD_QUERY, 42, payload, len);
        assert(parse_request(raw, n).len == len);
        can_roundtrip(raw, n);
        reply(CTRL_CMD_QUERY, 42, payload, len);
    }
    assert(Step42_GetPulseSpeedLimit(1) == 5000 && Step42_GetPulseSpeedLimit(32) == 30000);
    assert(Step42_BuildSetSpeed(raw, sizeof(raw), 1, -30001, 500) == 0);
    assert(Step42_BuildSetAngle(raw, sizeof(raw), 1, 7201) == 0);
    assert(Step42_BuildSetMicrosteps(raw, sizeof(raw), 1, 3) == 0);
    assert(Step42_BuildSetCurrent(raw, sizeof(raw), 1, 4, 1) == 0);
    Step42_STM32HAL_Init(&motor, &uart, 100);
    assert(Step42_STM32HAL_SetSpeed(&motor, -30000, 3000) == STEP42_HAL_OK);
    assert(request.cmd == CTRL_CMD_SPEED && Step42Slave_ReadI16(request.payload) == -30000);
    assert(Step42_STM32HAL_SetSignals(&motor, 1, 0, 1, -123, 45) == STEP42_HAL_OK);
    assert(request.cmd == CTRL_CMD_SIGNAL_INPUT && request.len == 5 && request.seq == 2);
    assert(request.payload[0] == 5 && Step42Slave_ReadI16(request.payload + 1) == -123);
    assert(Step42Slave_ReadI16(request.payload + 3) == 45);
    assert(Step42_STM32HAL_SetExternalPositionTarget(&motor, -2.5f, 1) == STEP42_HAL_OK);
    assert(request.cmd == CTRL_CMD_EXTERNAL_POSITION_TARGET && request.payload[0] == 1);
    assert(request.payload[1] == 6 && request.payload[4] == 255);

    /* Layout from Step42Comms_SendQuery: offset 20 is part of Kd in v20. */
    Step42Slave_WriteU16(payload, 20, 2);
    Step42Slave_WriteU16(payload, 26, 32);
    payload[32] = STEP42_BOARD_CAN;
    payload[68] = 5;
    payload[69] = 3;
    payload[70] = 8;
    Step42_Response r = reply(CTRL_CMD_QUERY, 3, payload, 71);
    assert(Step42_DecodeQueryStatus(&r, &status) == 0);
    assert(status.microsteps == 32 && status.can_node_id == 5);
    assert(status.board_mode == STEP42_BOARD_CAN);
    assert(status.hold_current == 3 && status.run_current == 8);
    r = reply(CTRL_CMD_QUERY, 4, payload, 22);
    assert(Step42_DecodeQueryStatus(&r, &status) == 0 && status.microsteps == 2);
    assert(status.board_mode == 0 && status.run_current == 12);

    memset(payload, 0, sizeof(payload));
    Step42Slave_WriteI16(payload, 12, -125);
    Step42Slave_WriteU16(payload, 14, 4096);
    r = reply(CTRL_CMD_STREAM, 0, payload, 31);
    assert(Step42_DecodeStreamTelemetry(&r, &t) == 0);
    assert(t.absolute_angle_deg == 90 && t.speed_rpm == -12.5f);
    puts("OK: v20 framing, CRC, UART HAL mock, CAN segments, query and telemetry");
    return 0;
}

/* Single-node, polling example. Call from a task, not from an ISR.
 * Use a dedicated bus with RX FIFO0, normal mode, Classic CAN 500 kbit/s.
 * FDCAN: reserve a standard filter and use Tx FIFO. bxCAN: enable TXFP.
 * Disable streaming for this example. Change the handle and ID as needed.
 */
#include "main.h"
#include "step42_can_transport.h"

#define NODE 1U
#define COMMAND_ID STEP42_CAN_COMMAND_ID(NODE)
#define RESPONSE_ID STEP42_CAN_RESPONSE_ID(NODE)
#define TIMEOUT_MS 100U

#if defined(HAL_FDCAN_MODULE_ENABLED)
extern FDCAN_HandleTypeDef hfdcan1;

/* Some HAL versions store the DLC shifted inside DataLength. */
static const uint32_t dlc[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

int Step42_CAN_ExampleInit(void)
{
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = RESPONSE_ID;
    f.FilterID2 = 0x7FFU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
            FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        return -1;
    return HAL_FDCAN_Start(&hfdcan1) == HAL_OK ? 0 : -1;
}

static int send_packet(Step42_CAN_Packet *p, uint32_t start)
{
    FDCAN_TxHeaderTypeDef h = {0};
    h.Identifier = COMMAND_ID;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = dlc[p->len];
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    while (!HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1))
        if (HAL_GetTick() - start >= TIMEOUT_MS) return -1;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, p->data) == HAL_OK ? 0 : -1;
}

static int read_packet(uint8_t *data)
{
    FDCAN_RxHeaderTypeDef h;
    if (!HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0)) return 0;
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, data) != HAL_OK)
        return -1;
    if (h.IdType != FDCAN_STANDARD_ID || h.Identifier != RESPONSE_ID ||
        h.RxFrameType != FDCAN_DATA_FRAME || h.FDFormat != FDCAN_CLASSIC_CAN)
        return 0;
    for (int i = 1; i <= 8; ++i)
        if (h.DataLength == dlc[i]) return i;
    return -1;
}

#elif defined(HAL_CAN_MODULE_ENABLED)
extern CAN_HandleTypeDef hcan1;

int Step42_CAN_ExampleInit(void)
{
    CAN_FilterTypeDef f = {0};
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = RESPONSE_ID << 5;
    f.FilterMaskIdHigh = 0x7FFU << 5;
    f.FilterMaskIdLow = 0x06U; /* Match IDE and RTR too. */
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14U; /* STM32F407 CAN1 */
    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) return -1;
    return HAL_CAN_Start(&hcan1) == HAL_OK ? 0 : -1;
}

static int send_packet(Step42_CAN_Packet *p, uint32_t start)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mailbox;
    h.StdId = COMMAND_ID;
    h.IDE = CAN_ID_STD;
    h.RTR = CAN_RTR_DATA;
    h.DLC = p->len;
    while (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan1))
        if (HAL_GetTick() - start >= TIMEOUT_MS) return -1;
    return HAL_CAN_AddTxMessage(&hcan1, &h, p->data, &mailbox) == HAL_OK ? 0 : -1;
}

static int read_packet(uint8_t *data)
{
    CAN_RxHeaderTypeDef h;
    if (!HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) return 0;
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, data) != HAL_OK)
        return -1;
    if (h.IDE != CAN_ID_STD || h.StdId != RESPONSE_ID || h.RTR != CAN_RTR_DATA)
        return 0;
    return h.DLC <= 8U ? (int)h.DLC : -1;
}
#else
#error "Enable the STM32 HAL FDCAN or CAN module"
#endif

/* 0: acknowledged, positive: device status, negative: local error or timeout.
 * The request must be built by Step42_Build...; pass NULL if no data needed.
 */
int Step42_CAN_ExampleExchange(const uint8_t *raw, uint16_t len, Step42_Response *reply)
{
    Step42_CAN_Packet packets[STEP42_CAN_MAX_SEGMENTS];
    Step42_CAN_Reassembler rx;
    Step42_Parser parser;
    Step42_Response r;
    uint8_t bytes[STEP42_MAX_FRAME_SIZE], data[64], status;
    uint16_t n;
    uint8_t count = Step42_CAN_Encode(raw, len, packets, STEP42_CAN_MAX_SEGMENTS);
    uint32_t start = HAL_GetTick();
    if (!count || raw[2] + 6U != len) return -1;
    Step42_CAN_ReassemblerInit(&rx);
    for (uint8_t i = 0; i < count; ++i)
        if (send_packet(&packets[i], start) != 0) return -1;

    while (HAL_GetTick() - start < TIMEOUT_MS) {
        int size = read_packet(data);
        if (size < 0) return -1;
        if (!size) continue;
        int done = Step42_CAN_ReassemblerPush(&rx, data, (uint8_t)size,
                                               bytes, sizeof(bytes), &n);
        if (done < 0) return -1;
        if (!done) continue;
        Step42_ParserInit(&parser);
        for (uint16_t i = 0; i < n; ++i) {
            Step42_ParseResult result = Step42_ParseByte(&parser, bytes[i], &r);
            if (result < 0) return -1;
            if (result == STEP42_PARSE_FRAME && r.cmd == raw[3] && r.seq == raw[4]) {
                if (r.cmd == STEP42_CMD_STREAM && r.seq == 0 && r.len > 1)
                    continue;
                if (Step42_ResponseStatus(&r, &status) != 0) return -1;
                if (reply) *reply = r;
                return status;
            }
        }
    }
    return -2;
}

static uint8_t seq;

int Step42_CAN_ExampleQuery(Step42_Status *status)
{
    Step42_Response r;
    uint8_t raw[STEP42_MAX_FRAME_SIZE];
    uint16_t n = Step42_BuildQuery(raw, sizeof(raw), ++seq);
    int rc = Step42_CAN_ExampleExchange(raw, n, &r);
    return rc ? rc : Step42_DecodeQueryStatus(&r, status);
}

/* Optional motion test, only on a clear axis with a verified zero. */
void Step42_CAN_ExampleEnableAndMove(void)
{
    uint8_t raw[STEP42_MAX_FRAME_SIZE];
    uint16_t n = Step42_BuildSetMode(raw, sizeof(raw), ++seq, STEP42_MODE_CLOSED_POSITION);
    if (Step42_CAN_ExampleExchange(raw, n, 0) != 0) return;
    n = Step42_BuildEnable(raw, sizeof(raw), ++seq, 1U);
    if (Step42_CAN_ExampleExchange(raw, n, 0) != 0) return;
    n = Step42_BuildSetAngle(raw, sizeof(raw), ++seq, 90.0f);
    (void)Step42_CAN_ExampleExchange(raw, n, 0);
}

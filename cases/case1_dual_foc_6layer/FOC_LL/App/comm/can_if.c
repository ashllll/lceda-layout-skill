#include "can_if.h"
#include "app.h"
#include "config_store.h"
#include "enc_as5600_i2c.h"
#include "fdcan.h"
#include "foc.h"
#include <math.h>
#include <string.h>

#define RX_COUNT 16U
#define ALL_AXES ((1U << MOTOR_AXIS_COUNT) - 1U)
#define CMD_ID (0x100U + ConfigStore_GetCan()->node_id)
#define REPLY_ID (0x200U + ConfigStore_GetCan()->node_id)

enum
{
    CMD_QUERY    = 0x00, /* 查询轴状态、位置/速度与故障码 */
    CMD_ENABLE   = 0x01, /* 使能指定轴（或双轴）进入闭环运行 */
    CMD_DISABLE  = 0x02, /* 关闭指定轴（或双轴）功率输出并退回待机 */
    CMD_ZERO     = 0x03, /* 将当前机械位置清零作为多圈零点 */
    CMD_POSITION = 0x04, /* 下发关节目标位置（rad） */
    CMD_SPEED    = 0x05  /* 下发目标转速（rpm） */
};

typedef struct
{
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
} RxFrame;

/* Single producer (IT0), single consumer (foreground). Unsigned counters wrap. */
static RxFrame queue[RX_COUNT];
static volatile uint32_t produced, consumed, rx_dropped;
static uint8_t can_active_mask;
static uint32_t last_rx_ms;
static bool started;
static uint32_t last_start_ms;

bool CanIf_ApplyConfig(void)
{
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0U,
        .FilterType = FDCAN_FILTER_DUAL, .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = CMD_ID, .FilterID2 = 0U
    };
    started = false;
    last_start_ms = HAL_GetTick();
    /* CubeMX leaves the controller in READY. Stop only accepts BUSY. */
    if (hfdcan2.State == HAL_FDCAN_STATE_BUSY && HAL_FDCAN_Stop(&hfdcan2) != HAL_OK)
    {
        return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK ||
        HAL_FDCAN_ConfigFilter(&hfdcan2, &filter) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        return false;
    }
    started = true;
    return true;
}

void CanIf_Init(void)
{
    (void)CanIf_ApplyConfig();
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t events)
{
    if (hfdcan != &hfdcan2 || (events & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U)
    {
        FDCAN_RxHeaderTypeDef h;
        /* HAL expands DLC 9..15 to as many as 64 bytes before returning. */
        uint8_t bytes[64] = {0};
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &h, bytes) != HAL_OK) { break; }
        if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN) { continue; }
        uint32_t head = produced;
        if (head - consumed >= RX_COUNT) { ++rx_dropped; continue; }
        RxFrame *slot = &queue[head % RX_COUNT];
        slot->id = (uint16_t)h.Identifier;
        slot->dlc = (uint8_t)h.DataLength;
        memcpy(slot->data, bytes, sizeof(slot->data));
        __DMB();
        produced = head + 1U;
    }
}

static int16_t EncodeVelocity(float v)
{
    if (isnan(v)) { return 0; }
    if (v >= 32767.0f) { return 32767; }
    if (v <= -32768.0f) { return -32768; }
    return (int16_t)(v + (v < 0.0f ? -0.5f : 0.5f));
}

static void Reply(unsigned int axis)
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0U) { return; }
    FDCAN_TxHeaderTypeDef tx = {
        .Identifier = REPLY_ID, .IdType = FDCAN_STANDARD_ID, .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8, .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF, .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS
    };
    MotorHwSample s;
    bool sampled = MotorHw_ReadSample(axis, &s);
    FocControlMode mode = Foc_GetMode(axis);
    uint32_t fault = App_FaultReason(axis);
    uint8_t data[8] = {0};
    data[0] = (uint8_t)(axis | ((uint32_t)App_AxisState(axis) << 2U) | ((uint32_t)mode << 5U));
    data[1] = (uint8_t)(fault & 0xDFU);
    if (sampled)
    {
        if (s.position_valid) { data[0] |= 0x80U; }
        int16_t vel = EncodeVelocity(mode == FOC_MODE_SPEED ? App_MotorSpeedRpm(axis, &s) :
                                     App_JointVelocity(axis, &s) * 100.0f);
        float pos = App_JointPosition(axis, &s);
        /* Native little-endian on STM32G474. */
        memcpy(data + 2, &vel, sizeof(vel));
        memcpy(data + 4, &pos, sizeof(pos));
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx, data);
}

static void Dispatch(const RxFrame *frame)
{
    if (frame->id == 0U)
    {
        App_DisableOutputs(ALL_AXES);
        can_active_mask = 0U;
        return;
    }
    if (frame->id != CMD_ID || frame->dlc != FDCAN_DLC_BYTES_8) { return; }
    uint8_t cmd = frame->data[0];
    unsigned int axis = frame->data[1];
    bool both = axis == 0xFFU && (cmd == CMD_ENABLE || cmd == CMD_DISABLE);
    if (cmd > CMD_SPEED || (!both && axis >= MOTOR_AXIS_COUNT)) { return; }
    float target = 0.0f;
    if (cmd == CMD_POSITION || cmd == CMD_SPEED)
    {
        memcpy(&target, frame->data + 4, sizeof(target));
        if (!isfinite(target)) { return; }
    }

    last_rx_ms = HAL_GetTick();
    uint8_t mask = both ? ALL_AXES : (1U << axis);
    const char *result = NULL;
    switch (cmd)
    {
        case CMD_ENABLE:
            can_active_mask |= App_EnableOutputs(mask);
            break;
        case CMD_DISABLE:
            App_DisableOutputs(mask);
            can_active_mask &= (uint8_t)~mask;
            break;
        case CMD_ZERO:
            if (Foc_GetMode(axis) != FOC_MODE_POSITION) { (void)Encoder_SetZero(axis); }
            break;
        case CMD_POSITION: result = App_SetPositionTarget(axis, target); break;
        case CMD_SPEED:    result = App_SetSpeedTarget(axis, target); break;
        case CMD_QUERY:    break;
    }
    if (result != NULL && strcmp(result, "OK") == 0) { can_active_mask |= mask; }
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((mask & (1U << i)) != 0U) { Reply(i); }
    }
}

void CanIf_Poll(void)
{
    FDCAN_ProtocolStatusTypeDef ps;
    /* Allow bus integration to finish before attempting another restart. */
    if ((!started || (HAL_FDCAN_GetProtocolStatus(&hfdcan2, &ps) == HAL_OK && ps.BusOff != 0U)) &&
        HAL_GetTick() - last_start_ms >= 10U)
    {
        (void)CanIf_ApplyConfig();
    }

    /* Bound work per poll even under continuous traffic. */
    uint32_t end = produced;
    __DMB();
    while (consumed != end)
    {
        uint32_t tail = consumed;
        RxFrame frame = queue[tail % RX_COUNT];
        __DMB();
        consumed = tail + 1U;
        Dispatch(&frame);
    }

    can_active_mask &= App_RunningAxes();
    uint16_t timeout = ConfigStore_GetCan()->timeout_ms;
    if (timeout != 0U && can_active_mask != 0U && HAL_GetTick() - last_rx_ms >= timeout)
    {
        App_DisableOutputs(can_active_mask);
        can_active_mask = 0U;
    }
}

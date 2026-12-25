/**
 * @file usb_hostif.c
 * @brief 基于 foc_usb (WinUSB Bulk) 的 VOFA JustFloat 波形、文本命令与 50 Hz 双轴遥测。
 */
#include "usb_hostif.h"
#include "foc_usb.h"
#include "command.h"
#include "app.h"
#include "config_store.h"
#include "motor_hw.h"
#include "foc.h"
#include "adc_monitor.h"
#include "board_critical.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define USB_FAULT_LATCHED     0x100U
#define USB_VOFA_PERIOD_MS    1U
#define USB_HOST_PERIOD_MS    20U
#define USB_RAD_TO_DEG        57.29577951308232f
#define USB_CMD_MAX_BYTES     128U
#define USB_REPLY_MAX_BYTES   1024U

typedef enum
{
    USB_MODE_VOFA = 0, /* VOFA+ JustFloat 波形模式（1 kHz 二进制浮点流） */
    USB_MODE_CONFIG,   /* 文本配置/命令行交互模式（不主动发周期遥测） */
    USB_MODE_HOST      /* 上位机双轴状态遥测模式（50 Hz 文本遥测） */
} UsbMode;

/* 14 通道 float + 4 B 帧尾 = 60 B (< 64 B)，单包直发不拆包、不触发 ZLP。 */
static struct
{
    float channel[14];
    uint8_t tail[4];
} vofa_frame = {{0}, {0x00U, 0x00U, 0x80U, 0x7FU}};

static char rx_buf[USB_CMD_MAX_BYTES];
static char pending_cmd[USB_CMD_MAX_BYTES];
static char reply_buf[USB_REPLY_MAX_BYTES];
static char telemetry_buf[512];

static unsigned int rx_len;
static bool rx_discard;
static bool cmd_pending;
static bool cmd_async_wait;
static unsigned int reply_len;
static uint8_t rx_err; /* 1=忙，2=行过长或含 NUL */
static UsbMode mode;
static unsigned int vofa_axis = MOTOR_AXIS_M0;
static uint32_t last_tx_ms;
static CommandCalibrationStage progress_sent;

/* 非阻塞分片发送状态（适配 FocUsb_Write 单次 64 B 上限）。 */
static const uint8_t *tx_ptr;
static uint16_t tx_len;
static uint16_t tx_off;

/** @brief 继续发送当前缓冲区，全部提交后返回 true。 */
static bool Usb_PumpTx(void)
{
    while (tx_off < tx_len)
    {
        size_t n = FocUsb_Write(tx_ptr + tx_off, (size_t)(tx_len - tx_off));
        if (n == 0U) { return false; }
        tx_off += (uint16_t)n;
    }
    tx_ptr = NULL;
    tx_len = 0U;
    tx_off = 0U;
    return true;
}

/** @brief 登记待发送缓冲区，上一笔数据未发完时返回 false。 */
static bool Usb_StartTx(const void *data, uint16_t len)
{
    if (tx_off < tx_len || len == 0U) { return false; }
    tx_ptr = (const uint8_t *)data;
    tx_len = len;
    tx_off = 0U;
    (void)Usb_PumpTx();
    return true;
}

/** @brief 读取 USB 数据并按行组装待处理的文本命令。 */
static void Usb_DrainRx(void)
{
    uint8_t chunk[64];
    for (;;)
    {
        size_t n = FocUsb_Read(chunk, sizeof(chunk));
        if (n == 0U) { break; }
        for (size_t i = 0U; i < n; ++i)
        {
            char ch = (char)chunk[i];
            if (ch == '\n' || ch == '\r')
            {
                if (!rx_discard && rx_len > 0U)
                {
                    if (cmd_pending || cmd_async_wait || reply_len > 0U)
                    {
                        rx_err = 1U;
                    }
                    else
                    {
                        rx_buf[rx_len] = '\0';
                        memcpy(pending_cmd, rx_buf, rx_len + 1U);
                        cmd_pending = true;
                    }
                }
                rx_len = 0U;
                rx_discard = false;
            }
            else if (!rx_discard)
            {
                if (ch != '\0' && rx_len < (sizeof(rx_buf) - 1U)) { rx_buf[rx_len++] = ch; }
                else { rx_discard = true; rx_err = 2U; }
            }
        }
    }
}

/** @brief 处理待执行命令、异步进度与应答，指示是否占用本轮发送。 */
static bool Usb_ServiceCommand(void)
{
    if (cmd_async_wait)
    {
        static const char *const progress[] = {"", "P CALIBRATION ZERO\r\n", "P CALIBRATION COGGING\r\n"};
        CommandCalibrationStage stage = Command_CalibrationStage();
        if (mode != USB_MODE_VOFA && stage != COMMAND_CAL_IDLE && stage != progress_sent)
        {
            if (Usb_StartTx(progress[stage], (uint16_t)strlen(progress[stage])))
            {
                progress_sent = stage;
            }
        }
        if (Command_Poll(reply_buf, sizeof(reply_buf)))
        {
            reply_len = (mode != USB_MODE_VOFA) ? (unsigned int)strlen(reply_buf) : 0U;
            cmd_async_wait = false;
        }
        return true;
    }

    if (reply_len > 0U)
    {
        if (Usb_StartTx(reply_buf, (uint16_t)reply_len)) { reply_len = 0U; }
        return true;
    }

    if (cmd_pending)
    {
        char line[USB_CMD_MAX_BYTES];
        memcpy(line, pending_cmd, sizeof(line));
        cmd_pending = false;
        progress_sent = COMMAND_CAL_IDLE;

        bool done = true;
        bool force_reply = false;
        if (strcmp(line, "config on") == 0)
        {
            mode = USB_MODE_CONFIG;
            snprintf(reply_buf, sizeof(reply_buf), "OK CONFIG\r\n");
        }
        else if (strcmp(line, "host on") == 0)
        {
            mode = USB_MODE_HOST;
            snprintf(reply_buf, sizeof(reply_buf), "OK HOST 1\r\n");
        }
        else if (strcmp(line, "config off") == 0 || strcmp(line, "host off") == 0)
        {
            mode = USB_MODE_VOFA;
            force_reply = true;
            snprintf(reply_buf, sizeof(reply_buf), "OK WAVEFORM\r\n");
        }
        else if (strcmp(line, "vofa axis 0") == 0 || strcmp(line, "vofa axis 1") == 0)
        {
            vofa_axis = (unsigned int)(line[10] - '0');
            force_reply = (mode == USB_MODE_VOFA);
            snprintf(reply_buf, sizeof(reply_buf), "OK VOFA_AXIS %u\r\n", vofa_axis);
        }
        else if (mode != USB_MODE_VOFA)
        {
            done = Command_Start(line, reply_buf, sizeof(reply_buf));
        }
        else
        {
            bool allow = (strncmp(line, "position", 8U) == 0 && isspace((unsigned char)line[8])) ||
                         (strncmp(line, "zero", 4U) == 0 && isspace((unsigned char)line[4])) ||
                         (strncmp(line, "speed", 5U) == 0 && isspace((unsigned char)line[5])) ||
                         (strncmp(line, "enable", 6U) == 0 && isspace((unsigned char)line[6])) ||
                         ((strncmp(line, "id", 2U) == 0 || strncmp(line, "iq", 2U) == 0) &&
                          isspace((unsigned char)line[2]));
            if (allow) { done = Command_Start(line, reply_buf, sizeof(reply_buf)); }
            else       { reply_buf[0] = '\0'; }
        }

        if (!done)
        {
            cmd_async_wait = true;
            return true;
        }
        if (mode == USB_MODE_VOFA && !force_reply) { reply_buf[0] = '\0'; }
        reply_len = (unsigned int)strlen(reply_buf);
        return true;
    }

    if (rx_err != 0U)
    {
        uint8_t err = rx_err;
        rx_err = 0U;
        if (mode != USB_MODE_VOFA)
        {
            snprintf(reply_buf, sizeof(reply_buf), (err == 1U) ? "ERR BUSY\r\n" : "ERR LINE_TOO_LONG\r\n");
            reply_len = (unsigned int)strlen(reply_buf);
            return true;
        }
    }

    return mode == USB_MODE_CONFIG;
}

/** @brief 将双轴状态和反馈格式化为遥测文本，返回字节数。 */
static unsigned int BuildTelemetry(void)
{
    unsigned int len = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        MotorHwSample s;
        float fb[7];
        float joint_pos = NAN, joint_vel = NAN;
        bool position_valid = false;
        float rpm = NAN, pos = NAN, bus = NAN, target;
        uint32_t faults = 0xFFFFFFFFU;
        const ConfigState *st = ConfigStore_Get(i);

        if (MotorHw_ReadSample(i, &s))
        {
            faults = s.faults;
            position_valid = s.position_valid;
            if (position_valid) { joint_pos = App_JointPosition(i, &s); }
            if ((s.faults & (MOTOR_FAULT_ENCODER | MOTOR_FAULT_STALE)) == 0U)
            {
                rpm = App_MotorSpeedRpm(i, &s);
                joint_vel = App_JointVelocity(i, &s);
                pos = s.mechanical_angle_rad * USB_RAD_TO_DEG;
            }
            if ((s.faults & MOTOR_FAULT_BUS_SAMPLE) == 0U) { bus = s.vbus_v; }
        }
        if ((App_FaultAxes() & (1U << i)) != 0U) { faults |= USB_FAULT_LATCHED | App_FaultReason(i); }

        uint32_t saved = Board_EnterCritical();
        unsigned int control_mode = Foc_GetMode(i);
        target = Foc_GetSpeedTarget(i);
        Foc_GetFeedback(i, fb);
        Board_ExitCritical(saved);

        len += (unsigned int)snprintf(telemetry_buf + len, sizeof(telemetry_buf) - len,
            "T %u %u %u %lu %.7g %.7g %.7g %.7g %.7g %.7g %u %.9g %.9g %.7g %u\r\n",
            i,
            (unsigned int)((App_RunningAxes() >> i) & 1U),
            (unsigned int)(st->saved && !st->dirty && st->params.calibrated),
            (unsigned long)faults, (double)rpm, (double)target, (double)pos,
            (double)bus, (double)fb[0], (double)fb[1], control_mode, (double)joint_pos, (double)joint_vel,
            (double)fb[6], (unsigned int)position_valid);
    }
    return len;
}

/** @brief 轮询 USB 命令收发，并按当前模式定期发送遥测数据。 */
void UsbVofa_Poll(void)
{
    Usb_DrainRx();
    if (!Usb_PumpTx()) { return; }
    if (Usb_ServiceCommand()) { return; }

    uint32_t now = HAL_GetTick();
    uint32_t period = (mode == USB_MODE_HOST) ? USB_HOST_PERIOD_MS : USB_VOFA_PERIOD_MS;
    if ((uint32_t)(now - last_tx_ms) < period) { return; }
    last_tx_ms = now;

    if (mode == USB_MODE_HOST)
    {
        unsigned int len = BuildTelemetry();
        (void)Usb_StartTx(telemetry_buf, (uint16_t)len);
        return;
    }

    float ch[14] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, 0.0f, 0.0f};
    unsigned int ax = vofa_axis;
    MotorHwSample s;
    bool has_sample = MotorHw_ReadSample(ax, &s);
    if (has_sample)
    {
        if ((s.faults & (MOTOR_FAULT_MEASUREMENT | MOTOR_FAULT_STALE)) == 0U)
        {
            ch[0] = s.ia_a;
            ch[1] = s.ib_a;
            ch[2] = -s.ia_a - s.ib_a;
        }
        if (s.feedback_complete && (s.faults & MOTOR_FAULT_ENCODER) == 0U)
        {
            ch[3] = App_MotorSpeedRpm(ax, &s);
        }
        if ((s.faults & MOTOR_FAULT_BUS_SAMPLE) == 0U) { ch[4] = s.vbus_v; }
    }
    else
    {
        (void)AdcMonitor_ReadBusVoltage(&ch[4]);
    }

    uint32_t saved = Board_EnterCritical();
    Foc_GetFeedback(ax, &ch[5]);
    Board_ExitCritical(saved);
    /* Position mode reuses channels 9 and 10 for joint measured/desired position (rad). */
    if (Foc_GetMode(ax) == FOC_MODE_POSITION)
    {
        ch[9] = has_sample && s.position_valid ? App_JointPosition(ax, &s) : NAN;
        ch[10] = App_PositionTarget(ax);
    }
    else { ch[10] *= USB_RAD_TO_DEG; }
    ch[11] = (float)ax;
    ch[12] = (float)(App_RunningAxes() & 1U);
    ch[13] = (float)((App_RunningAxes() >> 1U) & 1U);

    memcpy(vofa_frame.channel, ch, sizeof(ch));
    (void)Usb_StartTx(&vofa_frame, (uint16_t)sizeof(vofa_frame));
}

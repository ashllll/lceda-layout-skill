#ifndef FOC_USB_H
#define FOC_USB_H

#include <stddef.h>
#include <stdint.h>

/** @brief 配置 USB 时钟同步，注册 WinUSB 类并使能 USB 中断。 */
void FocUsb_Init(void);
/** @brief 轮询 VBUS 检测引脚，按插拔状态启动或停止 USB 设备。 */
void FocUsb_Task(void);

/* Main context only. A return of zero means no data or no room yet. */
/** @brief 从接收缓冲区取出最多 capacity 字节，返回实际读取量。 */
size_t FocUsb_Read(uint8_t *data, size_t capacity);
/** @brief 尝试向 IN 端点提交数据，返回本次接受的字节数。 */
size_t FocUsb_Write(const uint8_t *data, size_t length);

#endif

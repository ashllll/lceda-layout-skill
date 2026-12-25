/**
 * @file usb_hostif.h
 * @brief WinUSB JustFloat 波形、文本配置与双轴 HOST 遥测接口。
 */
#ifndef USB_HOSTIF_H
#define USB_HOSTIF_H

/** @brief 轮询 USB 命令收发，并按当前模式定期发送遥测数据。 */
void UsbVofa_Poll(void);

#endif

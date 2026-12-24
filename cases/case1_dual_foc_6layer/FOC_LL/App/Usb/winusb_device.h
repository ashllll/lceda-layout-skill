#ifndef FOC_WINUSB_DEVICE_H
#define FOC_WINUSB_DEVICE_H

#include "usbd_core.h"

#define WINUSB_EP_OUT      0x01U
#define WINUSB_EP_IN       0x81U
#define WINUSB_PACKET_SIZE 64U

extern USBD_DescriptorsTypeDef WinUsb_Descriptors;
extern USBD_ClassTypeDef WinUsb_Class;

/** @brief 返回 WinUSB 配置描述符及其字节数。 */
uint8_t *WinUsb_ConfigDescriptor(uint16_t *length);
/** @brief 校验微软厂商请求，并按主机请求长度发送 OS 描述符。 */
USBD_StatusTypeDef WinUsb_DescriptorRequest(USBD_HandleTypeDef *device,
                                           USBD_SetupReqTypedef *request);

#endif

#include "usb.h"
#include "winusb_device.h"

/** @brief 将 HAL 操作结果转换为 USB 设备栈状态码。 */
static USBD_StatusTypeDef Status(HAL_StatusTypeDef status)
{
  if (status == HAL_OK)
  {
    return USBD_OK;
  }
  return status == HAL_BUSY ? USBD_BUSY : USBD_FAIL;
}

/** @brief 关联设备栈与 PCD 句柄，并配置端点包存储区。 */
USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *device)
{
  hpcd_USB_FS.pData = device;
  device->pData = &hpcd_USB_FS;

  /* The first 64 bytes are reserved for the eight-entry buffer table. */
  if (HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x00U, PCD_SNG_BUF, 0x040U) != HAL_OK ||
      HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x80U, PCD_SNG_BUF, 0x080U) != HAL_OK ||
      HAL_PCDEx_PMAConfig(&hpcd_USB_FS, WINUSB_EP_OUT, PCD_SNG_BUF, 0x0C0U) != HAL_OK ||
      HAL_PCDEx_PMAConfig(&hpcd_USB_FS, WINUSB_EP_IN, PCD_SNG_BUF, 0x100U) != HAL_OK)
  {
    return USBD_FAIL;
  }

  return USBD_OK;
}

/** @brief 释放 USB 外设控制器资源。 */
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *dev)
{
  return Status(HAL_PCD_DeInit(dev->pData));
}

/** @brief 启动 USB 外设控制器，使设备可连接到主机。 */
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *dev)
{
  return Status(HAL_PCD_Start(dev->pData));
}

/** @brief 停止 USB 外设控制器。 */
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *dev)
{
  PCD_HandleTypeDef *pcd = dev->pData;
  USBD_StatusTypeDef status = Status(HAL_PCD_Stop(pcd));
  if (status == USBD_OK)
  {
    /* A cable can be removed while the USB macrocell is suspended. */
    CLEAR_BIT(pcd->Instance->CNTR, USB_CNTR_LPMODE);
    CLEAR_BIT(pcd->Instance->CNTR, USB_CNTR_FSUSP);
    pcd->Instance->ISTR = 0U;
  }
  return status;
}

/** @brief 按端点地址、类型及最大包长打开端点。 */
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *dev, uint8_t ep,
                                  uint8_t type, uint16_t packet_size)
{
  return Status(HAL_PCD_EP_Open(dev->pData, ep, packet_size, type));
}

/** @brief 按地址关闭对应的 IN 或 OUT 端点。 */
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *dev, uint8_t ep)
{
  return Status(HAL_PCD_EP_Close(dev->pData, ep));
}

/** @brief 清空指定 USB 端点的缓冲数据。 */
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *dev, uint8_t ep)
{
  return Status(HAL_PCD_EP_Flush(dev->pData, ep));
}

/** @brief 将指定 USB 端点置为 STALL 状态。 */
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *dev, uint8_t ep)
{
  return Status(HAL_PCD_EP_SetStall(dev->pData, ep));
}

/** @brief 清除指定端点的 STALL 状态。 */
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *dev, uint8_t ep)
{
  return Status(HAL_PCD_EP_ClrStall(dev->pData, ep));
}

/** @brief 根据端点地址及方向查询 STALL 标志。 */
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *dev, uint8_t ep)
{
  PCD_HandleTypeDef *pcd = dev->pData;
  uint8_t index = ep & 0x7FU;
  return (ep & 0x80U) ? pcd->IN_ep[index].is_stall : pcd->OUT_ep[index].is_stall;
}

/** @brief 将主机分配的 USB 设备地址写入控制器。 */
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *dev, uint8_t address)
{
  return Status(HAL_PCD_SetAddress(dev->pData, address));
}

/** @brief 向指定 IN 端点提交待发送缓冲区。 */
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *dev, uint8_t ep,
                                    uint8_t *data, uint32_t length)
{
  return Status(HAL_PCD_EP_Transmit(dev->pData, ep, data, length));
}

/** @brief 为指定 OUT 端点设置接收缓冲区和长度。 */
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *dev, uint8_t ep,
                                          uint8_t *data, uint32_t length)
{
  return Status(HAL_PCD_EP_Receive(dev->pData, ep, data, length));
}

/** @brief 返回指定 OUT 端点实际收到的字节数。 */
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *dev, uint8_t ep)
{
  return HAL_PCD_EP_GetRxCount(dev->pData, ep);
}

/** @brief 为 USB 设备栈提供毫秒延时。 */
void USBD_LL_Delay(uint32_t delay)
{
  HAL_Delay(delay);
}

/** @brief 将收到的 SETUP 包交给 USB 设备栈解析。 */
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_SetupStage(pcd->pData, (uint8_t *)pcd->Setup);
}

/** @brief 将 OUT 端点号及接收缓冲区交给设备栈。 */
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *pcd, uint8_t endpoint)
{
  (void)USBD_LL_DataOutStage(pcd->pData, endpoint, pcd->OUT_ep[endpoint].xfer_buff);
}

/** @brief 通知设备栈指定 IN 端点完成数据传输。 */
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *pcd, uint8_t endpoint)
{
  (void)USBD_LL_DataInStage(pcd->pData, endpoint, pcd->IN_ep[endpoint].xfer_buff);
}

/** @brief 总线复位时设置全速模式，并复位设备栈状态。 */
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_SetSpeed(pcd->pData, USBD_SPEED_FULL);
  (void)USBD_LL_Reset(pcd->pData);
}

/** @brief 将总线挂起事件转交 USB 设备栈。 */
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_Suspend(pcd->pData);
}

/** @brief 通知 USB 设备栈总线已恢复。 */
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_Resume(pcd->pData);
}

/** @brief 将设备连接事件转交 USB 设备栈。 */
void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_DevConnected(pcd->pData);
}

/** @brief 将设备断开事件转交 USB 设备栈。 */
void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *pcd)
{
  (void)USBD_LL_DevDisconnected(pcd->pData);
}

/** @brief 将 USB 高优先级中断交给全速 PCD 驱动处理。 */
void USB_HP_IRQHandler(void)
{
  HAL_PCD_IRQHandler(&hpcd_USB_FS);
}

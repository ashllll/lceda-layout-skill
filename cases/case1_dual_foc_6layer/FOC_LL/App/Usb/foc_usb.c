#include "foc_usb.h"
#include "main.h"
#include "usb.h"
#include "winusb_device.h"
#include "usbd_ctlreq.h"

static USBD_HandleTypeDef device;
static uint8_t receive_buffer[WINUSB_PACKET_SIZE];
static uint8_t transmit_buffer[WINUSB_PACKET_SIZE];
static uint16_t receive_length;
static uint16_t receive_offset;
static uint8_t transmit_busy;
static uint8_t transmit_zlp;
static uint8_t connected;
static uint8_t interface_status[2];

/** @brief 打开 WinUSB 批量端点并准备接收首个 OUT 包。 */
static uint8_t InitClass(USBD_HandleTypeDef *dev, uint8_t configuration)
{
  (void)configuration;
  if (USBD_LL_OpenEP(dev, WINUSB_EP_IN, USBD_EP_TYPE_BULK,
                     WINUSB_PACKET_SIZE) != USBD_OK)
  {
    return USBD_FAIL;
  }
  if (USBD_LL_OpenEP(dev, WINUSB_EP_OUT, USBD_EP_TYPE_BULK,
                     WINUSB_PACKET_SIZE) != USBD_OK)
  {
    (void)USBD_LL_CloseEP(dev, WINUSB_EP_IN);
    return USBD_FAIL;
  }

  dev->ep_in[WINUSB_EP_IN & 0x7FU].is_used = 1U;
  dev->ep_out[WINUSB_EP_OUT].is_used = 1U;
  /* The ST core uses this marker to run DeInit on a USB bus reset. */
  dev->pClassData = receive_buffer;
  receive_length = receive_offset = 0U;
  transmit_busy = transmit_zlp = 0U;
  return USBD_LL_PrepareReceive(dev, WINUSB_EP_OUT, receive_buffer,
                                sizeof(receive_buffer));
}

/** @brief 关闭批量端点并复位 WinUSB 接口状态。 */
static uint8_t DeInitClass(USBD_HandleTypeDef *dev, uint8_t configuration)
{
  (void)configuration;
  if (dev->pClassData != NULL)
  {
    (void)USBD_LL_CloseEP(dev, WINUSB_EP_OUT);
    (void)USBD_LL_CloseEP(dev, WINUSB_EP_IN);
  }
  dev->ep_in[WINUSB_EP_IN & 0x7FU].is_used = 0U;
  dev->ep_out[WINUSB_EP_OUT].is_used = 0U;
  dev->pClassData = NULL;
  receive_length = receive_offset = 0U;
  transmit_busy = transmit_zlp = 0U;
  return USBD_OK;
}

/** @brief 分派控制传输请求，处理接口状态和 WinUSB 描述符查询。 */
static uint8_t Setup(USBD_HandleTypeDef *dev, USBD_SetupReqTypedef *request)
{
  if ((request->bmRequest & USB_REQ_TYPE_MASK) == USB_REQ_TYPE_VENDOR)
  {
    return WinUsb_DescriptorRequest(dev, request);
  }

  if (dev->dev_state == USBD_STATE_CONFIGURED && request->wValue == 0U)
  {
    if (request->bmRequest == 0x81U && request->wIndex == 0U)
    {
      if (request->bRequest == USB_REQ_GET_INTERFACE && request->wLength == 1U)
      {
        return USBD_CtlSendData(dev, interface_status, 1U);
      }
      if (request->bRequest == USB_REQ_GET_STATUS && request->wLength == 2U)
      {
        return USBD_CtlSendData(dev, interface_status, 2U);
      }
    }
    if (request->bmRequest == 0x01U && request->wIndex == 0U &&
        request->bRequest == USB_REQ_SET_INTERFACE && request->wLength == 0U)
    {
      return USBD_OK;
    }
    if (request->bmRequest == 0x02U && request->bRequest == USB_REQ_CLEAR_FEATURE &&
        request->wLength == 0U)
    {
      if (request->wIndex == WINUSB_EP_OUT)
      {
        receive_length = receive_offset = 0U;
        return USBD_LL_PrepareReceive(dev, WINUSB_EP_OUT, receive_buffer,
                                      sizeof(receive_buffer));
      }
      if (request->wIndex == WINUSB_EP_IN)
      {
        transmit_busy = transmit_zlp = 0U;
        return USBD_OK;
      }
    }
  }

  USBD_CtlError(dev, request);
  return USBD_FAIL;
}

/** @brief 记录 OUT 端点接收结果，供应用层读取。 */
static uint8_t DataOut(USBD_HandleTypeDef *dev, uint8_t endpoint)
{
  if (endpoint == WINUSB_EP_OUT)
  {
    receive_length = (uint16_t)USBD_LL_GetRxDataSize(dev, WINUSB_EP_OUT);
    receive_offset = 0U;
    if (receive_length == 0U)
    {
      return USBD_LL_PrepareReceive(dev, WINUSB_EP_OUT, receive_buffer,
                                    sizeof(receive_buffer));
    }
  }
  return USBD_OK;
}

/** @brief 处理 IN 端点发送完成事件并更新发送状态。 */
static uint8_t DataIn(USBD_HandleTypeDef *dev, uint8_t endpoint)
{
  if (endpoint == (WINUSB_EP_IN & 0x7FU))
  {
    if (transmit_zlp != 0U)
    {
      transmit_zlp = 0U;
      if (USBD_LL_Transmit(dev, WINUSB_EP_IN, NULL, 0U) == USBD_OK)
      {
        return USBD_OK;
      }
    }
    transmit_busy = 0U;
  }
  return USBD_OK;
}

USBD_ClassTypeDef WinUsb_Class = {
  .Init = InitClass,
  .DeInit = DeInitClass,
  .Setup = Setup,
  .DataIn = DataIn,
  .DataOut = DataOut,
  .GetFSConfigDescriptor = WinUsb_ConfigDescriptor
};

/** @brief 配置 USB 时钟同步，注册 WinUSB 类并使能 USB 中断。 */
void FocUsb_Init(void)
{
  RCC_CRSInitTypeDef crs = {0};

  __HAL_RCC_CRS_CLK_ENABLE();
  crs.Prescaler = RCC_CRS_SYNC_DIV1;
  crs.Source = RCC_CRS_SYNC_SOURCE_USB;
  crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000U, 1000U);
  crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
  crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&crs);

  if (USBD_Init(&device, &WinUsb_Descriptors, 0U) != USBD_OK ||
      USBD_RegisterClass(&device, &WinUsb_Class) != USBD_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(USB_HP_IRQn, 6U, 0U);
  HAL_NVIC_SetPriority(USB_LP_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(USB_HP_IRQn);
  HAL_NVIC_EnableIRQ(USB_LP_IRQn);
}

/** @brief 实盘 USB_5V 经 D4 直接供电给 5V 轨（无独立 VBUS_DET 引脚），初始化后立即启动 USB。 */
void FocUsb_Task(void)
{
  if (!connected)
  {
    connected = USBD_Start(&device) == USBD_OK;
  }
}

/** @brief 从接收缓冲区取出最多 capacity 字节，返回实际读取量。 */
size_t FocUsb_Read(uint8_t *data, size_t capacity)
{
  size_t count = 0;
  uint32_t primask = __get_PRIMASK();

  if (data == NULL || capacity == 0U)
  {
    return 0U;
  }
  __disable_irq();
  if (connected && device.dev_state == USBD_STATE_CONFIGURED &&
      receive_length != 0U)
  {
    count = receive_length - receive_offset;
    if (count > capacity)
    {
      count = capacity;
    }
    memcpy(data, receive_buffer + receive_offset, count);
    receive_offset += (uint16_t)count;
    if (receive_offset == receive_length)
    {
      receive_length = receive_offset = 0U;
      (void)USBD_LL_PrepareReceive(&device, WINUSB_EP_OUT, receive_buffer,
                                   sizeof(receive_buffer));
    }
  }
  __set_PRIMASK(primask);
  return count;
}

/** @brief 尝试向 IN 端点提交数据，返回本次接受的字节数。 */
size_t FocUsb_Write(const uint8_t *data, size_t length)
{
  size_t count = 0;
  uint32_t primask = __get_PRIMASK();

  if (data == NULL || length == 0U)
  {
    return 0U;
  }
  __disable_irq();
  if (connected && device.dev_state == USBD_STATE_CONFIGURED && !transmit_busy)
  {
    count = length < sizeof(transmit_buffer) ? length : sizeof(transmit_buffer);
    memcpy(transmit_buffer, data, count);
    transmit_busy = 1U;
    transmit_zlp = count == sizeof(transmit_buffer);
    if (USBD_LL_Transmit(&device, WINUSB_EP_IN, transmit_buffer, (uint32_t)count) != USBD_OK)
    {
      transmit_busy = transmit_zlp = 0U;
      count = 0U;
    }
  }
  __set_PRIMASK(primask);
  return count;
}

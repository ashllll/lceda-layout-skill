#include "winusb_device.h"
#include "main.h"
#include "usbd_ctlreq.h"

#ifndef FOC_USB_VID
#define FOC_USB_VID 0xCAFE /* Development only. Replace with an authorized VID. */
#endif
#ifndef FOC_USB_PID
#define FOC_USB_PID 0x40A4
#endif

#define LE16(x) ((uint8_t)(x)), ((uint8_t)((x) >> 8))
#define LE32(x) LE16(x), LE16((x) >> 16)

enum
{
  VendorInterface = 0,
  MicrosoftVendorRequest = 0x20,
  MicrosoftDescriptorIndex = 7,
  ConfigLength = 32,
  BosLength = 33,
  GuidPropertyNameLength = 42,
  GuidPropertyDataLength = 80,
  GuidPropertyLength = 10 + GuidPropertyNameLength + GuidPropertyDataLength,
  MicrosoftSetLength = 10 + 20 + GuidPropertyLength
};

static uint8_t device_descriptor[] = {
  18, USB_DESC_TYPE_DEVICE, LE16(0x0210), 0, 0, 0, USB_MAX_EP0_SIZE,
  LE16(FOC_USB_VID), LE16(FOC_USB_PID), LE16(0x0101), 1, 2, 3, 1
};

static uint8_t configuration_descriptor[] = {
  9, USB_DESC_TYPE_CONFIGURATION, LE16(ConfigLength), 1, 1, 0, 0xC0, 1,
  9, USB_DESC_TYPE_INTERFACE, VendorInterface, 0, 2, 0xFF, 0, 0, 0,
  7, USB_DESC_TYPE_ENDPOINT, WINUSB_EP_OUT, USBD_EP_TYPE_BULK, LE16(WINUSB_PACKET_SIZE), 0,
  7, USB_DESC_TYPE_ENDPOINT, WINUSB_EP_IN, USBD_EP_TYPE_BULK, LE16(WINUSB_PACKET_SIZE), 0
};

static uint8_t bos_descriptor[] = {
  5, USB_DESC_TYPE_BOS, LE16(BosLength), 1,
  28, USB_DEVICE_CAPABITY_TYPE, 5, 0,
  0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
  0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
  LE32(0x06030000), LE16(MicrosoftSetLength), MicrosoftVendorRequest, 0
};

static uint8_t microsoft_descriptor[] = {
  /* MS OS 2.0 Descriptor Set Header (flat layout for single-interface WinUSB device). */
  LE16(10), LE16(0), LE32(0x06030000),
  LE16(MicrosoftSetLength),

  /* Compatible ID and empty sub-compatible ID. */
  LE16(20), LE16(3),
  'W', 'I', 'N', 'U', 'S', 'B', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,

  /* REG_MULTI_SZ DeviceInterfaceGUIDs. */
  LE16(GuidPropertyLength), LE16(4), LE16(7),
  LE16(GuidPropertyNameLength),
  'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0, 'I', 0, 'n', 0, 't', 0, 'e', 0, 'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0, 'G', 0, 'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
  LE16(GuidPropertyDataLength),
  '{', 0, 'C', 0, '5', 0, 'D', 0, '9', 0, 'F', 0, '4', 0, 'B', 0, '2', 0, '-', 0, 'B', 0, '4', 0, 'B', 0, 'B', 0, '-', 0, '4', 0, '3', 0, '9', 0, 'F', 0, '-', 0, '9', 0, 'D', 0, '7', 0, '6', 0, '-', 0, 'F', 0, '0', 0, 'F', 0, 'A', 0, '2', 0, '1', 0, '3', 0, 'F', 0, 'F', 0, '7', 0, '8', 0, '2', 0, '}', 0, 0, 0, 0, 0
};

_Static_assert(sizeof(microsoft_descriptor) == MicrosoftSetLength, "MS OS descriptor size");
_Static_assert(sizeof(configuration_descriptor) == ConfigLength, "Configuration descriptor size");
_Static_assert(sizeof(bos_descriptor) == BosLength, "BOS descriptor size");

static uint8_t language[] = {4, USB_DESC_TYPE_STRING, 0x09, 0x04};
static uint8_t string_buffer[USBD_MAX_STR_DESC_SIZ];

/** @brief 返回 USB 设备描述符，并写回其字节数。 */
static uint8_t *Device(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(device_descriptor);
  return device_descriptor;
}

/** @brief 返回支持的 USB 字符串语言 ID 描述符及长度。 */
static uint8_t *Language(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(language);
  return language;
}

/** @brief 生成厂商名称的 USB 字符串描述符，并写回长度。 */
static uint8_t *Manufacturer(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)"DualFOC", string_buffer, length);
  return string_buffer;
}

/** @brief 生成产品名称的 USB 字符串描述符，并写回长度。 */
static uint8_t *Product(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t *)"G474 Dual FOC", string_buffer, length);
  return string_buffer;
}

/** @brief 返回设备序列号的 USB 字符串描述符及长度。 */
static uint8_t *Serial(USBD_SpeedTypeDef speed, uint16_t *length)
{
  static uint8_t serial[50];
  static const char hex[] = "0123456789ABCDEF";
  const uint32_t uid[] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
  size_t position = 2;

  (void)speed;
  serial[0] = sizeof(serial);
  serial[1] = USB_DESC_TYPE_STRING;
  for (size_t word = 0; word < 3; ++word)
  {
    for (unsigned int digit = 0; digit < 8; ++digit)
    {
      serial[position++] = (uint8_t)hex[(uid[word] >> (28U - 4U * digit)) & 0xFU];
      serial[position++] = 0;
    }
  }

  *length = sizeof(serial);
  return serial;
}

/** @brief 返回声明设备能力的 BOS 描述符及长度。 */
static uint8_t *Bos(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(bos_descriptor);
  return bos_descriptor;
}

USBD_DescriptorsTypeDef WinUsb_Descriptors = {
  .GetDeviceDescriptor = Device,
  .GetLangIDStrDescriptor = Language,
  .GetManufacturerStrDescriptor = Manufacturer,
  .GetProductStrDescriptor = Product,
  .GetSerialStrDescriptor = Serial,
  .GetConfigurationStrDescriptor = Product,
  .GetInterfaceStrDescriptor = Product,
  .GetBOSDescriptor = Bos
};

/** @brief 返回 WinUSB 配置描述符及其字节数。 */
uint8_t *WinUsb_ConfigDescriptor(uint16_t *length)
{
  *length = sizeof(configuration_descriptor);
  return configuration_descriptor;
}

/** @brief 校验微软厂商请求，并按主机请求长度发送 OS 描述符。 */
USBD_StatusTypeDef WinUsb_DescriptorRequest(USBD_HandleTypeDef *device,
                                           USBD_SetupReqTypedef *request)
{
  if (request->bmRequest != 0xC0 || request->bRequest != MicrosoftVendorRequest ||
      request->wValue != 0 || request->wIndex != MicrosoftDescriptorIndex ||
      request->wLength == 0)
  {
    USBD_CtlError(device, request);
    return USBD_FAIL;
  }

  uint16_t length = request->wLength;
  if (length > sizeof(microsoft_descriptor))
  {
    length = sizeof(microsoft_descriptor);
  }
  return USBD_CtlSendData(device, microsoft_descriptor, length);
}

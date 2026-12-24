#ifndef FOC_USBD_CONF_H
#define FOC_USBD_CONF_H

#include "stm32g4xx_hal.h"
#include <stdlib.h>
#include <string.h>

#define USBD_MAX_NUM_INTERFACES    1U
#define USBD_MAX_NUM_CONFIGURATION 1U
#define USBD_MAX_STR_DESC_SIZ      64U
#define USBD_SELF_POWERED          1U
#define USBD_CLASS_BOS_ENABLED     1U
#define USBD_LPM_ENABLED           0U
#define USBD_DEBUG_LEVEL           0U

#define USBD_malloc malloc
#define USBD_free free
#define USBD_memset memset
#define USBD_memcpy memcpy
#define USBD_Delay HAL_Delay
#define USBD_UsrLog(...)
#define USBD_ErrLog(...)
#define USBD_DbgLog(...)

#endif

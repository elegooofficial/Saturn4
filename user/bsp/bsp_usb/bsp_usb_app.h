#ifndef __bsp_usb_app_h
#define __bsp_usb_app_h

#include "main.h"

#include "usb_host_config.h"
#include "usb_host.h"
#include "fsl_device_registers.h"








#if ((defined USB_HOST_CONFIG_KHCI) && (USB_HOST_CONFIG_KHCI))
#ifndef CONTROLLER_ID
#define CONTROLLER_ID kUSB_ControllerKhci0
#endif
#endif
#if ((defined USB_HOST_CONFIG_EHCI) && (USB_HOST_CONFIG_EHCI))
#ifndef CONTROLLER_ID
#define CONTROLLER_ID kUSB_ControllerEhci0
#endif
#endif
#if ((defined USB_HOST_CONFIG_OHCI) && (USB_HOST_CONFIG_OHCI))
#ifndef CONTROLLER_ID
#define CONTROLLER_ID kUSB_ControllerOhci0
#endif
#endif
#if ((defined USB_HOST_CONFIG_IP3516HS) && (USB_HOST_CONFIG_IP3516HS))
#ifndef CONTROLLER_ID
#define CONTROLLER_ID kUSB_ControllerIp3516Hs0
#endif
#endif

#if defined(__GIC_PRIO_BITS)
#define USB_HOST_INTERRUPT_PRIORITY (25U)
#elif defined(__NVIC_PRIO_BITS) && (__NVIC_PRIO_BITS >= 3)
#define USB_HOST_INTERRUPT_PRIORITY (6U)
#else
#define USB_HOST_INTERRUPT_PRIORITY (3U)
#endif

#if defined(__cplusplus)
extern "C" {
#endif


typedef enum _usb_host_app_state
{
    kStatus_DEV_Idle = 0,
    kStatus_DEV_Attached,
    kStatus_DEV_Detached,
    kStatus_DEV_Try_Connect,

} usb_host_app_state_t;

extern usb_host_handle g_HostHandle;

typedef enum {
   APPLICATION_IDLE = 0,  
   APPLICATION_START,	 
   APPLICATION_READY,
   APPLICATION_DISCONNECT,
}ApplicationTypeDef;

extern ApplicationTypeDef Appli_state;

void USB_OTG1_IRQHandler(void);

void USB_HostApplicationInit(void);
void USB_HostTaskFn(void *param);

#if defined(__cplusplus)
}
#endif

#endif

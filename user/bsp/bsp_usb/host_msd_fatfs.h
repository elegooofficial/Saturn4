







#ifndef _HOST_MSD_FATFS_H_
#define _HOST_MSD_FATFS_H_

#include "usb_host.h"
#include "usb_host_msd.h"

#if defined(__cplusplus)
extern "C" {
#endif






#define MSD_FATFS_THROUGHPUT_TEST_ENABLE (0U)


typedef enum _usb_host_msd_run_state
{
    kUSB_HostMsdRunIdle = 0,
    kUSB_HostMsdRunSetInterface,
    kUSB_HostMsdRunWaitSetInterface,
    kUSB_HostMsdRunMassStorageTest
} usb_host_msd_run_state_t;


typedef struct _usb_host_msd_fatfs_instance
{
    usb_host_configuration_handle configHandle;
    usb_device_handle deviceHandle;
    usb_host_class_handle classHandle;
    usb_host_interface_handle interfaceHandle;
    uint8_t prevDeviceState;
    uint8_t deviceState;
    uint8_t runWaitState;
    uint8_t runState;
} usb_host_msd_fatfs_instance_t;

extern usb_host_msd_fatfs_instance_t g_MsdFatfsInstance;
extern volatile usb_status_t controlStatus;


















extern usb_status_t USB_HostMsdEvent(usb_device_handle deviceHandle,
                                     usb_host_configuration_handle configurationHandle,
                                     uint32_t eventCode);









void USB_HostMsdTask(void *arg);

#if defined(__cplusplus)
}
#endif

#endif

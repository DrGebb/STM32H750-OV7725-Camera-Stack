#include "RTE_Components.h"
#include CMSIS_device_header
#include "cmsis_os2.h"
#include "cam_types.h"

extern cam_status_t cam_app_start_thread(void);








void app_main(void) {


    osKernelInitialize();

    if (cam_app_start_thread() != CAM_OK) {

      while (1) {
        
      }
    }

    osKernelStart();

    for (;;) {
    }

    
}

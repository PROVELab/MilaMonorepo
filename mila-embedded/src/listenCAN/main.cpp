#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"


#include "esp_log.h"
#include "can_rx.h"
#include "../espBase/debug_esp.h" //for checking and restarting CAN bus
#include "../pecan/pecan.h"       //helper code for CAN stuff
#include "../programConstants.h"  //Constants
#include "bms_DATA.hpp"

StaticTask_t receiveMSG_Buffer;
StackType_t receiveMSG_Stack[STACK_SIZE];

// Prints one CSV line the first time each ID is seen



extern "C" void app_main(void) {
    //vTaskDelay(pdMS_TO_TICKS(10000));
   


    base_ESP_init();
    pecanInit config = {.nodeId = vitalsID, .pin1 = 16, .pin2 = 17};
    pecan_CanInit(config);

    xTaskCreate(bmsPrintTask, "bmsPrint", 4096, NULL, 1, NULL);

    xTaskCreateStaticPinnedToCore( // receives CAN Messages
        receiveMSG,                                              /* Function that implements the task. */
        "msgreceive",                                            /* Text name for the task. */
        STACK_SIZE,                                              /* Number of indexes in the xStack array. */
        (void*) 1, /* Parameter passed into the task. */ // should only use constants here. Global variables may be ok?
                                                         // cant be a stack variable.
        tskIDLE_PRIORITY,                                /* Priority at which the task is created. */
        receiveMSG_Stack,                                /* Array to use as the task's stack. */
        &receiveMSG_Buffer,                              /* Variable to hold the task's data structure. */
        tskNO_AFFINITY);

}
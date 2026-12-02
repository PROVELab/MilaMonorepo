
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "../pecan/pecan.h"
#include "../programConstants.h"

static const char* TAG = "prechargeCommander";

#define STACK_SIZE 10000

static void send_precharge_command(int8_t command) {
    CANPacket packet = {0};
    packet.id = combinedID(vitalsCommand, prechargeID);

    if (writeData(&packet, &command, 1) != SUCCESS) {
        ESP_LOGE(TAG, "failed to create precharge command");
        return;
    }

    sendPacket(&packet);
    ESP_LOGI(TAG, "sent %s command to precharge", command == enableContactor ? "enable/precharge" : "disable");
}

static void command_task(void* parameter) {
    (void) parameter;

    for (;;) {
        uint8_t input;
        if (uart_read_bytes(UART_NUM_0, &input, 1, portMAX_DELAY) != 1) continue;

        switch (input) {
            case 'p':
            case 'P':
            case 'e':
            case 'E':
                // The precharge node enters Precharging after receiving enableContactor.
                send_precharge_command(enableContactor);
                break;
            case 'd':
            case 'D': send_precharge_command(disableContactor); break;
            case '\r':
            case '\n': break;
            default: ESP_LOGW(TAG, "unknown command '%c'; use p/e to precharge or d to disable", input); break;
        }
    }
}

void receiveMSG(void* pvParameters){  //task handles recieving Messages
	PCANListenParamsCollection plpc={ .arr={{0}}, .defaultHandler = defaultPacketRecv, .size = 0, };

	//declare CanListenparams here, each param has 3 entries:
	//When recv msg with id = 'listen_id' according to matchtype (or 'mt'), 'handler' is called.
	
//task calls the appropriate ListenParams function when a CAN message is received
	for(;;){
		while(waitPackets(&plpc) != NOT_RECEIVED);
		taskYIELD();
	}
}

StaticTask_t receiveMSG_Buffer;
StackType_t receiveMSG_Stack[STACK_SIZE]; //buffer that the task will use as its stack

void app_main(void) {
    const esp_err_t uart_err = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    if (uart_err != ESP_OK && uart_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "failed to install UART0 input driver: %s", esp_err_to_name(uart_err));
        return;
    }

    pecanInit config = {.nodeId = telemetryID, .pin1 = 33, .pin2 = 32};
    pecan_CanInit(config);
    TaskHandle_t receiveHandler = xTaskCreateStaticPinnedToCore(  //receives CAN Messages 
		receiveMSG,       /* Function that implements the task. */
		"msgreceive",          /* Text name for the task. */
		STACK_SIZE,      /* Number of indexes in the xStack array. */
		( void * ) 1,    /* Task Parameter. Must remain in scope or be constant!*/ 
		tskIDLE_PRIORITY,/* Priority at which the task is created. */
		receiveMSG_Stack,          /* Array to use as the task's stack. */
		&receiveMSG_Buffer,   /* Variable to hold the task's data structure. */
		tskNO_AFFINITY);  //assign to either core

    ESP_LOGI(TAG, "type p or e to enable/precharge; type d to disable");
    xTaskCreate(command_task, "prechargeCommand", 4096, NULL, 5, NULL);
}

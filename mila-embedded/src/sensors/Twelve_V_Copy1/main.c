#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include "freertos/semphr.h"
#include <string.h>
#include "esp_timer.h"

#include "../../pecan/pecan.h"             //used for CAN
#include "../common/sensorHelper.hpp"      //used for compliance with vitals and sending data
#include "helper/myDefines.hpp"       //contains #define statements specific to this node like myId.
#include "../../espBase/debug_esp.h"
#include "esp_log.h"

static const char* TAG = "SensorMain";
//add declerations to allocate space for additional tasks here as needed
StaticTask_t receiveMSG_Buffer;
StackType_t receiveMSG_Stack[STACK_SIZE]; //buffer that the task will use as its stack

//For Standard behavior, fill in the collectData<NAME>() function(s).
//In the function, return an int32_t with the corresponding data
int32_t collect_Coolant_Freq_kHz(bool* cancelFrameSend){
    int32_t Coolant_Freq_kHz = 0;
	ESP_LOGI(TAG, "collecting Coolant_Freq_kHz");
    return Coolant_Freq_kHz;
}

int32_t collect_CoolantDutyCycle(bool* cancelFrameSend){
    int32_t CoolantDutyCycle = 0;
	ESP_LOGI(TAG, "collecting CoolantDutyCycle");
    return CoolantDutyCycle;
}

int32_t collect_CoolantDriver_Fault(bool* cancelFrameSend){
    int32_t CoolantDriver_Fault = 0;
	ESP_LOGI(TAG, "collecting CoolantDriver_Fault");
    return CoolantDriver_Fault;
}

int32_t collect_CoolantAvgCurrent_mA(bool* cancelFrameSend){
    int32_t CoolantAvgCurrent_mA = 0;
	ESP_LOGI(TAG, "collecting CoolantAvgCurrent_mA");
    return CoolantAvgCurrent_mA;
}

int32_t collect_CoolantPeakToAvg_mA(bool* cancelFrameSend){
    int32_t CoolantPeakToAvg_mA = 0;
	ESP_LOGI(TAG, "collecting CoolantPeakToAvg_mA");
    return CoolantPeakToAvg_mA;
}

int32_t collect_HAL_Effect_Current_mA(bool* cancelFrameSend){
    int32_t HAL_Effect_Current_mA = 0;
	ESP_LOGI(TAG, "collecting HAL_Effect_Current_mA");
    return HAL_Effect_Current_mA;
}

void receiveMSG(void* pvParameters){  //task handles recieving Messages
	PCANListenParamsCollection plpc={ .arr={{0}}, .defaultHandler = defaultPacketRecv, .size = 0, };
	sensorInit(&plpc,NULL); //vitals Compliance

	//declare CanListenparams here, each param has 3 entries:
	//When recv msg with id = 'listen_id' according to matchtype (or 'mt'), 'handler' is called.
	
//task calls the appropriate ListenParams function when a CAN message is received
	for(;;){
		while(waitPackets(&plpc) != NOT_RECEIVED);
		taskYIELD();
	}
}

void app_main(void){
	base_ESP_init();
	pecanInit config={.nodeId= myId, .pin1= defaultPin, .pin2= defaultPin};
	pecan_CanInit(config);   //initialize CAN

	//Declare tasks here as needed
	TaskHandle_t receiveHandler = xTaskCreateStaticPinnedToCore(  //receives CAN Messages 
		receiveMSG,       /* Function that implements the task. */
		"msgreceive",          /* Text name for the task. */
		STACK_SIZE,      /* Number of indexes in the xStack array. */
		( void * ) 1,    /* Task Parameter. Must remain in scope or be constant!*/ 
		tskIDLE_PRIORITY,/* Priority at which the task is created. */
		receiveMSG_Stack,          /* Array to use as the task's stack. */
		&receiveMSG_Buffer,   /* Variable to hold the task's data structure. */
		tskNO_AFFINITY);  //assign to either core
}

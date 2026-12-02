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

#include "coolant.h"
#include "intermoduleContactor.h"

static const char* TAG = "SensorMain";
//add declerations to allocate space for additional tasks here as needed
StaticTask_t receiveMSG_Buffer;
StackType_t receiveMSG_Stack[STACK_SIZE]; //buffer that the task will use as its stack

//For Standard behavior, fill in the collectData<NAME>() function(s).
//In the function, return an int32_t with the corresponding data

static int32_t avgCurrent = 0;
int32_t collect_CoolantAvgCurrent_mA(bool* cancelFrameSend){
    return avgCurrent = get_coolant_avg_current_mA();
}

int32_t collect_CoolantPeakToAvg_mA(bool* cancelFrameSend){
	return get_coolant_peak_current_mA() - avgCurrent;
}

int32_t collect_HAL_Effect_Current_mA(bool* cancelFrameSend){
    int32_t HAL_Effect_Current_mA = 0;
	ESP_LOGI(TAG, "collecting HAL_Effect_Current_mA");
    return HAL_Effect_Current_mA;
}

int32_t collect_Coolant_Freq_kHz(bool* cancelFrameSend){
    return get_coolant_freq_khz();
}

int32_t collect_CoolantDutyCycle(bool* cancelFrameSend){
	ESP_LOGI(TAG, "collect_CoolantPumpDutyCycle called");
    return get_coolant_duty_cycle();
}

int32_t collect_CoolantDriver_Fault(bool* cancelFrameSend){
    return get_coolant_fault_active();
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

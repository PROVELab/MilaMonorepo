#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include <inttypes.h>

#include "../../pecan/pecan.h"             //used for CAN
#include "../common/sensorHelper.hpp"      //used for compliance with vitals and sending data
#include "helper/myDefines.hpp"       //contains #define statements specific to this node like myId.
#include "../../espBase/debug_esp.h"
#include "flipFlop.h"
#include "terminalInput.h"
#include "powerControl.h"
#include "check_state.h"
#include "esp_log.h"

static const char* TAG = "SensorMain";
//add declerations to allocate space for additional tasks here as needed
StaticTask_t receiveMSG_Buffer;
StackType_t receiveMSG_Stack[STACK_SIZE]; //buffer that the task will use as its stack

//For Standard behavior, fill in the collectData<NAME>() function(s).
//In the function, return an int32_t with the corresponding data
int32_t collect_LV_Battery_mV(bool* cancelFrameSend){
    (void)cancelFrameSend;
    PowerControlMeasurements_t measurements;
    const int32_t voltage = powerDistributionGetLatestMeasurements(&measurements) ? measurements.battery_mV : -1;
    printf("LV_Battery_mV %" PRId32 "\n", voltage);
    return voltage;
}

int32_t collect_Switch_1_mV(bool* cancelFrameSend){
    (void)cancelFrameSend;
    PowerControlMeasurements_t measurements;
    const int32_t voltage = powerDistributionGetLatestMeasurements(&measurements) ? measurements.switch1Voltage_mV : -1;
    printf("Switch_1_mV %" PRId32 "\n", voltage);
    return voltage;
}

int32_t collect_Switch_2_mV(bool* cancelFrameSend){
    (void)cancelFrameSend;
    PowerControlMeasurements_t measurements;
    const int32_t voltage = powerDistributionGetLatestMeasurements(&measurements) ? measurements.switch2Voltage_mV : -1;
    printf("Switch_2_mV %" PRId32 "\n", voltage);
    return voltage;
}

int32_t collect_Switch_1_On(bool* cancelFrameSend){
    PowerControlMeasurements_t measurements;
    if (!powerDistributionGetLatestMeasurements(&measurements)) {
        if (cancelFrameSend) *cancelFrameSend = true;
        return -1;
    }
    const int32_t state = measurements.switch1On ? 1 : 0;
    printf("switch1_State: %" PRId32 "\n", state);
    return state;
}

int32_t collect_Switch_2_On(bool* cancelFrameSend){
    PowerControlMeasurements_t measurements;
    if (!powerDistributionGetLatestMeasurements(&measurements)) {
        if (cancelFrameSend) *cancelFrameSend = true;
        return -1;
    }
    const int32_t state = measurements.switch2On ? 1 : 0;
    printf("switch2_State: %" PRId32 "\n", state);
    return state;
}

//note, an error is indistinguishable from an overcurret,
//both will "report" around 33 Amps. (so we cant really read current above 30 Amps)
//regardless, more than 25 Amps of current should be interpreted as an overcurrent error, triggering a shut-off

//other errors that will "report" 33Amps include over-temperature, or if Out is above 3V while EN is off
	// (such as an open load slowly discharging after disabling the switch)
int32_t collect_Switch_1_mA(bool* cancelFrameSend){
    (void)cancelFrameSend;
    PowerControlMeasurements_t measurements;
    const int32_t current = powerDistributionGetLatestMeasurements(&measurements) ? measurements.switch1Current_mA : -1;
    printf("Switch_1_mA %" PRId32 "\n", current);
    return current;
}

int32_t collect_Switch_2_mA(bool* cancelFrameSend){
    (void)cancelFrameSend;
    PowerControlMeasurements_t measurements;
    const int32_t current = powerDistributionGetLatestMeasurements(&measurements) ? measurements.switch2Current_mA : -1;
    printf("Switch_2_mA %" PRId32 "\n", current);
    return current;
}

int32_t collect_PD_State(bool* cancelFrameSend){
    (void)cancelFrameSend;
    return (int32_t)powerDistributionGetState();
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
	pecanInit config={.nodeId= myId, .pin1= 17, .pin2= 16};
	pecan_CanInit(config);   //initialize CAN

    if (!flipFlopInit()) {
        ESP_LOGE(TAG, "Flip-flop GPIO initialization failed");
        esp_restart();
    } 
    if (!powerDistributionStateCheckStart(myId)) {
        ESP_LOGE(TAG, "Power-distribution state checker failed to start");
        esp_restart();
    }
    if (!powerDistributionControlStart(powerDistributionGetLatestMeasurements)) {
        ESP_LOGE(TAG, "Power-distribution safety controller failed to start");
        esp_restart();
    } 
    terminalInputStart();
    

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

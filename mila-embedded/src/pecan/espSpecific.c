
#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pecan.h"

static const char* TAG = "PecanESP";

void flexiblePrint(const char* str) { ESP_LOGI(TAG, "%s", str); }

// State changing management task.
#define busStatus_TaskSize 4096
static StaticTask_t busStatus_Task;
static StackType_t busStatus_Stack[busStatus_TaskSize];

void checkBusStatus(void* pvParameters) {
    int32_t myNodeId = *((int32_t*) pvParameters);
    uint32_t alerts;
    esp_err_t alertStatus;
    for (;;) {
        alertStatus = twai_read_alerts(&alerts, portMAX_DELAY);
        if (alertStatus == ESP_OK) {
            ESP_LOGI(TAG, "TWAI alerts received: 0x%" PRIX32, alerts);
            if (alerts & TWAI_ALERT_BUS_OFF) {
                ESP_LOGW(TAG, "Bus-off detected, initiating recovery");
                if (twai_initiate_recovery() != ESP_OK) {
                    ESP_LOGE(__func__, "Invalid recovery attempt");
                    // esp_restart(); 
                }

            } else if (alerts & TWAI_ALERT_BUS_RECOVERED) {
                // After recovering, twai enters stopped state. Lets enter the start state
                int err = twai_start();
                if (err != ESP_OK) {
                    // restarts commented out to make shynn happy
                    // ESP_LOGE(TAG, "error restarting Can: %d. Attempting to reboot", err);
                    // esp_restart();
                    ESP_LOGE(__func__, "Error Starting CAN");
                } else {
                    ESP_LOGI(__func__, "CAN Drier Started after recovery");
                    // mutexPrint("Can Driver Started\n\n");
                    // send update indicating Bus restarted
                    sendStatusUpdate(canRecoveryFlag, myNodeId);
                }
            }
            if (alerts & TWAI_ALERT_RX_FIFO_OVERRUN) {
                // Hardware RX FIFO overrun (frames were dropped)
                ESP_LOGE(__func__, "TWAI: RX FIFO overrun detected — at least one frame was lost\n");
                sendStatusUpdate(canRXOverunFlag, myNodeId);
            }
        } else if (alertStatus != ESP_ERR_TIMEOUT) {
            ESP_LOGE(__func__, "confused on what state we are in. Should never happen. rebooting\n");
            vTaskDelay(pdMS_TO_TICKS(3000));
            esp_restart();
        }
    }
}
#define defaultTxPin GPIO_NUM_17
#define defaultRxPin GPIO_NUM_16

// Initialize Can for esps, also give logic for starting and restarting bus based on alerts
void pecan_CanInit(pecanInit config) {
    // parse config options
    static int nodeId;
    nodeId = config.nodeId; // need nodeId to persist, since used as task param
    const int txPin = config.pin1 == defaultPin ? defaultTxPin : config.pin1;
    const int rxPin = config.pin2 == defaultPin ? defaultRxPin : config.pin2;

    // Initialize configuration structures using macro initializers.
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(txPin, rxPin, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    // Install TWAI driver
    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
        ESP_LOGI(__func__, "Driver installed");
    } else {
        ESP_LOGE(__func__, "Failed to install driver in pecan_CanInit");
        // esp_restart();
    }

    // Start TWAI driver
    if (twai_start() == ESP_OK) {
        ESP_LOGI(__func__, "Driver started");
    } else {
        ESP_LOGE(__func__, "Failed to start TWAI driver in pecan_CanInit");
        // esp_restart();
    }

    if (twai_reconfigure_alerts(
            TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_RX_FIFO_OVERRUN, // Alerts we care about
            NULL // NULL since dont need old alerts
            ) != ESP_OK) {
        ESP_LOGE(TAG, "couldn't configure alerts. Attempting Restart");
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_restart();
    }
    // Create static State task
    xTaskCreateStatic(checkBusStatus,           // task function
                      "CAN_STATE",              // name
                      busStatus_TaskSize,       // stack depth
                      (void*) &nodeId,          // pass NodeID
                      configMAX_PRIORITIES - 1, // highest priority!
                      busStatus_Stack,          // stack buffer
                      &busStatus_Task           // task control block
    );

    // sendStatusUpdate(initFlag, nodeId);
    return;
}

bool (*matcher[3])(uint32_t, uint32_t) = {
    exact, matchID, matchFunction}; // used by waitPackets to match incomming packets based on match type

// Unlike pecan for Arduino, this is blocking! (everything on esp should be a seperate task, as part of the esp-idf
// design philosophy, but make sure not to have other stuff in the same task with this! Matches any received packets
// with their handler Not thread-safe (only call from one thread). The packet reference is overriden upon call. returns
// value of the matching function, or NOT_receiveD for no new messages
int16_t waitPackets(PCANListenParamsCollection* plpc) {
    twai_message_t twaiMSG;
    static CANPacket recv_pack;
    const int maxWaitTime_ms = 8000;
    esp_err_t err = twai_receive(&twaiMSG, pdMS_TO_TICKS(maxWaitTime_ms));
    if(err == ESP_ERR_TIMEOUT){
        //it seems if you get with when 2 mc connect over CAN, they can both end up acking,
        //but one of the drivers doesnt recv any messages somehow.. i dont understand.
        ESP_LOGE(TAG, "waited 8 seconds and got no CAN packets. rebooting");
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_restart();
    }
    if (err == ESP_OK) { // blocking check for messages (RTOS will schedule something else while blocked)
        if ((recv_pack.extendedID = twaiMSG.extd) == true) {
            recv_pack.id = twaiMSG.identifier & 0x1FFFFFFF; // view first 29 bits of id
        } else {
            recv_pack.id = twaiMSG.identifier & 0x7FF; // view first 11 bits of id
        }

        memset(recv_pack.data, 0, 8); // re-initialize data to all 0.
        if (twaiMSG.rtr) {            // for rtr packets, no need to look at data or data-size
            recv_pack.rtr = 1;
            recv_pack.dataSize = 0;
        } else { // not an rtr packet, copy the data_length and size
            recv_pack.rtr = 0;
            recv_pack.dataSize = twaiMSG.data_length_code;
            memcpy(recv_pack.data, twaiMSG.data, recv_pack.dataSize);
        }

        CANListenParam clp;
        
        // Then match the packet id with our params; if none matches, use default handler
        for (int16_t i = 0; i < plpc->size; i++) {
            clp = plpc->arr[i];
            if (matcher[clp.mt](recv_pack.id, clp.listen_id)) { return clp.handler(&recv_pack); }
        }
        return plpc->defaultHandler(&recv_pack);
    } 
    return NOT_RECEIVED;
}

#define MAX_CAN_TRANSMIT_ATTEMPTS 50

void sendPacket(CANPacket* p) {
    if (p->dataSize > MAX_SIZE_PACKET_DATA) {
        ESP_LOGE(TAG, "Packet Too Big");
        return;
    }
    // ESP_LOGI(TAG, "sending packet with id: %"PRId32, p->id);
    twai_message_t message = {
        // This is the struct used to create and send a CAN message. Generally speaking, only the last 3 fields should
        // ever change.
        .extd = (p->id) > 0b11111111111, // Standard vs extended format. makes message extended if id is big enough
        .rtr = p->rtr,                   // Data vs RTR frame.
        .ss = 0,                         // Whether the message is single shot (i.e., does not repeat on error)
        .self = 0,                       // Whether the message is a self reception request (loopback)
        .dlc_non_comp = 0, // DLC is less than 8  I beleive, for our purposes, this should always be 0, we want to be
                           // compliant with 8 byte data frames, and not confuse arduino guys
        .identifier = p->id,
        .data_length_code = p->dataSize};
    // arduino's will through out any messages with DLC = 0. Arbitrarily set = 1.
    if (message.rtr) {
        message.data_length_code = 1;
        p->dataSize = 0;
    }
    memcpy(message.data, p->data, p->dataSize); // copy data into msg
    esp_err_t err;
    int transmitAttemptCount = 0;
    do {
        err = twai_transmit(&message, pdMS_TO_TICKS(50));
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(
                10)); // give 10ms to let other message send, bus recover, or whatever else is going wrong.
            ESP_LOGW(TAG, "twai_transmit attempt %d failed with err=%d for can_id=%" PRIi32 " dlc=%u",
                     transmitAttemptCount + 1, (int)err, p->id, (unsigned)message.data_length_code);
        } else if (transmitAttemptCount > 0) {
            ESP_LOGI(TAG, "twai_transmit recovered after %d retries for can_id=%" PRIi32,
                     transmitAttemptCount, p->id);
        }
        transmitAttemptCount += 1;
    } while (err != ESP_OK && transmitAttemptCount < MAX_CAN_TRANSMIT_ATTEMPTS);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to transmit msg for at least 500ms. can_id=%" PRIi32 " dlc=%u err=%d",
                 p->id, (unsigned)message.data_length_code, (int)err);
        //driver should hopefully restart.. no reboot for now (likely not ideal in final code)
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_restart();
        // TODO: Perhaps add a means to uninstall and reinstall the TWAI DRIVER here.
    }
    // in current implementation, will always return ESP_OK.
    return;
}

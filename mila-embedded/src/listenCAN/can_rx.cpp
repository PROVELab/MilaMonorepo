#include <stdio.h>
#include <stdint.h>
#include "can_rx.h"
#include "../pecan/pecan.h"
#include "vtal.hpp"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "../espBase/debug_esp.h" 
#include "../pecan/pecan.h"       
#include "../programConstants.h"  



//static uint8_t seen[256];   // 2048 bits, one per standard 11-bit ID

// Prints one CSV line the first time each ID is seen


int16_t getPacket(CANPacket* p) {
    if (p->extendedID) { /* ... */ }
    uint16_t id = p->id & 0x7FF;
    /*
    
    if (seen[id >> 3] & (1 << (id & 7))) {
        return SUCCESS;                       
    }
    seen[id >> 3] |= (1 << (id & 7));     
    
    */
    
    /*
        Also this can work too..

        

        if (seen[id]){ return SUCCESS;}
        seen[id] = true;


    */    
    if (!p->rtr) {
        

        for (int i = 0; i < p->dataSize; i++) {
            printf(",%u", p->data[i]);
        }
    }
    switch (id) {
        case 1 ... 5:
            printCellVoltages(1, p->data);   // sizeof = 8
            
            break;
        case 17 ... 22:

        //case :
            printCellVoltages(2, p->data);   // sizeof = 8
            
            break;
        case 33 ... 48:
            printCellVoltages(3, p->data);   // sizeof = 8

            break;
        case 49 ... 64:
            printCellVoltages(4, p->data);   // sizeof = 8


            break;
        
        default:
            decode(p->id, p->data , p->dataSize);
        break;
    }

    printf("%u", id);
    
    printf("\n");
    return SUCCESS;
}
    

void receiveMSG(void* pvParameters) {
    PCANListenParamsCollection plpc{};
    plpc.defaultHandler = getPacket;

    for (;;) {
        
        waitPackets(&plpc);
    }

}
    

    




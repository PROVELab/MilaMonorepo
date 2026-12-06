#ifndef CAN_RX_H
#define CAN_RX_H


// Forward declaration of CANPacket if needed by the header, 
// or include the header defining it here (e.g., "../pecan/pecan.h")
//typedef struct CANPacket CANPacket; 

//  the functions you want main.c to be able to see
//int16_t getPacket(CANPacket* p);
void receiveMSG(void* pvParameters);


#endif // LIST_H

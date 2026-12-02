#ifndef POWER_DISTRIBUTION_FLIP_FLOP_H
#define POWER_DISTRIBUTION_FLIP_FLOP_H

#include <stdbool.h>
#include "driver/gpio.h"


typedef enum {
    FLIP_FLOP_SWITCH_1 = 0,
    FLIP_FLOP_SWITCH_2,
} flipFlopSwitch_t;

#define SWITCH_1_DATA_GPIO GPIO_NUM_14
#define SWITCH_1_CLK_GPIO  GPIO_NUM_26
#define SWITCH_1_FB_GPIO   GPIO_NUM_13

#define SWITCH_2_DATA_GPIO GPIO_NUM_25
#define SWITCH_2_CLK_GPIO  GPIO_NUM_32
#define SWITCH_2_FB_GPIO   GPIO_NUM_27

typedef struct switchInfo{
    gpio_num_t dataPin;
    gpio_num_t clkPin;
    gpio_num_t FBPin;
} switchInfo;

//replace with this soon, not now
// switchInfo switchLookup [2] = {
//     //Switch 1
//     {.dataPin = GPIO_NUM_14, .clkPin = GPIO_NUM_26, .FBPin = GPIO_NUM_13},

//     //Switch 2
//     {.dataPin = GPIO_NUM_25, .clkPin = GPIO_NUM_32, .FBPin = GPIO_NUM_27}
// };

/** Configure the flip-flop data/clock outputs and feedback inputs. */
bool flipFlopInit(void);

/** Clock the requested state into a flip-flop. Data and clock finish low. */
bool flipFlopSetState(flipFlopSwitch_t which, bool on);

/** Read the physical FB pin. Returns false when the switch or output pointer is invalid. */
bool flipFlopTryReadState(flipFlopSwitch_t which, bool* on);

/** Read the physical FB pin; false also represents a failed read. Prefer flipFlopTryReadState. */
bool flipFlopReadState(flipFlopSwitch_t which);

/** Invert the state currently reported by the physical FB pin. */
bool flipFlopToggle(flipFlopSwitch_t which);

#endif

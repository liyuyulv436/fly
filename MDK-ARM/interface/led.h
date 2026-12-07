#ifndef __LED_H
#define __LED_H

#include "main.h"

typedef struct
{
    GPIO_TypeDef * port;
    uint16_t GPIO_Pin;
} LED_Struct;

void led_turn_on(LED_Struct *led);
void led_turn_off(LED_Struct *led);
void led_toggle(LED_Struct *led);

#endif

#ifndef __ADC2_MONITOR_H
#define __ADC2_MONITOR_H

#include "main.h"
#include <stdint.h>

/*
 * The board uses a 10k NTC between 3.3V and the ADC node.
 * Set this to 1 if the NTC is connected between the ADC node and GND instead.
 */
#define ADC2_NTC_THERMISTOR_TO_GND 0

/* Replace with the B25/85 value from the thermistor datasheet if different. */
#define ADC2_NTC_BETA 3950.0f

typedef struct {
    uint16_t raw[5];
    float temperature_c;
    float bus_voltage;
    float phase_voltage[3];
} ADC2_MonitorData_t;

extern ADC2_MonitorData_t monitor_data;

HAL_StatusTypeDef ADC2_MonitorRead(ADC2_MonitorData_t *data);
void ADC2_MonitorDisplay(const ADC2_MonitorData_t *data);

#endif

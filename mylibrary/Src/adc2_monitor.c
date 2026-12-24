#include "adc2_monitor.h"
#include "adc.h"
#include "tft.h"
#include <math.h>
#include <stddef.h>

#define ADC2_MONITOR_CHANNEL_COUNT 5U
#define ADC2_MONITOR_OVERSAMPLING 8U
#define ADC2_MONITOR_TIMEOUT_MS 5U

#define ADC2_MONITOR_ADC_MAX_VALUE 4095.0f
#define ADC2_MONITOR_REFERENCE_VOLTAGE 3.3f

#define ADC2_MONITOR_DIVIDER_TOP_OHM 34800.0f
#define ADC2_MONITOR_DIVIDER_BOTTOM_OHM 4990.0f
#define ADC2_MONITOR_VOLTAGE_SCALE \
    ((ADC2_MONITOR_DIVIDER_TOP_OHM + ADC2_MONITOR_DIVIDER_BOTTOM_OHM) / \
     ADC2_MONITOR_DIVIDER_BOTTOM_OHM)

#define ADC2_MONITOR_NTC_NOMINAL_OHM 10000.0f
#define ADC2_MONITOR_NTC_SERIES_OHM 10000.0f
#define ADC2_MONITOR_NTC_NOMINAL_TEMP_C 25.0f
#define ADC2_MONITOR_KELVIN_OFFSET 273.15f
#define ADC2_MONITOR_TEMP_MIN_C -55.0f
#define ADC2_MONITOR_TEMP_MAX_C 150.0f

ADC2_MonitorData_t monitor_data = {0};

enum {
    ADC2_MONITOR_TEMP_CHANNEL = 0,
    ADC2_MONITOR_BUS_CHANNEL,
    ADC2_MONITOR_PHASE_A_CHANNEL,
    ADC2_MONITOR_PHASE_B_CHANNEL,
    ADC2_MONITOR_PHASE_C_CHANNEL
};

static HAL_StatusTypeDef ADC2_MonitorReadOnce(uint16_t *raw)
{
    HAL_StatusTypeDef status;
    uint32_t channel;

    status = HAL_ADC_Start(&hadc2);
    if (status != HAL_OK) {
        return status;
    }

    for (channel = 0U; channel < ADC2_MONITOR_CHANNEL_COUNT; channel++) {
        status = HAL_ADC_PollForConversion(&hadc2, ADC2_MONITOR_TIMEOUT_MS);
        if (status != HAL_OK) {
            (void)HAL_ADC_Stop(&hadc2);
            return status;
        }
        raw[channel] = (uint16_t)HAL_ADC_GetValue(&hadc2);
    }

    return HAL_ADC_Stop(&hadc2);
}

static float ADC2_MonitorRawToVoltage(uint16_t raw)
{
    return ((float)raw * ADC2_MONITOR_REFERENCE_VOLTAGE) /
           ADC2_MONITOR_ADC_MAX_VALUE;
}

static float ADC2_MonitorVoltageToTemperature(float pin_voltage)
{
    float resistance;
    float inverse_temperature;
    float temperature_c;

    if (pin_voltage <= 0.001f) {
        return ADC2_MONITOR_TEMP_MAX_C;
    }
    if (pin_voltage >= (ADC2_MONITOR_REFERENCE_VOLTAGE - 0.001f)) {
        return ADC2_MONITOR_TEMP_MIN_C;
    }

#if ADC2_NTC_THERMISTOR_TO_GND
    resistance = ADC2_MONITOR_NTC_SERIES_OHM * pin_voltage /
                 (ADC2_MONITOR_REFERENCE_VOLTAGE - pin_voltage);
#else
    resistance = ADC2_MONITOR_NTC_SERIES_OHM *
                 (ADC2_MONITOR_REFERENCE_VOLTAGE - pin_voltage) /
                 pin_voltage;
#endif

    inverse_temperature =
        (1.0f / (ADC2_MONITOR_NTC_NOMINAL_TEMP_C +
                 ADC2_MONITOR_KELVIN_OFFSET)) +
        (logf(resistance / ADC2_MONITOR_NTC_NOMINAL_OHM) / ADC2_NTC_BETA);
    temperature_c = (1.0f / inverse_temperature) -
                    ADC2_MONITOR_KELVIN_OFFSET;

    if (temperature_c < ADC2_MONITOR_TEMP_MIN_C) {
        return ADC2_MONITOR_TEMP_MIN_C;
    }
    if (temperature_c > ADC2_MONITOR_TEMP_MAX_C) {
        return ADC2_MONITOR_TEMP_MAX_C;
    }
    return temperature_c;
}

HAL_StatusTypeDef ADC2_MonitorRead(ADC2_MonitorData_t *data)
{
    uint32_t sums[ADC2_MONITOR_CHANNEL_COUNT] = {0};
    uint16_t raw[ADC2_MONITOR_CHANNEL_COUNT];
    HAL_StatusTypeDef status;
    uint32_t sample;
    uint32_t channel;
    float pin_voltage[ADC2_MONITOR_CHANNEL_COUNT];

    if (data == NULL) {
        return HAL_ERROR;
    }

    for (sample = 0U; sample < ADC2_MONITOR_OVERSAMPLING; sample++) {
        status = ADC2_MonitorReadOnce(raw);
        if (status != HAL_OK) {
            return status;
        }
        for (channel = 0U; channel < ADC2_MONITOR_CHANNEL_COUNT; channel++) {
            sums[channel] += raw[channel];
        }
    }

    for (channel = 0U; channel < ADC2_MONITOR_CHANNEL_COUNT; channel++) {
        data->raw[channel] =
            (uint16_t)((sums[channel] + (ADC2_MONITOR_OVERSAMPLING / 2U)) /
                       ADC2_MONITOR_OVERSAMPLING);
        pin_voltage[channel] = ADC2_MonitorRawToVoltage(data->raw[channel]);
    }

    data->temperature_c =
        ADC2_MonitorVoltageToTemperature(pin_voltage[ADC2_MONITOR_TEMP_CHANNEL]);
    data->bus_voltage =
        pin_voltage[ADC2_MONITOR_BUS_CHANNEL] * ADC2_MONITOR_VOLTAGE_SCALE;
    data->phase_voltage[0] =
        pin_voltage[ADC2_MONITOR_PHASE_A_CHANNEL] *
        ADC2_MONITOR_VOLTAGE_SCALE;
    data->phase_voltage[1] =
        pin_voltage[ADC2_MONITOR_PHASE_B_CHANNEL] *
        ADC2_MONITOR_VOLTAGE_SCALE;
    data->phase_voltage[2] =
        pin_voltage[ADC2_MONITOR_PHASE_C_CHANNEL] *
        ADC2_MONITOR_VOLTAGE_SCALE;

    return HAL_OK;
}

void ADC2_MonitorDisplay(const ADC2_MonitorData_t *data)
{
    const uint8_t size = 12U;
    const uint16_t label_x = 0U;
    const uint16_t value_x = 42U;
    const uint16_t unit_x = 84U;

    if (data == NULL) {
        return;
    }

    TFT_ShowString(label_x, 0U, (const uint8_t *)"TEMP:", BLACK, WHITE, size, 0);
    TFT_ShowFloatNum(value_x, 0U, data->temperature_c, 3U, 1U,
                     BLACK, WHITE, size);
    TFT_ShowString(unit_x, 0U, (const uint8_t *)"C", BLACK, WHITE, size, 0);

    TFT_ShowString(label_x, 12U, (const uint8_t *)"VBUS:", BLACK, WHITE, size, 0);
    TFT_ShowFloatNum(value_x, 12U, data->bus_voltage, 3U, 1U,
                     BLACK, WHITE, size);
    TFT_ShowString(unit_x, 12U, (const uint8_t *)"V", BLACK, WHITE, size, 0);

    TFT_ShowString(label_x, 24U, (const uint8_t *)"UA:", BLACK, WHITE, size, 0);
    TFT_ShowFloatNum(value_x, 24U, data->phase_voltage[0], 3U, 1U,
                     BLACK, WHITE, size);
    TFT_ShowString(unit_x, 24U, (const uint8_t *)"V", BLACK, WHITE, size, 0);

    TFT_ShowString(label_x, 36U, (const uint8_t *)"UB:", BLACK, WHITE, size, 0);
    TFT_ShowFloatNum(value_x, 36U, data->phase_voltage[1], 3U, 1U,
                     BLACK, WHITE, size);
    TFT_ShowString(unit_x, 36U, (const uint8_t *)"V", BLACK, WHITE, size, 0);

    TFT_ShowString(label_x, 48U, (const uint8_t *)"UC:", BLACK, WHITE, size, 0);
    TFT_ShowFloatNum(value_x, 48U, data->phase_voltage[2], 3U, 1U,
                     BLACK, WHITE, size);
    TFT_ShowString(unit_x, 48U, (const uint8_t *)"V", BLACK, WHITE, size, 0);
}

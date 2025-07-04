#ifndef IR_H
#define IR_H

#include "driver/adc.h"
#include "freertos/FreeRTOS.h"

/**
 * NOTE: CHANNEL 2 WON'T WORK WITH WIFI - UPDATE DRIVERS TO MORE RECENT ESP-IDF LIB
 */

typedef struct {
    const char       *name;          /* Tag for ESP-LOG                */
    adc_unit_t        adc_unit;      /* ADC_UNIT_1 or ADC_UNIT_2       */
    adc_channel_t     analog_ch;     /* e.g. ADC1_CHANNEL_6            */
    adc_bits_width_t  width;         /* ADC_WIDTH_BIT_12               */
    adc_atten_t       atten;         /* ADC_ATTEN_DB_11 (0-3.3 V span) */
    uint32_t          sample_ms;     /* sampling period                */
    UBaseType_t       core;          /* core the task runs on          */
    uint16_t          v_white_mv;
    uint16_t          v_black_mv;
    uint16_t curr_v_mv;
    uint8_t curr_percentage;
} ir_sensor_t;

/* Call once per sensor from main() */
void init_ir_task(const ir_sensor_t *cfg);

#endif /* IR_H */

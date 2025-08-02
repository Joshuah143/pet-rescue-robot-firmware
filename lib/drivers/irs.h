#ifndef IR_H
#define IR_H

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "hal/adc_types.h"

/**
 * NOTE: CHANNEL 2 WON'T WORK WITH WIFI - UPDATE DRIVERS TO MORE RECENT ESP-IDF LIB
 */

typedef struct {
    const char *name;        /* Tag for ESP-LOG                */
    adc_unit_t adc_unit;     /* ADC_UNIT_1 or ADC_UNIT_2       */
    adc_channel_t analog_ch; /* e.g. ADC1_CHANNEL_6            */
    adc_bitwidth_t bitwidth; /* ADC_BITWIDTH_12                */
    adc_atten_t atten;       /* ADC_ATTEN_DB_11 (0-3.3 V span) */
    uint16_t v_white_mv;
    uint16_t v_black_mv;
    uint16_t curr_v_mv;
    uint8_t curr_percentage;
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t cali_handle;
    uint16_t mag_1kHz;
    uint16_t mag_10kHz;
} ir_sensor_t;

/* Initialize the IR sensor (call once per sensor) */
void ir_sensor_init(ir_sensor_t *cfg);

/* Deinitialize the IR sensor and free resources */
void ir_sensor_deinit(ir_sensor_t *cfg);

/* update curr_v_mv and curr_percentage */
void ir_sensor_read(ir_sensor_t *cfg);

/* Get the current reading in millivolts */
uint16_t ir_sensor_get_mv(ir_sensor_t *cfg);

/* Get the current reading as a percentage (0-100) */
uint8_t ir_sensor_get_percentage(ir_sensor_t *cfg);

#endif /* IR_H */

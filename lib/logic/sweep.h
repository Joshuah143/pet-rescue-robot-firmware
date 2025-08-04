//
// Created by Joshua Himmens on 2025-07-25.
//

#ifndef SWEEP_H
#define SWEEP_H

#include "esp_err.h"
#include "irs.h"

/**
 * @brief Sweep the arm from a start angle to end angle while monitoring IR sensors for pet detection
 * 
 * This function performs a sweeping motion with the arm, monitoring two IR sensors.
 * When the second IR sensor detects a pet (low voltage reading), the arm extends
 * an additional 15 degrees and closes the claw to grab the pet.
 * 
 * @param ir1 First IR sensor handle (currently not used for detection)
 * @param ir2 Second IR sensor handle used for pet detection
 * @param start_angle Starting angle for the sweep in degrees (must be less than end_angle)
 * @param end_angle Ending angle for the sweep in degrees
 * @param arm_extension Initial arm extension in degrees (0-180)
 * @param sweep_speed Speed of sweep in degrees per iteration
 * 
 * @return ESP_OK if pet was successfully grabbed or sweep completed
 *         ESP_ERR_INVALID_ARG if parameters are invalid
 *         Other ESP_ERR_* codes on hardware errors
 */
esp_err_t sweep_for_pet(
    ir_sensor_t *ir1,
    ir_sensor_t *ir2,
    float start_base_angle,
    float end_base_angle,
    float init_shoulder_angle, // TODO; tune and make define?
    float init_elbow_angle, // TODO; tune and make define?
    float init_grabber_angle, // TODO; tune and make define?
    float extended_shoulder_angle, // TODO; tune and make define?
    float extended_elbow_angle, // TODO; tune and make define?
    float extended_grabber_angle, // TODO; tune and make define?
    float sweep_step_size,
    float detection_voltage_mv,
    float stepback
);

#endif //SWEEP_H

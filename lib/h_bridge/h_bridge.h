#ifndef H_BRIDGE_H
#define H_BRIDGE_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdint.h>

/**
 * @brief Configuration structure for a single H-bridge motor driver.
 * This structure holds the GPIO pins and LEDC channels used for controlling one motor.
 * Perfect for single motor applications like vertical lift mechanisms.
 */
typedef struct {
    gpio_num_t motor_fwd_pwm_pin;         /**< Forward direction PWM pin */
    gpio_num_t motor_rev_pwm_pin;         /**< Reverse direction PWM pin */
    ledc_channel_t motor_fwd_pwm_channel; /**< Forward direction LEDC channel */
    ledc_channel_t motor_rev_pwm_channel; /**< Reverse direction LEDC channel */
    ledc_mode_t ledc_speed_mode;
    uint32_t motor_pwm_freq;        /**< PWM frequency in Hz */
    float pwm_rise_time;            /**< H bridge PWM rise time compensation */
    ledc_timer_t ledc_timer_number; /**< LEDC timer used for PWM */
} single_h_bridge_config_t;

/**
 * @brief Configuration structure for a dual H-bridge motor driver.
 * This structure holds the GPIO pins and LEDC channels used for controlling two motors.
 * It is used to initialize the H-bridge driver with the specified parameters.
 *
 * All channels are initialized to 0% duty cycle (off) by default to the same timer and speed mode.
 */
typedef struct {
    gpio_num_t motor_a_fwd_pwm_pin;
    gpio_num_t motor_a_rev_pwm_pin;
    gpio_num_t motor_b_fwd_pwm_pin;
    gpio_num_t motor_b_rev_pwm_pin;
    ledc_channel_t motor_a_fwd_pwm_channel; /**< LEDC channels must be unique, there are 8 low and 8
                                               high speed */
    ledc_channel_t motor_a_rev_pwm_channel;
    ledc_channel_t motor_b_fwd_pwm_channel;
    ledc_channel_t motor_b_rev_pwm_channel;
    ledc_mode_t ledc_speed_mode;
    uint32_t motor_pwm_freq; // PWM frequency for motor A
    float pwm_rise_time;     // H bridge PWM rise time in seconds, offset applied to the duty cycle
    ledc_timer_t ledc_timer_number; // LEDC timer used for PWM
} dual_h_bridge_config_t;

/**
 * @brief Handle structure for a single H-bridge motor driver instance
 */
typedef struct {
    single_h_bridge_config_t config; /**< Configuration parameters */
    bool initialized;                /**< Whether this instance is initialized */
    SemaphoreHandle_t mutex;         /**< Mutex for thread-safe LEDC operations */
    float last_speed;                /**< Last commanded motor speed (-1.0 to 1.0) */
} single_h_bridge_handle_t;

/**
 * @brief Handle structure for a dual H-bridge motor driver instance
 *
 * This structure represents an "object" in C - it holds both configuration
 * and runtime state for a single H-bridge driver instance.
 */
typedef struct {
    dual_h_bridge_config_t config; /**< Configuration parameters */
    bool initialized;              /**< Whether this instance is initialized */
    SemaphoreHandle_t mutex;       /**< Mutex for thread-safe LEDC operations */
    float last_left_speed;         /**< Last commanded left motor speed (-1.0 to 1.0) */
    float last_right_speed;        /**< Last commanded right motor speed (-1.0 to 1.0) */
} h_bridge_handle_t;

/**
 * @brief Initialize a dual H-bridge motor driver
 *
 * @param handle Pointer to the H-bridge handle
 * @param config Pointer to configuration structure
 * @return esp_err_t ESP_OK on success
 */
esp_err_t h_bridge_init(h_bridge_handle_t *handle, const dual_h_bridge_config_t *config);

/**
 * @brief Set motor control parameters with differential steering
 *
 * This function controls the robot's motion using differential steering.
 * The algorithm: Left motor = speed + (direction * 0.5), Right motor = speed - (direction * 0.5)
 *
 * @param handle Pointer to the H-bridge handle
 * @param speed Forward/backward speed (-1.0 to 1.0)
 *              - Positive values: forward motion
 *              - Negative values: backward motion
 *              - 0: stopped
 * @param direction Turn direction (-2.0 to 2.0)
 *              - Negative values: turn left
 *              - Positive values: turn right
 *              - 0: straight
 * @return esp_err_t ESP_OK on success, error code on failure
 *
 * @note If your robot turns the wrong way, check the motor mapping in the implementation
 */
esp_err_t set_motor_control(h_bridge_handle_t *handle, float speed, float direction);

/**
 * @brief Cleanup and free resources for H-bridge handle
 *
 * @param handle Pointer to the H-bridge handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t h_bridge_deinit(h_bridge_handle_t *handle);

/**
 * @brief Get the last commanded motor speeds
 *
 * @param handle Pointer to the H-bridge handle
 * @param left Output pointer to receive last left motor speed
 * @param right Output pointer to receive last right motor speed
 * @return esp_err_t ESP_OK on success, error code otherwise
 */
esp_err_t h_bridge_get_last_speeds(h_bridge_handle_t *handle, float *left, float *right);

/**
 * @brief Control a single motor using the H-bridge
 *
 * This function is designed for controlling a single DC motor where only
 * motor A channels are used. Perfect for vertical lift mechanisms.
 *
 * @param handle Pointer to the H-bridge handle
 * @param speed Motor speed (-1.0 to 1.0)
 *              - Positive values: forward/up motion
 *              - Negative values: reverse/down motion
 *              - 0: stopped
 * @return esp_err_t ESP_OK on success, error code on failure
 */
esp_err_t set_single_motor_control(h_bridge_handle_t *handle, float speed);

/**
 * @brief Initialize a single H-bridge motor driver
 *
 * @param handle Pointer to the single H-bridge handle
 * @param config Pointer to configuration structure
 * @return esp_err_t ESP_OK on success
 */
esp_err_t single_h_bridge_init(
    single_h_bridge_handle_t *handle, const single_h_bridge_config_t *config);

/**
 * @brief Set motor speed for single H-bridge
 *
 * @param handle Pointer to the single H-bridge handle
 * @param speed Motor speed (-1.0 to 1.0)
 *              - Positive values: forward motion
 *              - Negative values: reverse motion
 *              - 0: stopped
 * @return esp_err_t ESP_OK on success, error code on failure
 */
esp_err_t single_h_bridge_set_speed(single_h_bridge_handle_t *handle, float speed);

/**
 * @brief Cleanup and free resources for single H-bridge handle
 *
 * @param handle Pointer to the single H-bridge handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t single_h_bridge_deinit(single_h_bridge_handle_t *handle);

#endif // H_BRIDGE_H
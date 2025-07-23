#ifndef GAME_LOGIC_H
#define GAME_LOGIC_H

/**
 * Structure to make a complete instance of a robot
 */
typedef struct {
    // Drive-train perifs
    h_bridge_handle_t drive_motors;
    dual_h_bridge_config_t drive_motors_config;

    // Line following perifs
    ir_sensor_t line_follow_1;
    ir_sensor_t line_follow_2;
    PID drive_pid;
    PID_Config drive_pid_config;

    // Arm rotation perifs
    pot_handle_t arm_pot;
    pot_config_t arm_pot_config;
    cont_servo_handle_t arm_servo;
    cont_servo_config_t arm_servo_config;
    arm_control_target_t arm_target;

    // Arm vertical movement perifs
    encoder_handle_t arm_encoder;
    encoder_config_t arm_encoder_config;
    single_h_bridge_handle_t arm_h_bridge;
    single_h_bridge_config_t arm_h_bridge_config;
    vertical_control_target_t arm_vertical_target;

    // Arm horizontal movement perifs
    mg90s_handle_t extension_servo;
    mg90s_config_t extension_servo_config;

    // Arm claw perifs
    mg90s_handle_t claw_servo;
    mg90s_config_t claw_servo_config;
    ir_sensor_t right_pet_detect;
    ir_sensor_t left_pet_detect;
} robot_t;

/**
 * Initializes robot
 */
void game_logic_init(robot_t robot) {

}

/**
 * Starts instance of the game
 */
void game_logic_start(robot_t robot);

#endif // GAME_LOGIC_H
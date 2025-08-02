# LEDC Channel and Timer Allocation

## Overview
The ESP32 has 16 LEDC channels (0-15) divided into two groups:
- **High Speed Mode**: Channels 0-7
- **Low Speed Mode**: Channels 8-15

However, in practice, channels are numbered 0-7 and you specify the speed mode separately.

## Current LEDC Channel Allocation

### Complete Robot Configuration (`complete_robot_main.c`)

| Channel | Speed Mode | Timer | Usage | GPIO | Frequency | Resolution |
|---------|------------|-------|-------|------|-----------|------------|
| 0 | HIGH | 0 | H-Bridge Motor A Forward | 22 | 1 kHz | 10-bit |
| 1 | HIGH | 0 | H-Bridge Motor A Reverse | 5 | 1 kHz | 10-bit |
| 2 | HIGH | 0 | H-Bridge Motor B Forward | 19 | 1 kHz | 10-bit |
| 3 | HIGH | 0 | H-Bridge Motor B Reverse | 4 | 1 kHz | 10-bit |
| 0 | LOW | 3 | Gripper Servo | 32 | 50 Hz | 16-bit |
| 4 | LOW | 3 | Base Servo | 14 | 50 Hz | 16-bit |
| 5 | LOW | 3 | Shoulder Servo | 7 | 50 Hz | 16-bit |
| 6 | LOW | 3 | Elbow Servo | 8 | 50 Hz | 16-bit |
| 7 | LOW | 1 | Shooter | 13 | 1 kHz | 10-bit |

## Timer Allocation Summary

| Timer | Speed Mode | Usage | Frequency | Resolution |
|-------|------------|-------|-----------|------------|
| 0 | HIGH | H-Bridge Motors | 1 kHz | 10-bit |
| 1 | LOW | Shooter + Servos (grabbing_arm) | 1 kHz / 50 Hz | 10-bit / 16-bit |
| 2 | HIGH | Claw H-Bridge (grabbing_arm) | 1 kHz | 10-bit |
| 3 | LOW | Arm Servos (complete_robot) | 50 Hz | 16-bit |

## Channel Usage Summary

### High Speed Mode (Channels 0-7)
- **Channels 0-3**: Always used for main drive H-Bridge motors
- **Channels 4-7**: Available or used for additional motors

### Low Speed Mode (Channels 0-7)
- **Channels 0-7**: Used for servos and PWM outputs like the shooter

## Notes

1. **Channel Conflicts**: The same channel number can be used in both HIGH and LOW speed modes as they are separate groups.

2. **Timer Sharing**: Multiple channels can share the same timer if they require the same frequency and resolution.

3. **Servo Requirements**: Servos typically use 50 Hz PWM with 16-bit resolution for precise control.

4. **Motor Requirements**: DC motors through H-bridges typically use 1-20 kHz PWM with 10-bit resolution.

5. **Shooter**: Uses PWM control similar to motors but in LOW speed mode.

## Recommendations

1. Keep H-Bridge motors on HIGH speed mode channels 0-3 with Timer 0
2. Keep servos on LOW speed mode with appropriate timers
3. Document any changes to channel allocations
4. Avoid using the same timer for different frequencies
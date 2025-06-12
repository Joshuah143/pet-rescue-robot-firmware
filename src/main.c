#if defined(THROWING_ARM)
#include "throwing_arm/throwing_arm_main.h"
#elif defined(DRIVE_TRAIN)
#include "drive_train/drive_train_main.h"
#elif defined(GRABBING_ARM)
#include "grabbing_arm/grabbing_arm_main.h"
#elif defined(COMPLETE_ROBOT)
#include "complete_robot/complete_robot_main.h"
#else
#error "Please use a defined PIO environment."
#endif

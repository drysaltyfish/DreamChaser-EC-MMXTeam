#include "motion/arm.h"

#include <stddef.h>

void Arm_Init(ArmState* arm, const ArmConfig* config) {
    if (arm == NULL) {
        return;
    }
    *arm = (ArmState){0};
    if (config != NULL) {
        arm->config = *config;
    }
}

void Arm_Enable(ArmState* arm) {
    if (arm != NULL) {
        arm->enabled = true;
    }
}

void Arm_Disable(ArmState* arm) {
    if (arm != NULL) {
        arm->enabled = false;
    }
}

bool Arm_SetAngles(ArmState* arm, const int16_t* angles) {
    if (arm == NULL || angles == NULL) {
        return false;
    }

    bool clamped = false;
    for (uint32_t i = 0u; i < ARM_JOINT_COUNT; i++) {
        int16_t value = angles[i];
        if (value < arm->config.min[i]) {
            value = arm->config.min[i];
            clamped = true;
        } else if (value > arm->config.max[i]) {
            value = arm->config.max[i];
            clamped = true;
        }
        arm->angle[i] = value;
    }

    arm->commanded = true;
    return clamped;
}

void Arm_GetAngles(const ArmState* arm, int16_t* angles) {
    if (arm == NULL || angles == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < ARM_JOINT_COUNT; i++) {
        angles[i] = arm->angle[i];
    }
}

bool Arm_IsCommanded(const ArmState* arm) {
    return arm != NULL && arm->commanded;
}

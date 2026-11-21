#ifndef ARM_H
#define ARM_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol/protocol_defs.h"

/* Pure model: no FreeRTOS, no HAL, no app/ headers. The composition root that
 * locks, ticks the model and drives the hardware port is app/motion_runtime.c.
 */

/** One entry per physical joint, in proto_arm_joint_t order. */
#define ARM_JOINT_COUNT ((uint32_t)PROTO_ARM_JOINT_COUNT)

typedef struct {
    int16_t min[ARM_JOINT_COUNT];
    int16_t max[ARM_JOINT_COUNT];
} ArmConfig;

/**
 * Five-joint arm model in 0.01 degree units.
 *
 * There is no feedback and no interpolation: the servo runs its own position
 * loop, so the last commanded angle *is* the equivalent position and the model
 * reports it back verbatim. `commanded` stays false until the first accepted
 * command, which lets the status frame tell the host that the five zeros are a
 * reset value rather than a reached pose.
 *
 * `enabled` only gates the hardware write. Disabling freezes the arm where it
 * stands - the channel keeps its last compare value and the servo keeps
 * holding - and does not clear any angle, so leaving arm mode and entering it
 * again resumes from the same pose.
 */
typedef struct {
    ArmConfig config;
    int16_t angle[ARM_JOINT_COUNT];
    bool commanded;
    bool enabled;
} ArmState;

void Arm_Init(ArmState* arm, const ArmConfig* config);

/** Allows hardware writes for the current angles. */
void Arm_Enable(ArmState* arm);

/** Stops writing the channels; the angles are kept. */
void Arm_Disable(ArmState* arm);

/**
 * Stores five absolute angles, clamping each to its joint limit.
 * Returns true when at least one joint had to be clamped.
 */
bool Arm_SetAngles(ArmState* arm, const int16_t* angles);

void Arm_GetAngles(const ArmState* arm, int16_t* angles);

/** True once a command has been accepted; false means the angles are reset values. */
bool Arm_IsCommanded(const ArmState* arm);

#endif /* ARM_H */

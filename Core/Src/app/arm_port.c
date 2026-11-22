#include "app/arm_port.h"

#include <stddef.h>

#include "driver/servo.h"

/* The binding: which servo bank id carries which arm joint.
 *
 * Reordering the physical arm or swapping two channels is this table only; the
 * model only knows joint indices in proto_arm_joint_t order. The five arm rows
 * are bound to TIM5 CH1..CH3 and TIM12 CH1/CH2; if that changes, this table and
 * the row order must be changed together. */
static const servo_id_t s_joint_servo[ARM_JOINT_COUNT] = {
    [PROTO_ARM_JOINT_YAW] = SERVO_ARM_YAW,
    [PROTO_ARM_JOINT_1] = SERVO_ARM_JOINT_1,
    [PROTO_ARM_JOINT_2] = SERVO_ARM_JOINT_2,
    [PROTO_ARM_JOINT_3] = SERVO_ARM_JOINT_3,
    [PROTO_ARM_JOINT_GRIPPER] = SERVO_ARM_GRIPPER,
};

void ArmPort_Write(const int16_t angles[ARM_JOINT_COUNT]) {
    if (angles == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < ARM_JOINT_COUNT; i++) {
        Servo_SetAngle(s_joint_servo[i], angles[i]);
    }
}

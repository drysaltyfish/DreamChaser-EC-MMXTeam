#ifndef MOTION_RUNTIME_H
#define MOTION_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "motion/arm.h"
#include "motion/chassis.h"
#include "motion/gimbal.h"
#include "motion/motion_arbiter.h"
#include "protocol/protocol_defs.h"
#include "protocol/protocol_messages.h"

/*
 * Composition root of the motion subsystem.
 *
 * The models under motion/ are pure: no FreeRTOS, no HAL, no app/ headers.
 * Everything that is not pure lives here - the mutex that serialises the
 * command, gimbal, chassis and telemetry tasks, the 20 ms tick fan-out, the
 * writes into the actuator ports, and the protocol-shaped status snapshot.
 *
 * The dependency direction is therefore one-way: app/ knows motion/, motion/
 * knows protocol/, and motion/ never reaches back into app/.
 */

typedef enum {
    MOTION_RESULT_ACCEPTED = 0,
    MOTION_RESULT_DUPLICATE,
    MOTION_RESULT_BUSY,
    MOTION_RESULT_SEQ_LOST,
    MOTION_RESULT_DENIED
} motion_result_t;

/**
 * Verdict of one motion command, together with everything the caller needs to
 * answer it: the cached acknowledgement flags, the sequence a resend should
 * use, and the current owner. One call decides, the caller only formats.
 */
typedef struct {
    motion_result_t result;
    uint8_t ack_flags;
    uint8_t expected_seq;
    uint8_t owner;
    uint8_t motion_state;
} MotionOutcome;

/**
 * Verdict of one SET_MODE request.
 *
 * owner travels with the verdict so a NACK_BUSY reply needs no second status
 * snapshot.
 */
typedef struct {
    arbiter_mode_t result;
    uint8_t owner;
} MotionModeOutcome;

/** Consistent snapshot of both actuators for the status encoders. */
typedef struct {
    uint8_t gimbal_state;
    uint8_t owner;
    uint8_t motion_state;
    int16_t pan;
    int16_t tilt;
    uint8_t arm_state;
    bool arm_commanded;
    int16_t arm_angle[PROTO_ARM_JOINT_COUNT];
    int16_t velocity_x;
    int16_t velocity_y;
    int16_t omega;
    uint16_t error_count;
    uint8_t flags;
} MotionStatus;

void MotionRuntime_Init(uint32_t now);

void MotionRuntime_NoteHeartbeat(proto_link_t link, uint32_t now);

/** Returns a bit mask of links that just timed out, one bit per proto_link_t. */
uint32_t MotionRuntime_PollHeartbeats(uint32_t now);

MotionOutcome MotionRuntime_SetTarget(uint8_t seq, int16_t pan, int16_t tilt, uint32_t now);
MotionOutcome MotionRuntime_SetDelta(uint8_t seq, int16_t delta_pan, int16_t delta_tilt, uint32_t now);
MotionOutcome MotionRuntime_SetPath(uint8_t seq, const GimbalPoint* points, uint8_t count, uint32_t now);
MotionOutcome MotionRuntime_SetVelocity(uint8_t seq, int16_t vx, int16_t vy, int16_t omega, uint32_t now);

/**
 * Absolute angles for the five arm joints, in proto_arm_joint_t order.
 *
 * Refused with DENIED unless the arm mode is active; refused with BUSY while
 * another actuator owns the motion resource. Accepted angles are clamped to the
 * per-joint limits and reported through ACK_CLAMPED.
 */
MotionOutcome MotionRuntime_SetArmAngles(uint8_t seq, const int16_t* angles, uint32_t now);

MotionModeOutcome MotionRuntime_SetMode(proto_link_t link, uint8_t mode, uint32_t now);
void MotionRuntime_EmergencyStop(void);
bool MotionRuntime_IsEmergency(void);

/** Counts one protocol or communication fault for STATUS.err_count. */
void MotionRuntime_NoteError(void);

void MotionRuntime_TickGimbal(uint32_t now);
void MotionRuntime_TickArm(uint32_t now);
void MotionRuntime_TickChassis(uint32_t now);

void MotionRuntime_GetStatus(MotionStatus* status, uint32_t now);

#endif /* MOTION_RUNTIME_H */

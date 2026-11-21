#include "app/motion_runtime.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "semphr.h"

#include "app/app_config.h"
#include "app/arm_port.h"
#include "app/chassis_port.h"
#include "app/gimbal_port.h"

typedef struct {
    MotionArbiter arbiter;
    GimbalState gimbal;
    ArmState arm;
    ChassisState chassis;
    bool emergency_decelerating;
} MotionRuntime;

static MotionRuntime s_runtime;
static SemaphoreHandle_t s_mutex;
static StaticSemaphore_t s_mutex_control;

static void MotionRuntime_Lock(void) {
    (void)xSemaphoreTake(s_mutex, portMAX_DELAY);
}

static void MotionRuntime_Unlock(void) {
    (void)xSemaphoreGive(s_mutex);
}

/* Builds the reply context from one actuator's channel: the cached flags, the
 * sequence a resend should use, and the current owner. */
static MotionOutcome MakeOutcome(motion_result_t result, const ArbiterChannel* channel,
                                 const MotionArbiter* arbiter) {
    return (MotionOutcome){
        .result = result,
        .ack_flags = channel->ack_flags,
        .expected_seq = (uint8_t)(channel->seq + 1u),
        .owner = (uint8_t)arbiter->owner,
        .motion_state = (uint8_t)arbiter->motion_state,
    };
}

static motion_result_t ConvertAdmit(arbiter_admit_t result) {
    switch (result) {
    case ARBITER_ADMIT_OK:
        return MOTION_RESULT_ACCEPTED;
    case ARBITER_ADMIT_DUPLICATE:
        return MOTION_RESULT_DUPLICATE;
    case ARBITER_ADMIT_BUSY:
        return MOTION_RESULT_BUSY;
    case ARBITER_ADMIT_SEQ_LOST:
        return MOTION_RESULT_SEQ_LOST;
    default:
        return MOTION_RESULT_DENIED;
    }
}

/* Claims the gimbal sequence for one position command. On acceptance the
 * arbiter has taken gimbal ownership, so the servos come out of release before
 * the caller writes the first target.
 *
 * A rejected command leaves the arbiter untouched, so its cached flags, owner
 * and sequence are exactly what the caller must echo back. */
static MotionOutcome BeginPositionCommand(uint8_t seq, uint32_t now) {
    arbiter_admit_t admit = Arbiter_AdmitGimbalMotion(&s_runtime.arbiter, seq, now);
    MotionOutcome outcome = MakeOutcome(ConvertAdmit(admit), &s_runtime.arbiter.channel[ARBITER_ACTUATOR_GIMBAL],
                                        &s_runtime.arbiter);

    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        Gimbal_Enable(&s_runtime.gimbal);
    }
    return outcome;
}

/* Turns an accepted command into the flags of its acknowledgement. The cache
 * exists so a repeated sequence repeats the same answer without re-executing. */
static MotionOutcome FinishPositionCommand(MotionOutcome outcome, bool clamped, bool report_at_target) {
    uint8_t flags = PROTO_ACK_ACCEPTED;
    if (clamped) {
        flags |= PROTO_ACK_CLAMPED;
    }
    if (report_at_target && Gimbal_AtTarget(&s_runtime.gimbal)) {
        flags |= PROTO_ACK_AT_TARGET;
    }

    Arbiter_SetAckFlags(&s_runtime.arbiter, ARBITER_ACTUATOR_GIMBAL, flags);
    outcome.ack_flags = flags;
    return outcome;
}

void MotionRuntime_Init(uint32_t now) {
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_control);

    const GimbalConfig gimbal_config = {
        .pan_min = APP_GIMBAL_PAN_MIN,
        .pan_max = APP_GIMBAL_PAN_MAX,
        .tilt_min = APP_GIMBAL_TILT_MIN,
        .tilt_max = APP_GIMBAL_TILT_MAX,
        .max_speed_lsb_per_s = APP_GIMBAL_MAX_SPEED_LSB_PER_S,
        .arrival_tolerance_lsb = APP_GIMBAL_ARRIVAL_TOLERANCE_LSB,
        .max_delta_lsb = PROTO_DELTA_LIMIT,
    };
    const ArmConfig arm_config = {
        .min = {APP_ARM_YAW_MIN, APP_ARM_JOINT_1_MIN, APP_ARM_JOINT_2_MIN, APP_ARM_JOINT_3_MIN,
                APP_ARM_GRIPPER_MIN},
        .max = {APP_ARM_YAW_MAX, APP_ARM_JOINT_1_MAX, APP_ARM_JOINT_2_MAX, APP_ARM_JOINT_3_MAX,
                APP_ARM_GRIPPER_MAX},
    };
    const ChassisConfig chassis_config = {
        .accel_per_s = APP_CHASSIS_ACCEL_PER_S,
        .decel_per_s = APP_CHASSIS_DECEL_PER_S,
        .emergency_decel_per_s = APP_CHASSIS_ESTOP_DECEL_PER_S,
        .deadzone = APP_CHASSIS_DEADZONE,
    };
    const ArbiterConfig arbiter_config = {
        .velocity_timeout_ms = APP_VELOCITY_TIMEOUT_MS,
        .heartbeat_timeout_ms = APP_HEARTBEAT_TIMEOUT_MS,
    };

    Gimbal_Init(&s_runtime.gimbal, &gimbal_config);
    Arm_Init(&s_runtime.arm, &arm_config);
    Chassis_Init(&s_runtime.chassis, &chassis_config);
    Arbiter_Init(&s_runtime.arbiter, &arbiter_config, now);
    s_runtime.emergency_decelerating = false;
}

void MotionRuntime_NoteHeartbeat(proto_link_t link, uint32_t now) {
    MotionRuntime_Lock();
    Arbiter_NoteHeartbeat(&s_runtime.arbiter, link, now);
    MotionRuntime_Unlock();
}

uint32_t MotionRuntime_PollHeartbeats(uint32_t now) {
    MotionRuntime_Lock();
    uint32_t faulted_links = Arbiter_PollHeartbeats(&s_runtime.arbiter, now);

    if ((faulted_links & (1u << PROTO_LINK_PI)) != 0u) {
        /* Losing the Pi stops the gimbal where it stands. It is not released:
         * a dropped camera head is a worse outcome than a frozen one. */
        Gimbal_Disable(&s_runtime.gimbal);
        Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
    }
    if ((faulted_links & (1u << PROTO_LINK_BT)) != 0u) {
        Chassis_EmergencyStop(&s_runtime.chassis);
        s_runtime.emergency_decelerating = true;
        /* The operator's link is gone: freeze the arm where it stands. The
         * channels keep their last pulse, so the pose survives the outage. */
        Arm_Disable(&s_runtime.arm);
    }
    MotionRuntime_Unlock();

    return faulted_links;
}

MotionOutcome MotionRuntime_SetTarget(uint8_t seq, int16_t pan, int16_t tilt, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        outcome = FinishPositionCommand(outcome, Gimbal_SetTarget(&s_runtime.gimbal, pan, tilt), true);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetDelta(uint8_t seq, int16_t delta_pan, int16_t delta_tilt, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        outcome = FinishPositionCommand(outcome, Gimbal_AddDelta(&s_runtime.gimbal, delta_pan, delta_tilt), true);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetPath(uint8_t seq, const GimbalPoint* points, uint8_t count, uint32_t now) {
    MotionRuntime_Lock();
    MotionOutcome outcome = BeginPositionCommand(seq, now);
    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        /* A path activates immediately, so it is never already arrived. */
        outcome = FinishPositionCommand(outcome, Gimbal_SetPath(&s_runtime.gimbal, points, count), false);
    }
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetVelocity(uint8_t seq, int16_t vx, int16_t vy, int16_t omega, uint32_t now) {
    bool zero = (vx == 0) && (vy == 0) && (omega == 0);

    MotionRuntime_Lock();
    arbiter_admit_t admit = Arbiter_AdmitVelocity(&s_runtime.arbiter, seq, zero, now);
    MotionOutcome outcome = MakeOutcome(ConvertAdmit(admit), &s_runtime.arbiter.channel[ARBITER_ACTUATOR_CHASSIS],
                                        &s_runtime.arbiter);

    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        if (zero) {
            Chassis_Stop(&s_runtime.chassis);
            outcome.ack_flags = PROTO_ACK_MOTION_ACCEPTED | PROTO_ACK_MOTION_STOPPED;
        } else {
            /* A new moving command supersedes any emergency ramp that is still
             * running after SET_MODE(0). Without this, the next chassis tick
             * would call Chassis_EmergencyStop and silently discard the
             * accepted command. A zero command keeps the stronger ramp. */
            s_runtime.emergency_decelerating = false;
            Chassis_SetCommand(&s_runtime.chassis, vx, vy, omega);
            bool clamped = (vx < -1000) || (vx > 1000) || (vy < -1000) || (vy > 1000) ||
                           (omega < -1000) || (omega > 1000);
            outcome.ack_flags = PROTO_ACK_MOTION_ACCEPTED;
            if (clamped) {
                outcome.ack_flags |= PROTO_ACK_MOTION_CLAMPED;
            }
        }
        Arbiter_SetAckFlags(&s_runtime.arbiter, ARBITER_ACTUATOR_CHASSIS, outcome.ack_flags);
    }

    outcome.motion_state = (uint8_t)s_runtime.arbiter.motion_state;
    MotionRuntime_Unlock();
    return outcome;
}

MotionOutcome MotionRuntime_SetArmAngles(uint8_t seq, const int16_t* angles, uint32_t now) {
    MotionRuntime_Lock();

    arbiter_admit_t admit = Arbiter_AdmitArmAngles(&s_runtime.arbiter, seq, now);
    MotionOutcome outcome = MakeOutcome(ConvertAdmit(admit),
                                        &s_runtime.arbiter.channel[ARBITER_ACTUATOR_ARM],
                                        &s_runtime.arbiter);

    if (outcome.result == MOTION_RESULT_ACCEPTED) {
        /* The arm has no interpolation and no arrival detection: the servo runs
         * its own position loop, so the accepted angle is the equivalent
         * position and is reported back verbatim by ARM_STATUS. */
        uint8_t flags = PROTO_ACK_ACCEPTED;
        if (Arm_SetAngles(&s_runtime.arm, angles)) {
            flags |= PROTO_ACK_CLAMPED;
        }
        Arbiter_SetAckFlags(&s_runtime.arbiter, ARBITER_ACTUATOR_ARM, flags);
        outcome.ack_flags = flags;
    }

    MotionRuntime_Unlock();
    return outcome;
}

MotionModeOutcome MotionRuntime_SetMode(proto_link_t link, uint8_t mode, uint32_t now) {
    MotionRuntime_Lock();
    bool was_emergency = s_runtime.arbiter.estop_latched;
    arbiter_mode_t result = Arbiter_SetMode(&s_runtime.arbiter, link, mode, now);

    if (result == ARBITER_MODE_OK) {
        if (mode == PROTO_MODE_GIMBAL_TRACKING) {
            Gimbal_Enable(&s_runtime.gimbal);
        } else if (mode == PROTO_MODE_ARM) {
            /* Entry enables writes; the first tick re-asserts whatever angles
             * the model already holds (the last commanded pose, not zero). */
            Arm_Enable(&s_runtime.arm);
        } else if (link == PROTO_LINK_PI || was_emergency) {
            /* A Pi release, or any release of the global emergency stop, stops
             * the gimbal where it stands. A Bluetooth-only release must not
             * disturb a gimbal that the Pi is tracking. Nothing is released:
             * the servo keeps its last pulse and holds the axis. */
            Gimbal_Disable(&s_runtime.gimbal);
            Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
        }

        /* A BT release frees the chassis and the arm; a Pi release must not
         * touch an arm the other operator is holding. */
        if (mode != PROTO_MODE_ARM && (link == PROTO_LINK_BT || was_emergency)) {
            Arm_Disable(&s_runtime.arm);
        }
    }

    MotionModeOutcome outcome = {.result = result, .owner = (uint8_t)s_runtime.arbiter.owner};
    MotionRuntime_Unlock();
    return outcome;
}

void MotionRuntime_EmergencyStop(void) {
    MotionRuntime_Lock();
    Arbiter_EmergencyStop(&s_runtime.arbiter);

    /* Emergency stop pauses motion, it does not reset it. The chassis ramps to
     * zero while the gimbal (and later the arm) freeze where they stand: the
     * model stops tracking, and because nothing is released the servo keeps its
     * last pulse and holds the axis up. */
    Gimbal_Disable(&s_runtime.gimbal);
    Arm_Disable(&s_runtime.arm);

    Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, true);
    Chassis_EmergencyStop(&s_runtime.chassis);
    s_runtime.emergency_decelerating = true;
    MotionRuntime_Unlock();
}

bool MotionRuntime_IsEmergency(void) {
    MotionRuntime_Lock();
    bool emergency = s_runtime.arbiter.estop_latched;
    MotionRuntime_Unlock();
    return emergency;
}

void MotionRuntime_NoteError(void) {
    MotionRuntime_Lock();
    if (s_runtime.arbiter.error_count < UINT16_MAX) {
        s_runtime.arbiter.error_count++;
    }
    MotionRuntime_Unlock();
}

void MotionRuntime_TickGimbal(uint32_t now) {
    (void)now;

    MotionRuntime_Lock();
    Gimbal_Step(&s_runtime.gimbal, APP_CONTROL_PERIOD_MS);
    bool at_target = Gimbal_AtTarget(&s_runtime.gimbal);
    Arbiter_SetFeedback(&s_runtime.arbiter, s_runtime.arbiter.chassis_stopped, at_target);

    int16_t pan = 0;
    int16_t tilt = 0;
    Gimbal_GetActual(&s_runtime.gimbal, &pan, &tilt);

    /* Keep the state update and the port write atomic with respect to an
     * emergency stop from a higher priority task. A disabled gimbal writes
     * nothing: the channel stays on its last compare value and the servo keeps
     * holding, which is the whole point of never releasing. */
    if (s_runtime.gimbal.enabled) {
        GimbalPort_Write(pan, tilt);
    }
    MotionRuntime_Unlock();
}

void MotionRuntime_TickArm(uint32_t now) {
    (void)now;

    MotionRuntime_Lock();

    /* Writing the retained angles is the whole control law: there is no ramp
     * and no target to converge to. A disabled or never-commanded arm writes
     * nothing, so arming never yanks the mechanism to the model's reset value. */
    if (s_runtime.arm.enabled && s_runtime.arm.commanded) {
        int16_t angles[PROTO_ARM_JOINT_COUNT];
        Arm_GetAngles(&s_runtime.arm, angles);
        ArmPort_Write(angles);
    }
    MotionRuntime_Unlock();
}

void MotionRuntime_TickChassis(uint32_t now) {
    MotionRuntime_Lock();

    Arbiter_PollTimeouts(&s_runtime.arbiter, now);

    bool emergency = s_runtime.arbiter.estop_latched || s_runtime.emergency_decelerating;
    if (emergency) {
        Chassis_EmergencyStop(&s_runtime.chassis);
    } else if (s_runtime.arbiter.motion_state == PROTO_MOTION_TIMEOUT_DECEL) {
        /* A lost velocity stream decelerates with the normal profile. */
        Chassis_Stop(&s_runtime.chassis);
    }

    Chassis_Step(&s_runtime.chassis, APP_CONTROL_PERIOD_MS);

    bool stopped = Chassis_IsStopped(&s_runtime.chassis);
    if (stopped) {
        s_runtime.emergency_decelerating = false;
    }

    Arbiter_SetFeedback(&s_runtime.arbiter, stopped, s_runtime.arbiter.gimbal_at_target);
    Arbiter_PollTimeouts(&s_runtime.arbiter, now);

    float vx = 0.0f;
    float vy = 0.0f;
    float omega = 0.0f;
    Chassis_GetOutput(&s_runtime.chassis, &vx, &vy, &omega);
    ChassisPort_Apply(vx, vy, omega);
    MotionRuntime_Unlock();
}

static int16_t UnitToMilli(float value) {
    float scaled = value * 1000.0f;
    if (scaled >= 32767.0f) {
        return INT16_MAX;
    }
    if (scaled <= -32768.0f) {
        return INT16_MIN;
    }
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

void MotionRuntime_GetStatus(MotionStatus* status, uint32_t now) {
    if (status == NULL) {
        return;
    }

    MotionRuntime_Lock();

    int16_t pan = 0;
    int16_t tilt = 0;
    Gimbal_GetActual(&s_runtime.gimbal, &pan, &tilt);

    int16_t arm_angle[PROTO_ARM_JOINT_COUNT];
    Arm_GetAngles(&s_runtime.arm, arm_angle);
    bool arm_commanded = Arm_IsCommanded(&s_runtime.arm);

    float vx = 0.0f;
    float vy = 0.0f;
    float omega = 0.0f;
    Chassis_GetOutput(&s_runtime.chassis, &vx, &vy, &omega);

    uint8_t flags = 0u;
    if (s_runtime.arbiter.estop_latched) {
        flags |= PROTO_STATUS_EMERGENCY;
    }
    if (Arbiter_LinkHeartbeatOk(&s_runtime.arbiter, PROTO_LINK_PI, now)) {
        flags |= PROTO_STATUS_PI_HEARTBEAT_OK;
    }
    if (Arbiter_LinkHeartbeatOk(&s_runtime.arbiter, PROTO_LINK_BT, now)) {
        flags |= PROTO_STATUS_BT_HEARTBEAT_OK;
    }
    if (Arbiter_LinkFaulted(&s_runtime.arbiter, PROTO_LINK_PI)) {
        flags |= PROTO_STATUS_PI_LINK_LOST;
    }
    if (Arbiter_LinkFaulted(&s_runtime.arbiter, PROTO_LINK_BT)) {
        flags |= PROTO_STATUS_BT_LINK_LOST;
    }
    if (s_runtime.arbiter.chassis_stopped) {
        flags |= PROTO_STATUS_CHASSIS_STOPPED;
    }

    status->gimbal_state = (uint8_t)s_runtime.arbiter.gimbal_state;
    status->owner = (uint8_t)s_runtime.arbiter.owner;
    status->motion_state = (uint8_t)s_runtime.arbiter.motion_state;
    status->pan = pan;
    status->tilt = tilt;
    status->arm_state = (uint8_t)s_runtime.arbiter.arm_state;
    status->arm_commanded = arm_commanded;
    for (uint32_t i = 0u; i < (uint32_t)PROTO_ARM_JOINT_COUNT; i++) {
        status->arm_angle[i] = arm_angle[i];
    }
    status->velocity_x = UnitToMilli(vx);
    status->velocity_y = UnitToMilli(vy);
    status->omega = UnitToMilli(omega);
    status->error_count = s_runtime.arbiter.error_count;
    status->flags = flags;

    MotionRuntime_Unlock();
}

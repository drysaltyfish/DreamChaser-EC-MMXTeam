#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "main.h"

/*
 * Physical links. The Raspberry Pi owns the gimbal commands; the HC-05
 * Bluetooth bridge owns the chassis commands.
 *
 * To move a link to another UART, change its extern declaration and the
 * matching APP_*_UART macro below. The DMA stream, GPIO and NVIC setup belong
 * to CubeMX (Fusai.ioc); nothing else in the application names a UART.
 */
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart5;

#define APP_PI_UART (&huart3)
#define APP_BT_UART (&huart5)

/* RX DMA buffer and software ring. The ring size must be a power of two. */
#define APP_LINK_DMA_RX_SIZE 512u
#define APP_LINK_RX_RING_SIZE 1024u

#if (APP_LINK_RX_RING_SIZE & (APP_LINK_RX_RING_SIZE - 1u)) != 0u
#error "APP_LINK_RX_RING_SIZE must be a power of two"
#endif

#define APP_LINK_TX_TIMEOUT_MS 100u

/* Task priorities (FreeRTOS numbering: larger runs first). */
#define APP_TASK_PRIORITY_LINK 5u
#define APP_TASK_PRIORITY_COMMAND 4u
#define APP_TASK_PRIORITY_POSE 3u
#define APP_TASK_PRIORITY_CHASSIS 3u
#define APP_TASK_PRIORITY_TX 2u
#define APP_TASK_PRIORITY_TELEMETRY 1u

/* Task stacks, in words (4 bytes each). */
#define APP_TASK_STACK_LINK 512u
#define APP_TASK_STACK_COMMAND 512u
#define APP_TASK_STACK_POSE 256u
#define APP_TASK_STACK_CHASSIS 256u
#define APP_TASK_STACK_TX 512u
#define APP_TASK_STACK_TELEMETRY 384u

/* Queue depths. */
#define APP_COMMAND_QUEUE_DEPTH 8u
#define APP_TX_QUEUE_DEPTH 8u

/* Control loop period and protocol timeouts. */
#define APP_CONTROL_PERIOD_MS 20u
#define APP_VELOCITY_TIMEOUT_MS 300u
#define APP_HEARTBEAT_TIMEOUT_MS 500u
#define APP_TELEMETRY_PERIOD_MS 1000u
#define APP_CHASSIS_TELEMETRY_PERIOD_MS 100u
#define APP_MOTOR_TELEMETRY_PERIOD_MS 100u
#define APP_LINK_POLL_MS 10u
#define APP_COMMAND_WAIT_MS 100u

/* Servo pulse windows: the widest pulse each linkage may be driven with before
 * it runs into the frame. This is the mechanical hard stop, written in the unit
 * the linkage was measured in; driver/servo.c clamps every write to it, so
 * neither an angle command nor a bench pulse can push past it.
 *
 * The servo itself strokes 500..2500 us (driver/servo.h). A window narrower
 * than that only takes away the end the linkage cannot use - it does not
 * rescale the angle scale, the axis simply stops short of the servo's own
 * travel. Only yaw is restricted today: the camera head hits the frame above
 * 2100 us. */
#define APP_SERVO_YAW_PULSE_MIN_US 500u
#define APP_SERVO_YAW_PULSE_MAX_US 2100u
#define APP_SERVO_PITCH_PULSE_MIN_US 500u
#define APP_SERVO_PITCH_PULSE_MAX_US 2500u

/* The arm's five channels are not wired yet: every row below is a placeholder
 * and driver/servo.c skips a row whose htim is NULL. Fill in the measured
 * window when the linkage exists; the protocol and the model already use it. */
#define APP_SERVO_ARM_YAW_PULSE_MIN_US 500u
#define APP_SERVO_ARM_YAW_PULSE_MAX_US 2500u
#define APP_SERVO_ARM_JOINT_1_PULSE_MIN_US 500u
#define APP_SERVO_ARM_JOINT_1_PULSE_MAX_US 2500u
#define APP_SERVO_ARM_JOINT_2_PULSE_MIN_US 500u
#define APP_SERVO_ARM_JOINT_2_PULSE_MAX_US 2500u
#define APP_SERVO_ARM_JOINT_3_PULSE_MIN_US 500u
#define APP_SERVO_ARM_JOINT_3_PULSE_MAX_US 2500u
#define APP_SERVO_ARM_GRIPPER_PULSE_MIN_US 500u
#define APP_SERVO_ARM_GRIPPER_PULSE_MAX_US 2500u

/* Gimbal model: 0.01 degree units.
 *
 * The pan limit is what the yaw window allows, not what the servo allows:
 * 2000 us over 180 deg puts 2100 us at +54 deg. Keeping the model inside the
 * window means STATUS reports a pan the head can actually reach, and an
 * overshooting command comes back with ACK_CLAMPED instead of being silently
 * cut by the pulse clamp. Tilt still uses the whole 500..2500 us stroke. */
#define APP_GIMBAL_PAN_MIN (-9000)
#define APP_GIMBAL_PAN_MAX (5400)
#define APP_GIMBAL_TILT_MIN (0)
#define APP_GIMBAL_TILT_MAX (9000)
#define APP_GIMBAL_MAX_SPEED_LSB_PER_S 9000u
#define APP_GIMBAL_ARRIVAL_TOLERANCE_LSB 10

/* Chassis ramp, in normalized units per second. */
#define APP_CHASSIS_ACCEL_PER_S 2.5f
#define APP_CHASSIS_DECEL_PER_S 3.5f
#define APP_CHASSIS_ESTOP_DECEL_PER_S 8.0f
/* Arm joint limits in 0.01 degree units, in proto_arm_joint_t order.
 *
 * These are placeholders until the mechanism is measured: the arm has no
 * feedback, so a per-joint limit is the only thing that keeps a command inside
 * a sane range. Clamping is reported with ACK_CLAMPED, never silently. */
#define APP_ARM_YAW_MIN (-9000)
#define APP_ARM_YAW_MAX (9000)
#define APP_ARM_JOINT_1_MIN (-9000)
#define APP_ARM_JOINT_1_MAX (9000)
#define APP_ARM_JOINT_2_MIN (-9000)
#define APP_ARM_JOINT_2_MAX (9000)
#define APP_ARM_JOINT_3_MIN (-9000)
#define APP_ARM_JOINT_3_MAX (9000)
#define APP_ARM_GRIPPER_MIN (0)
#define APP_ARM_GRIPPER_MAX (9000)

#define APP_CHASSIS_DEADZONE 0.02f

#endif /* APP_CONFIG_H */
#include "driver/motor.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>

#include "cmsis_os.h"
#include "control/pid.h"
#include "main.h"

/* Small numeric helpers, private to this module.
 *
 * They used to sit in a shared tools.h that redefined abs/fabsf/fmaxf for the
 * whole project, which meant any TU including motor.h silently inherited a
 * libm look-alike. Keeping them static here means nothing else can. */
static float Lpf(float input, float previous, float alpha) { return alpha * input + (1.0f - alpha) * previous; }

static int Sgn(int value) { return (value > 0) - (value < 0); }

// 11 线编码器 × 90 减速比 × 4（TI12 模式对 TI1/TI2 的上下沿都计数）。
#define MOTOR_CPR (11 * 90 * 4)

/* 测速/PID 采样周期：TIM10 = 167.936 MHz / 84 / 20000 ≈ 10.004 ms（见 Fusai.ioc），
 * 必须与 PID 的 t_mill = 10 和 Motor_Update 里的 60.0f / 0.01f 保持一致。 */

/*
 * The channel table is the entire configuration of the motor bank: one row per
 * wheel. Adding a wheel is one row here plus one id in motor.h - PWM timer,
 * channel, direction pin, encoder timer, encoder direction, counts per
 * revolution and the PID gains all come from the row, so a rewired, re-geared
 * or re-tuned wheel is a data change rather than a code change.
 *
 * encoder_reversed describes the count, not the drive: it makes a wheel whose
 * encoder runs backwards report a positive speed while the chassis drives it
 * forwards. The drive sign a wheel needs in the body frame is a chassis fact
 * and lives with the wheel positions in control/vehicle.c.
 */
typedef struct {
    TIM_HandleTypeDef* in1_htim;
    uint32_t in1_channel;
    GPIO_TypeDef* in2_gpiox;
    uint16_t in2_gpiopin;

    TIM_HandleTypeDef* encoder_htim;
    bool encoder_reversed;
    uint16_t cpr;

    float kp;
    float ki;
    float kd;
} MotorChannel;

/*
 * Runtime state, one slot per row. Kept apart from the table because the table
 * is constant and this is not: the PID history, the filtered speed and the
 * latched count all live here, so the constant table stays in flash.
 */
typedef struct {
    PID_Handle pid;
    float target_rpm;
    float current_rpm;
    int16_t enc_counter;
} MotorState;

static const MotorChannel s_motors[MOTOR_COUNT] = {
    [MOTOR_A] =
        {
            .in1_htim = &htim8,
            .in1_channel = TIM_CHANNEL_4,
            .in2_gpiox = MOTORA_IN2_GPIO_Port,
            .in2_gpiopin = MOTORA_IN2_Pin,
            .encoder_htim = &htim1,
            .encoder_reversed = true,
            .cpr = MOTOR_CPR,
            .kp = 0.75f,
            .ki = 8.5f,
            .kd = 0.00f,
        },
    [MOTOR_B] =
        {
            .in1_htim = &htim8,
            .in1_channel = TIM_CHANNEL_3,
            .in2_gpiox = MOTORB_IN2_GPIO_Port,
            .in2_gpiopin = MOTORB_IN2_Pin,
            .encoder_htim = &htim2,
            .encoder_reversed = true,
            .cpr = MOTOR_CPR,
            .kp = 0.75f,
            .ki = 8.5f,
            .kd = 0.00f,
        },
    [MOTOR_C] =
        {
            .in1_htim = &htim8,
            .in1_channel = TIM_CHANNEL_2,
            .in2_gpiox = MOTORC_IN2_GPIO_Port,
            .in2_gpiopin = MOTORC_IN2_Pin,
            .encoder_htim = &htim3,
            .encoder_reversed = false,
            .cpr = MOTOR_CPR,
            .kp = 0.75f,
            .ki = 8.5f,
            .kd = 0.00f,
        },
    [MOTOR_D] =
        {
            .in1_htim = &htim8,
            .in1_channel = TIM_CHANNEL_1,
            .in2_gpiox = MOTORD_IN2_GPIO_Port,
            .in2_gpiopin = MOTORD_IN2_Pin,
            .encoder_htim = &htim4,
            .encoder_reversed = true,
            .cpr = MOTOR_CPR,
            .kp = 0.75f,
            .ki = 8.5f,
            .kd = 0.00f,
        },
};

static MotorState s_states[MOTOR_COUNT];
static TaskHandle_t s_motor_task = NULL;

static void vMotorControlTask(void* argument);

static const MotorChannel* ChannelOf(motor_id_t id) {
    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT) {
        return NULL;
    }
    return &s_motors[id];
}

static MotorState* StateOf(motor_id_t id) {
    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT) {
        return NULL;
    }
    return &s_states[id];
}

void Motor_SetPWM(motor_id_t id, int arr) {
    const MotorChannel* motor = ChannelOf(id);
    if (motor == NULL) {
        return;
    }

    if (abs(arr) > MOTOR_MAX_ARR) {
        arr = Sgn(arr) * MOTOR_MAX_ARR;
    } else if (abs(arr) < 100) {
        /* Below this the bridge does not commutate reliably, so a small command
         * keeps a minimum duty instead of buzzing at zero torque. */
        arr = Sgn(arr) * 100;
    }

    if (arr > 0) {
        HAL_GPIO_WritePin(motor->in2_gpiox, motor->in2_gpiopin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->in1_htim, motor->in1_channel, arr);
    } else if (arr < 0) {
        __HAL_TIM_SET_COMPARE(motor->in1_htim, motor->in1_channel, MOTOR_MAX_ARR + arr);
        HAL_GPIO_WritePin(motor->in2_gpiox, motor->in2_gpiopin, GPIO_PIN_SET);
    } else {
        __HAL_TIM_SET_COMPARE(motor->in1_htim, motor->in1_channel, 0u);
        HAL_GPIO_WritePin(motor->in2_gpiox, motor->in2_gpiopin, GPIO_PIN_RESET);
    }
}

void Motor_SetTargetRpm(motor_id_t id, float rpm) {
    MotorState* state = StateOf(id);
    if (state == NULL) {
        return;
    }

    if (rpm > (float)MOTOR_MAX_RPM) {
        rpm = (float)MOTOR_MAX_RPM;
    } else if (rpm < -(float)MOTOR_MAX_RPM) {
        rpm = -(float)MOTOR_MAX_RPM;
    }

    /* A 32-bit float store is atomic on this core, so the 50 Hz chassis task can
     * retarget a wheel while the 10 ms motor task reads it. */
    state->target_rpm = rpm;
}

/* Reads the encoder delta since the last call and re-arms the counter. The
 * direction bit is applied here, so everything above sees a positive count for
 * forward motion. */
static int16_t ConsumeCounter(const MotorChannel* motor) {
    int16_t counter = (int16_t)__HAL_TIM_GET_COUNTER(motor->encoder_htim);
    __HAL_TIM_SET_COUNTER(motor->encoder_htim, 0u);
    if (motor->encoder_reversed) {
        counter = -counter;
    }
    return counter;
}

static void Motor_Update(motor_id_t id) {
    const MotorChannel* motor = ChannelOf(id);
    MotorState* state = StateOf(id);
    if (motor == NULL || state == NULL) {
        return;
    }

    float raw_rpm = (float)state->enc_counter / (float)motor->cpr * (60.0f / 0.01f);
    // 2. 一阶低通滤波（带边界优化）
    if (state->target_rpm == 0.0f && raw_rpm == 0.0f) {
        // 停机状态：直接清零，防止滤波拖尾产生反向刹车
        state->current_rpm = 0.0f;
    } else if (state->current_rpm == 0.0f) {
        // 刚启动：跳过滤波，直接使用真实值，提高起步响应
        state->current_rpm = raw_rpm;
    } else {
        // 正常运行：执行一阶低通
        state->current_rpm = Lpf(raw_rpm, state->current_rpm, 0.3f);
    }

    float filtered_target_rpm = Lpf(state->target_rpm, state->current_rpm, 0.6f);

    float output =
        PID_Calculate(&state->pid, filtered_target_rpm, state->current_rpm) * (MOTOR_MAX_ARR * 1.0f / MOTOR_MAX_RPM);
    Motor_SetPWM(id, (int)output);
}

void Motor_Init(void) {
    for (uint32_t i = 0u; i < (uint32_t)MOTOR_COUNT; i++) {
        const MotorChannel* motor = &s_motors[i];
        MotorState* state = &s_states[i];

        state->target_rpm = 0.0f;
        state->current_rpm = 0.0f;
        state->enc_counter = 0;

        state->pid.def = (PID_Def){
            .Kp = motor->kp,
            .Ki = motor->ki,
            .Kd = motor->kd,
            .t_mill = 10,
            .output_min = -(float)MOTOR_MAX_RPM,
            .output_max = (float)MOTOR_MAX_RPM,
        };
        PID_Init(&state->pid);

        HAL_TIM_PWM_Start(motor->in1_htim, motor->in1_channel);
        __HAL_TIM_SET_COMPARE(motor->in1_htim, motor->in1_channel, 0u);
        HAL_GPIO_WritePin(motor->in2_gpiox, motor->in2_gpiopin, GPIO_PIN_RESET);

        HAL_TIM_Encoder_Start(motor->encoder_htim, TIM_CHANNEL_ALL);
    }

    BaseType_t ret = xTaskCreate(vMotorControlTask,  // 任务入口函数
                                 "MotorCtrlTask",    // 任务名称
                                 512,                // 栈深度：512 字 = 2048 字节（四路浮点 PID 留余量）
                                 NULL,               // 不传递参数
                                 4,                  // 优先级设为 4（高于空闲任务即可）
                                 &s_motor_task       // 保存任务句柄（后续给中断唤醒用）
    );
    if (ret != pdPASS) {
        // 任务创建失败，处理错误
        Error_Handler();
    }
}

void Motor_GetTelemetry(MotorTelemetry* telemetry) {
    if (telemetry == NULL) {
        return;
    }

    uint8_t present_mask = 0u;
    for (uint32_t i = 0u; i < (uint32_t)MOTOR_COUNT; i++) {
        present_mask |= (uint8_t)(1u << i);
    }
    telemetry->present_mask = present_mask;

    taskENTER_CRITICAL();
    for (uint32_t i = 0u; i < (uint32_t)MOTOR_COUNT; i++) {
        telemetry->rpm[i] = s_states[i].current_rpm;
    }
    taskEXIT_CRITICAL();
}

static void vMotorControlTask(void* argument) {
    (void)argument;

    HAL_TIM_Base_Start_IT(&htim10);

    for (;;) {
        // 等待 10ms 周期的通知
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        for (uint32_t i = 0u; i < (uint32_t)MOTOR_COUNT; i++) {
            Motor_Update((motor_id_t)i);
        }
    }
}

void Motor_10ms_Tick(void) {
    UBaseType_t uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();
    for (uint32_t i = 0u; i < (uint32_t)MOTOR_COUNT; i++) {
        s_states[i].enc_counter = ConsumeCounter(&s_motors[i]);
    }
    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);

    /* 2. 发送任务通知 (FreeRTOS 安全 API) */
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(s_motor_task, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

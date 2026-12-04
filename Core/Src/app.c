//
// Created by 15988 on 2026/12/4.
//

#include "app.h"
#include "main.h"
#include "motor.h"
#include "pid.h"

// 1. LinkScope 观测变量
volatile float   target_speed_rpm;
volatile float   output_speed_rpm;
volatile float   target_angle_deg;
volatile float   output_angle_deg;
volatile uint8_t motion_mode;
volatile uint8_t motion_fault;
volatile uint8_t position_valid;
volatile float   speed_kp        = APP_SPEED_KP_DEFAULT;
volatile float   speed_ki        = APP_SPEED_KI_DEFAULT;
volatile float   speed_kp_active = APP_SPEED_KP_DEFAULT;
volatile float   speed_ki_active = APP_SPEED_KI_DEFAULT;
volatile uint8_t gain_rejected;
volatile float   cmd_target_speed_rpm;

// 2. 本地状态
static uint8_t  mode;
static uint8_t  fault;
static uint32_t mode_ms;
static uint32_t fault_ms;
static uint32_t online_ms;
static uint32_t last_ctrl_ms;
static uint8_t  online_last;

static PID_t speed_pi;
static PID_t pos_pi;

static uint8_t  next_key_action;
static uint8_t  key_raw;
static uint8_t  key_stable;
static uint8_t  key_long_fired;
static uint32_t key_change_ms;
static uint32_t key_press_ms;

static uint8_t  wait_still;
static uint32_t wait_still_ms;

static uint8_t  pos_index;
static uint8_t  pos_holding;
static uint32_t pos_hold_ms;

static uint32_t last_frame_count;
static uint16_t last_encoder;
static uint32_t last_frame_ms;
static int32_t  rotor_counts;
static uint8_t  encoder_seen;

// 3. 固定测试序列
static const float test_targets[4] = {60.0f, 120.0f, -60.0f, 0.0f};
static const float pos_targets[3]  = {90.0f, -180.0f, 720.0f};

// 4. 内部函数声明
static void  App_UpdateAngle(uint32_t now);
static void  App_Safety(uint32_t now);
static void  App_UpdateGains(void);
static void  App_Key(uint32_t now);
static void  App_KeyShort(uint32_t now);
static void  App_KeyLong(uint32_t now);
static void  App_Command(uint32_t now);
static void  App_Control(uint32_t now, float dt);
static void  App_Stop(uint32_t now);
static void  App_Fault(uint8_t code, uint32_t now);
static void  App_RequestReverse(uint32_t now);
static void  App_StartTest(uint32_t now);
static void  App_StartPosition(uint32_t now);
static void  App_Led(void);
static void  App_Publish(void);
static uint8_t App_Ready(uint32_t now);
static uint8_t App_IsStill(void);
static float App_OutputSpeed(void);
static float App_OutputAngle(void);
static float App_Clamp(float value, float min, float max);

// 5. 初始化
void App_Init(void)
{
    Motor_Init();

    PID_Init(&speed_pi, APP_SPEED_KP_DEFAULT, APP_SPEED_KI_DEFAULT, 0.0f,
             -(float)MOTOR_CURRENT_LIMIT, (float)MOTOR_CURRENT_LIMIT);
    PID_Init(&pos_pi, APP_POSITION_KP, 0.0f, 0.0f,
             -APP_MAX_OUTPUT_RPM, APP_MAX_OUTPUT_RPM);

    mode = MODE_STOP;
    fault = FAULT_NONE;
    next_key_action = 0;
    last_ctrl_ms = HAL_GetTick();

    App_Led();
}

// 6. 主循环，放进 while(1)
void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    Motor_Poll();
    App_UpdateAngle(now);
    App_Safety(now);
    App_UpdateGains();
    App_Key(now);
    App_Command(now);

    if ((now - last_ctrl_ms) >= APP_CONTROL_PERIOD_MS) {
        float dt = (float)(now - last_ctrl_ms) * 0.001f;
        last_ctrl_ms = now;
        App_Control(now, dt);
    }

    App_Publish();
    App_Led();
}

// 7. 编码器增量累计，处理正反向跨零
static void App_UpdateAngle(uint32_t now)
{
    uint32_t gap;
    uint8_t contiguous;
    int16_t delta;

    if (feedback_frame_count == last_frame_count) {
        return;
    }

    gap = now - last_frame_ms;
    contiguous = (uint8_t)((encoder_seen != 0U) && (gap <= APP_FEEDBACK_GAP_MS));

    if (encoder_seen == 0U) {
        // 1. 上电第一帧作为零点
        rotor_counts = 0;
        position_valid = 1U;
    } else if (contiguous != 0U) {
        delta = (int16_t)((int16_t)rotor_encoder - (int16_t)last_encoder);
        if (delta > 4096) {
            delta = (int16_t)(delta - 8192);
        } else if (delta < -4096) {
            delta = (int16_t)(delta + 8192);
        }
        rotor_counts += delta;
    } else {
        // 2. 丢帧，位置失效
        position_valid = 0U;
        if (mode == MODE_POSITION) {
            App_Fault(FAULT_POSITION, now);
        }
    }

    last_encoder = rotor_encoder;
    last_frame_count = feedback_frame_count;
    last_frame_ms = now;
    encoder_seen = 1U;

    // 3. 停稳后重新定零
    if ((position_valid == 0U) && (App_IsStill() != 0U) && (Motor_Online() != 0U)) {
        rotor_counts = 0;
        position_valid = 1U;
    }
}

// 8. 掉线、超速保护
static void App_Safety(uint32_t now)
{
    uint8_t online = Motor_Online();

    if ((online != 0U) && (online_last == 0U)) {
        online_ms = now;
    }
    online_last = online;

    if (online == 0U) {
        if (fault == FAULT_NONE) {
            fault = FAULT_FEEDBACK;
            fault_ms = now;
        }
        if (mode != MODE_STOP) {
            App_Stop(now);
        }
        return;
    }

    if ((rotor_speed_rpm >= MOTOR_OVERSPEED_RPM) || (rotor_speed_rpm <= -MOTOR_OVERSPEED_RPM)) {
        if (fault == FAULT_NONE) {
            fault = FAULT_OVERSPEED;
            fault_ms = now;
        }
        if (mode != MODE_STOP) {
            App_Stop(now);
        }
        return;
    }

    // 1. 反馈恢复、转速落回安全区并保持 200 ms 后清故障，但不会自行重启
    if ((fault != FAULT_NONE) && ((now - fault_ms) >= APP_FAULT_CLEAR_MS) &&
        (rotor_speed_rpm >= -APP_FAULT_CLEAR_RPM) && (rotor_speed_rpm <= APP_FAULT_CLEAR_RPM)) {
        fault = FAULT_NONE;
    }
}

// 9. 在线调参，越界或非数时保持上一组有效值
static void App_UpdateGains(void)
{
    float kp = speed_kp;
    float ki = speed_ki;
    uint8_t valid = (uint8_t)((kp >= 0.0f) && (kp <= APP_SPEED_KP_MAX) &&
                              (ki >= 0.0f) && (ki <= APP_SPEED_KI_MAX));

    if (valid != 0U) {
        speed_pi.kp = kp;
        speed_pi.ki = ki;
        speed_kp_active = kp;
        speed_ki_active = ki;
    }
    gain_rejected = (valid != 0U) ? 0U : 1U;
}

// 10. 按键消抖与长按识别
static void App_Key(uint32_t now)
{
    uint8_t raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1U : 0U;

    if (raw != key_raw) {
        key_raw = raw;
        key_change_ms = now;
    }

    if (((now - key_change_ms) >= APP_KEY_DEBOUNCE_MS) && (key_stable != raw)) {
        key_stable = raw;
        if (key_stable != 0U) {
            key_press_ms = now;
            key_long_fired = 0U;
        } else if (key_long_fired == 0U) {
            App_KeyShort(now);
        }
    }

    if ((key_stable != 0U) && (key_long_fired == 0U) &&
        ((now - key_press_ms) >= APP_KEY_LONG_PRESS_MS)) {
        key_long_fired = 1U;
        App_KeyLong(now);
    }
}

// 11. 短按：正转 -> 反转 -> 停止，循环
static void App_KeyShort(uint32_t now)
{
    if (App_Ready(now) == 0U) {
        return;
    }

    if ((mode == MODE_SPEED) || (mode == MODE_TEST) || (mode == MODE_POSITION) || (wait_still != 0U)) {
        next_key_action = 0U;
        App_Stop(now);
        return;
    }

    switch (next_key_action) {
    case 0U:
        mode = MODE_FORWARD;
        mode_ms = now;
        next_key_action = 1U;
        break;
    case 1U:
        App_RequestReverse(now);
        next_key_action = 2U;
        break;
    default:
        App_Stop(now);
        next_key_action = 0U;
        break;
    }
}

// 12. 长按：先停，再跑自检（速度序列 + 位置序列）
static void App_KeyLong(uint32_t now)
{
    if (App_Ready(now) == 0U) {
        return;
    }
    App_Stop(now);
    App_StartTest(now);
}

// 13. LinkScope 写 cmd_target_speed_rpm 控制速度环
static void App_Command(uint32_t now)
{
    float cmd;

    if (App_Ready(now) == 0U) {
        return;
    }

    cmd = cmd_target_speed_rpm;
    if (cmd != cmd) {
        return;
    }

    if ((mode == MODE_STOP) && (cmd != 0.0f)) {
        mode = MODE_SPEED;
        mode_ms = now;
        PID_Reset(&speed_pi);
    } else if ((mode == MODE_SPEED) && (cmd == 0.0f)) {
        App_Stop(now);
    }
}

// 14. 控制周期内计算电流
static void App_Control(uint32_t now, float dt)
{
    float speed = App_OutputSpeed();
    float angle = App_OutputAngle();
    float speed_target = 0.0f;
    int16_t current = 0;

    // 1. 换向等待停稳，超时停机报故障
    if (wait_still != 0U) {
        if (App_IsStill() != 0U) {
            wait_still = 0U;
            mode = MODE_REVERSE;
            mode_ms = now;
        } else if ((now - wait_still_ms) >= APP_REVERSE_TIMEOUT_MS) {
            wait_still = 0U;
            App_Fault(FAULT_NOT_STILL, now);
        }
    }

    switch (mode) {
    case MODE_FORWARD:
        current = (int16_t)APP_OPEN_LOOP_CURRENT;
        if ((now - mode_ms) >= APP_OPEN_LOOP_MS) {
            App_Stop(now);
            current = 0;
        }
        break;

    case MODE_REVERSE:
        current = -(int16_t)APP_OPEN_LOOP_CURRENT;
        if ((now - mode_ms) >= APP_OPEN_LOOP_MS) {
            App_Stop(now);
            current = 0;
        }
        break;

    case MODE_SPEED: {
        float cmd = cmd_target_speed_rpm;
        if (cmd != cmd) {
            cmd = 0.0f;
        }
        speed_target = App_Clamp(cmd, -APP_MAX_OUTPUT_RPM, APP_MAX_OUTPUT_RPM);
        current = (int16_t)PID_Calc(&speed_pi, speed_target, speed, dt);
        break;
    }

    case MODE_TEST: {
        uint8_t index = (uint8_t)((now - mode_ms) / APP_TEST_STEP_MS);
        if (index >= 4U) {
            App_StartPosition(now);
            speed_target = 0.0f;
            current = 0;
        } else {
            speed_target = test_targets[index];
            current = (int16_t)PID_Calc(&speed_pi, speed_target, speed, dt);
        }
        break;
    }

    case MODE_POSITION: {
        float err;
        if (position_valid == 0U) {
            App_Fault(FAULT_POSITION, now);
            break;
        }
        speed_target = PID_Calc(&pos_pi, pos_targets[pos_index], angle, dt);
        speed_target = App_Clamp(speed_target, -APP_MAX_OUTPUT_RPM, APP_MAX_OUTPUT_RPM);
        current = (int16_t)PID_Calc(&speed_pi, speed_target, speed, dt);

        err = pos_targets[pos_index] - angle;
        if (err < 0.0f) {
            err = -err;
        }
        if (err <= APP_POSITION_TOL_DEG) {
            if (pos_holding == 0U) {
                pos_holding = 1U;
                pos_hold_ms = now;
            } else if ((now - pos_hold_ms) >= APP_POSITION_HOLD_MS) {
                pos_holding = 0U;
                pos_index++;
                if (pos_index >= 3U) {
                    App_Stop(now);
                    speed_target = 0.0f;
                }
            }
        } else {
            pos_holding = 0U;
        }
        break;
    }

    default:
        speed_target = 0.0f;
        current = 0;
        break;
    }

    // 2. 停止模式强制零电流，掉线时不发帧
    if (mode == MODE_STOP) {
        current = 0;
    }
    if (Motor_Online() != 0U) {
        Motor_SendCurrent(current);
    }

    // 3. 目标量发布给 LinkScope
    target_speed_rpm = speed_target;
    target_angle_deg = (mode == MODE_POSITION) ? pos_targets[pos_index] : 0.0f;
}

// 15. 停止：清电流、退模式、清积分与待执行命令
static void App_Stop(uint32_t now)
{
    mode = MODE_STOP;
    mode_ms = now;
    wait_still = 0U;
    pos_index = 0U;
    pos_holding = 0U;
    cmd_target_speed_rpm = 0.0f;
    PID_Reset(&speed_pi);
    PID_Reset(&pos_pi);
    Motor_Stop();
}

// 16. 故障：锁存并停机，等操作者重新下命令
static void App_Fault(uint8_t code, uint32_t now)
{
    fault = code;
    fault_ms = now;
    App_Stop(now);
}

// 17. 换向前先撤流，没停稳就等，最多等 2 s
static void App_RequestReverse(uint32_t now)
{
    App_Stop(now);
    if (App_IsStill() != 0U) {
        mode = MODE_REVERSE;
        mode_ms = now;
    } else {
        wait_still = 1U;
        wait_still_ms = now;
    }
}

// 18. 自检第一步：速度序列 60、120、-60、0，各 3 s
static void App_StartTest(uint32_t now)
{
    next_key_action = 0U;
    mode = MODE_TEST;
    mode_ms = now;
    PID_Reset(&speed_pi);
    PID_Reset(&pos_pi);
}

// 19. 自检第二步：位置序列 90、-180、720，各保持 2 s
static void App_StartPosition(uint32_t now)
{
    if (position_valid == 0U) {
        App_Fault(FAULT_POSITION, now);
        return;
    }
    mode = MODE_POSITION;
    mode_ms = now;
    pos_index = 0U;
    pos_holding = 0U;
    PID_Reset(&speed_pi);
    PID_Reset(&pos_pi);
}

// 20. 状态指示：红停、绿正转、蓝反转
static void App_Led(void)
{
    uint32_t mask = LED_R_Pin | LED_G_Pin | LED_B_Pin;
    uint32_t on = LED_R_Pin;
    uint8_t closed_loop = (uint8_t)((mode == MODE_SPEED) || (mode == MODE_TEST) || (mode == MODE_POSITION));

    if ((mode == MODE_FORWARD) || ((closed_loop != 0U) && (target_speed_rpm > 0.0f))) {
        on = LED_G_Pin;
    } else if ((mode == MODE_REVERSE) || ((closed_loop != 0U) && (target_speed_rpm < 0.0f))) {
        on = LED_B_Pin;
    }

    GPIOH->BSRR = ((mask & ~on) << 16) | on;
}

// 21. 发布观测量
static void App_Publish(void)
{
    output_speed_rpm = App_OutputSpeed();
    output_angle_deg = App_OutputAngle();
    motion_mode = mode;
    motion_fault = fault;
}

// 22. 是否可以起转
static uint8_t App_Ready(uint32_t now)
{
    if (fault != FAULT_NONE) {
        return 0U;
    }
    if (Motor_Online() == 0U) {
        return 0U;
    }
    if ((now - online_ms) < APP_READY_STABLE_MS) {
        return 0U;
    }
    return 1U;
}

// 23. 转子是否停稳
static uint8_t App_IsStill(void)
{
    return (uint8_t)((rotor_speed_rpm <= APP_STANDSTILL_RPM) &&
                     (rotor_speed_rpm >= -APP_STANDSTILL_RPM));
}

// 24. 输出轴转速 rpm
static float App_OutputSpeed(void)
{
    return (float)rotor_speed_rpm / MOTOR_GEAR_RATIO;
}

// 25. 输出轴连续角度，度
static float App_OutputAngle(void)
{
    return ((float)rotor_counts * (360.0f / MOTOR_ENCODER_RES)) / MOTOR_GEAR_RATIO;
}

// 26. 限幅
static float App_Clamp(float value, float min, float max)
{
    if (value > max) {
        return max;
    }
    if (value < min) {
        return min;
    }
    return value;
}
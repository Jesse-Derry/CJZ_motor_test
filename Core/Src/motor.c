//
// Created by 15988 on 2026/12/4.
//

#include "motor.h"
#include "can.h"
#include "main.h"

// 1. LinkScope 观测变量，必须是 volatile 全局标量
volatile uint16_t rotor_encoder;
volatile int16_t  rotor_speed_rpm;
volatile int16_t  torque_current;
volatile uint8_t  motor_temperature_c;
volatile int16_t  motor_current_command;
volatile uint32_t feedback_frame_count;
volatile uint8_t  feedback_online;
volatile uint32_t motor_tx_error_count;

// 3. CAN 链路诊断变量
volatile uint32_t can_rx_total;
volatile uint32_t can_rx_bad;
volatile uint32_t can_rx_overflow;
volatile uint32_t can_rx_age_ms;
volatile uint32_t can_last_id;
volatile uint8_t  can_last_dlc;
volatile uint32_t can_esr;
volatile uint8_t  can_lec;
volatile uint16_t can_tec;
volatile uint16_t can_rec;
volatile uint8_t  can_boff;
volatile uint32_t can_boff_count;
volatile uint8_t  can_link_state;

// 4. 本地状态
static uint32_t last_any_ms;
static uint32_t last_ok_ms;
static uint8_t  any_seen;
static uint8_t  ok_seen;
static uint8_t  boff_last;

// 3. 只放行 0x201 标准数据帧，进 FIFO0
void Motor_Init(void)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    // 1. 全放行，ID 校验放到软件里做，这样才看得到总线上到底有没有帧
    filter.FilterIdHigh = 0x0000U;
    filter.FilterIdLow = 0x0000U;
    filter.FilterMaskIdHigh = 0x0000U;
    filter.FilterMaskIdLow = 0x0000U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = 14U;  // CAN2 起始 bank，这里用不到

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) {
        Error_Handler();
    }

    // 1. HAL_CAN_Init 之后仍停在初始化模式，必须 Start
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }

    Motor_SendCurrent(0);
}

// 4. 0x201 八个字节，多字节高字节在前
// 5. 收帧、判 ID、统计链路状态
void Motor_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t boff;

    // 1. 控制器错误状态，读 ESR 不会被清零
    can_esr = hcan1.Instance->ESR;
    can_lec = (uint8_t)((can_esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
    can_tec = (uint16_t)((can_esr >> 16) & 0xFFU);
    can_rec = (uint16_t)((can_esr >> 24) & 0xFFU);
    boff = (uint8_t)(((can_esr & CAN_ESR_BOFF) != 0U) ? 1U : 0U);
    if ((boff != 0U) && (boff_last == 0U)) {
        can_boff_count++;
    }
    boff_last = boff;
    can_boff = boff;

    // 2. FIFO 溢出
    if (__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_FOV0) != RESET) {
        __HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FOV0);
        can_rx_overflow++;
    }

    // 3. 读空 FIFO0，先计数，再按 ID 和帧型筛选
    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];

        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            break;
        }

        can_rx_total++;
        can_last_id = (header.IDE == CAN_ID_STD) ? (uint32_t)header.StdId : header.ExtId;
        can_last_dlc = (uint8_t)header.DLC;
        last_any_ms = now;
        any_seen = 1U;

        if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA) ||
            (header.StdId != ESC_FEEDBACK_ID) || (header.DLC != 8U)) {
            can_rx_bad++;
            continue;
        }

        rotor_encoder       = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
        rotor_speed_rpm     = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
        torque_current      = (int16_t)(((uint16_t)data[4] << 8) | (uint16_t)data[5]);
        motor_temperature_c = data[6];

        feedback_frame_count++;
        last_ok_ms = now;
        ok_seen = 1U;
    }

    // 4. 20 ms 收不到 0x201 判掉线
    if ((ok_seen != 0U) && ((now - last_ok_ms) <= MOTOR_FEEDBACK_TIMEOUT_MS)) {
        feedback_online = 1U;
    } else {
        feedback_online = 0U;
    }

    // 5. 链路判定
    can_rx_age_ms = now - last_any_ms;
    if ((any_seen == 0U) || (can_rx_age_ms > 1000U)) {
        can_link_state = 0U;
    } else if ((ok_seen == 0U) || ((now - last_ok_ms) > 1000U)) {
        can_link_state = 1U;
    } else {
        can_link_state = 2U;
    }
}

uint8_t Motor_Online(void)
{
    return feedback_online;
}

// 5. DATA[0:1] 为电机 1 电流指令，其余字节置零
void Motor_SendCurrent(int16_t current)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox = 0U;
    uint8_t data[8] = {0};

    if (current > MOTOR_CURRENT_LIMIT) {
        current = MOTOR_CURRENT_LIMIT;
    } else if (current < -MOTOR_CURRENT_LIMIT) {
        current = -MOTOR_CURRENT_LIMIT;
    }

    data[0] = (uint8_t)((uint16_t)current >> 8);
    data[1] = (uint8_t)((uint16_t)current & 0xFFU);

    header.StdId = ESC_CONTROL_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    header.TransmitGlobalTime = DISABLE;

    motor_current_command = current;

    if (HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox) != HAL_OK) {
        motor_tx_error_count++;
    }
}

// 6. C620 收不到帧不会自动卸流，停止必须真的发一帧零电流
void Motor_Stop(void)
{
    HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    Motor_SendCurrent(0);
}
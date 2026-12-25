#include <string.h>
#include "board.h"
#include "frame.h"
#include "vl53l0x_api.h"

//==================== 参数配置 ====================
#define DEFAULT_ADDRESS7          0x29u   /* VL53L0X 复位后的七位地址 */
#define FIRST_ADDRESS7            0x30u   /* 前、后、左、右依次分配 0x30～0x33 */
#define SENSOR_MODEL_ID           0xEEu   /* 型号寄存器期望值 */
#define SENSOR_BOOT_DELAY_MS      3u      /* 释放 XSHUT 后等待传感器启动 */
#define RANGING_BUDGET_US          33000u  /* 单个传感器的测距时间预算 */
#define ROUND_TIMEOUT_MS           50u     /* 全部启动命令发完后的就绪等待窗口 */
#define SENSOR_RETRY_MS            1000u   /* 离线通道再次尝试初始化的间隔 */
#define OFFLINE_FRAME_PERIOD_MS   50u     /* 四路均离线时，发送状态帧后的等待时间 */

//==================== 数据类型与全局变量 ====================
typedef enum
{
    TOF_RESULT_WAITING, /* 正在等待本次测距结果 */
    TOF_RESULT_READY,   /* 结果可读，测距有效性由 RangeStatus 表示 */
    TOF_RESULT_ERROR    /* 通信或驱动故障，本路已进入离线恢复 */
} TofReadyState;

typedef struct
{
    VL53L0X_Dev_t device;   /* 本路 I2C 地址、校准参数和底层通信状态 */
    uint32_t offline_since; /* 本路进入离线时的毫秒计时值 */
    bool online;
} SensorChannel;

/* 各位图的 bit0～bit3 均对应前、后、左、右，数据只用于当前一轮。 */
typedef struct
{
    RangeSample samples[CHANNEL_COUNT];
    uint32_t start_ms;      /* 发出第一条启动命令前记录的系统时间 */
    uint8_t online_mask;   /* 轮次开始时的在线通道快照 */
    uint8_t pending_mask;  /* 尚未确认结果就绪的通道 */
    uint8_t ready_mask;    /* 已确认结果就绪、等待读取的通道 */
} AcquisitionRound;

static SensorChannel channels[CHANNEL_COUNT];

//==================== 函数声明 ====================
static void PrepareRound(AcquisitionRound *round);
static void StartRound(AcquisitionRound *round);
static void WaitForResults(AcquisitionRound *round);
static void ReadRoundResults(AcquisitionRound *round);
static void QueueRoundFrame(const AcquisitionRound *round, uint32_t sequence);

static void InitAllSensors(void);
static void RetryOfflineSensor(void);
static uint8_t GetOnlineSensorMask(void);
static void SetSensorOffline(uint8_t channel);
static bool StartSensorSingleShot(uint8_t channel);
static TofReadyState CheckSensorReady(uint8_t channel);
static bool ReadSensorResult(uint8_t channel, uint16_t *distance_mm, uint8_t *range_status);

//==================== 主函数 ====================
int main(void)
{
    uint32_t sequence = 0u;

    // 初始化 I2C1、四路 EXTI、USART1 和毫秒计时，并拉低四路 XSHUT。
    Board_Init();

    // 逐路释放 XSHUT，在默认地址上完成改址和配置。
    InitAllSensors();

    while (1)
    {
        AcquisitionRound round;

        // 先处理到期的离线通道，再开始新一轮四向采集。
        RetryOfflineSensor();
        PrepareRound(&round);
        StartRound(&round);
        WaitForResults(&round);
        ReadRoundResults(&round);
        QueueRoundFrame(&round, sequence++);

        // 四路均离线时继续发送状态帧，并限制发送频率。
        if (round.online_mask == 0u)
        {
            Board_DelayMs(OFFLINE_FRAME_PERIOD_MS);
        }
    }
}

//==================== 单轮采集与串口上报 ====================
static void PrepareRound(AcquisitionRound *round)
{
    uint8_t channel;

    round->online_mask = GetOnlineSensorMask();
    round->pending_mask = round->online_mask;
    round->ready_mask = 0u;

    /* 每帧保留四个方向的位置。未加入本轮的通道保留离线状态。 */
    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        round->samples[channel].distance_mm = DISTANCE_INVALID;
        round->samples[channel].status = STATUS_OFFLINE;
    }
}

static void StartRound(AcquisitionRound *round)
{
    uint8_t channel;

    /*
     * 先清除上一轮的 EXTI 挂起位和软件事件，再打开本轮在线通道的中断。
     * 启动命令经共享 I2C 顺序发送，传感器各自执行测距，测距时间可以重叠。
     */
    Board_ArmSensorInterrupts(round->online_mask);
    round->start_ms = Board_Millis();

    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        uint8_t bit = (uint8_t)(1u << channel);
        if ((round->online_mask & bit) != 0u && !StartSensorSingleShot(channel))
        {
            /* 底层已关断故障通道，本轮可继续等待其余通道。 */
            round->pending_mask &= (uint8_t)~bit;
            round->samples[channel].status = STATUS_ACQUISITION_ERROR;
        }
    }
}

/*
 * 只查询仍在等待且本次需要检查的通道。
 * GPIO1 下降沿用于唤醒主循环，传感器内部的就绪状态用于确认结果。
 */
static void CheckReadyChannels(AcquisitionRound *round, uint8_t candidates)
{
    uint8_t channel;

    candidates &= round->pending_mask;
    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        uint8_t bit = (uint8_t)(1u << channel);
        if ((candidates & bit) == 0u)
        {
            continue;
        }

        switch (CheckSensorReady(channel))
        {
        case TOF_RESULT_WAITING:
            break;
        case TOF_RESULT_READY:
            round->pending_mask &= (uint8_t)~bit;
            round->ready_mask |= bit;
            break;
        case TOF_RESULT_ERROR:
            round->pending_mask &= (uint8_t)~bit;
            round->samples[channel].status = STATUS_ACQUISITION_ERROR;
            break;
        }
    }
}

static void WaitForResults(AcquisitionRound *round)
{
    uint32_t wait_start = Board_Millis();

    /*
     * 等待时间从全部启动命令发完后计算。中断处理函数只记录事件位，
     * I2C 查询在主循环执行。无就绪事件时，SysTick 也会唤醒 CPU 检查超时。
     * 无符号计时差允许毫秒计数器在等待期间回绕。
     */
    while (round->pending_mask != 0u &&
           (uint32_t)(Board_Millis() - wait_start) < ROUND_TIMEOUT_MS)
    {
        CheckReadyChannels(round, Board_TakeSensorInterrupts());
        if (round->pending_mask != 0u)
        {
            Board_Idle();
        }
    }

    /* 对剩余通道补查一次，覆盖 GPIO1 边沿漏接的情况。 */
    CheckReadyChannels(round, round->pending_mask);
    Board_ArmSensorInterrupts(0u);
}

static void ReadRoundResults(AcquisitionRound *round)
{
    uint8_t channel;

    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        uint8_t bit = (uint8_t)(1u << channel);
        RangeSample *sample = &round->samples[channel];

        if ((round->ready_mask & bit) != 0u)
        {
            if (!ReadSensorResult(channel, &sample->distance_mm, &sample->status))
            {
                sample->status = STATUS_ACQUISITION_ERROR;
            }
        }
        else if ((round->pending_mask & bit) != 0u)
        {
            /*
             * 补查后仍未就绪表示本轮超时。关断该路，结束未完成的测距，
             * 等重新改址和初始化后再加入采集。
             */
            sample->status = STATUS_TIMEOUT;
            SetSensorOffline(channel);
        }
    }
}

static void QueueRoundFrame(const AcquisitionRound *round, uint32_t sequence)
{
    uint8_t packet[FRAME_MAX_SIZE];
    uint8_t len;

    /*
     * Frame_Encode 生成与 ROS1 serial_range_node.cpp 匹配的 ASCII $TOF1 帧与 CRC16。
     * 串口队列整帧接收，空间不足时丢弃整帧。帧序号照常递增，
     * 上位机可据此发现丢帧。队列中的字节由 USART1 中断发送。
     */
    len = Frame_Encode(packet, sequence, round->start_ms, round->samples);
    (void)Board_QueueUart(packet, len);
}

//==================== VL53L0X 改址、初始化与离线恢复 ====================
static bool ModelIdMatches(VL53L0X_DEV device)
{
    uint8_t model_id;

    return VL53L0X_RdByte(device, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id) ==
               VL53L0X_ERROR_NONE &&
           model_id == SENSOR_MODEL_ID;
}

static bool AssignAddress(VL53L0X_DEV device, uint8_t address7)
{
    /*
     * 先用默认地址确认型号，再写入分配地址。
     * 驱动上下文存七位地址，当前 ST 改址接口接收左移一位后的表示。
     */
    if (!ModelIdMatches(device) ||
        VL53L0X_SetDeviceAddress(device, (uint8_t)(address7 << 1)) != VL53L0X_ERROR_NONE)
    {
        return false;
    }

    device->address7 = address7;
    return ModelIdMatches(device); /* 在新地址验证通信 */
}

static bool InitializeAndCalibrate(VL53L0X_DEV device)
{
    uint8_t vhv;
    uint8_t phase;

    /*
     * DataInit 建立驱动状态，StaticInit 载入出厂参考 SPAD 设置。
     * RefCalibration 刷新与温度有关的 VHV 和相位校准。
     */
    return VL53L0X_DataInit(device) == VL53L0X_ERROR_NONE &&
           VL53L0X_StaticInit(device) == VL53L0X_ERROR_NONE &&
           VL53L0X_PerformRefCalibration(device, &vhv, &phase) == VL53L0X_ERROR_NONE;
}

static bool ConfigureRanging(VL53L0X_DEV device)
{
    /*
     * 四路使用相同的单次测距模式和时间预算。
     * ST API 用引脚编号 0 配置芯片的 GPIO1，使有新结果时拉低。
     * 最后清除初始化产生的中断，为首次测距准备下降沿。
     */
    return VL53L0X_SetDeviceMode(device, VL53L0X_DEVICEMODE_SINGLE_RANGING) ==
               VL53L0X_ERROR_NONE &&
           VL53L0X_SetMeasurementTimingBudgetMicroSeconds(device, RANGING_BUDGET_US) ==
               VL53L0X_ERROR_NONE &&
           VL53L0X_SetGpioConfig(device, 0u, VL53L0X_DEVICEMODE_SINGLE_RANGING,
                                VL53L0X_GPIOFUNCTIONALITY_NEW_MEASURE_READY,
                                VL53L0X_INTERRUPTPOLARITY_LOW) == VL53L0X_ERROR_NONE &&
           VL53L0X_ClearInterruptMask(device, 0u) == VL53L0X_ERROR_NONE;
}

static void TryInitializeChannel(uint8_t channel)
{
    VL53L0X_DEV device = &channels[channel].device;
    uint8_t address7 = FIRST_ADDRESS7 + channel;

    /*
     * 调用时本路处于 XSHUT 关断状态，其他通道已经改址或仍处于关断。
     * 释放本路后可以独占默认地址 0x29。每次唤醒都重新建立驱动上下文。
     */
    memset(device, 0, sizeof(*device));
    device->address7 = DEFAULT_ADDRESS7;
    Board_SetSensorEnabled(channel, true);
    Board_DelayMs(SENSOR_BOOT_DELAY_MS);

    /*
     * 任何一步失败都关断本路。io_failed 保留整个初始化中发生的底层 I2C
     * 错误，例如一次 API 调用内部有多个传输、前一步失败但最后一步成功。
     */
    if (AssignAddress(device, address7) &&
        InitializeAndCalibrate(device) &&
        ConfigureRanging(device) &&
        !device->io_failed)
    {
        channels[channel].online = true;
    }
    else
    {
        SetSensorOffline(channel);
    }
}

static void InitAllSensors(void)
{
    uint8_t channel;

    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        TryInitializeChannel(channel);
    }
}

static void SetSensorOffline(uint8_t channel)
{
    /* XSHUT 拉低会结束本路测量。下次释放时从默认地址重新初始化。 */
    Board_SetSensorEnabled(channel, false);
    channels[channel].online = false;
    channels[channel].offline_since = Board_Millis();
}

static void RetryOfflineSensor(void)
{
    uint8_t channel;
    uint32_t now = Board_Millis();

    /* 在两轮之间最多重试一路，避免连续多次初始化推迟下一轮。 */
    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        if (!channels[channel].online &&
            (uint32_t)(now - channels[channel].offline_since) >= SENSOR_RETRY_MS)
        {
            TryInitializeChannel(channel);
            return;
        }
    }
}

static uint8_t GetOnlineSensorMask(void)
{
    uint8_t channel;
    uint8_t online = 0u;

    for (channel = 0u; channel < CHANNEL_COUNT; ++channel)
    {
        if (channels[channel].online)
        {
            online |= (uint8_t)(1u << channel);
        }
    }
    return online;
}

//==================== VL53L0X 单路测距 ====================
static bool StartSensorSingleShot(uint8_t channel)
{
    VL53L0X_DEV device = &channels[channel].device;

    /* 只发出单次启动命令，结果由后续的就绪检查和读数步骤处理。 */
    device->io_failed = false;
    if (VL53L0X_StartMeasurement(device) != VL53L0X_ERROR_NONE || device->io_failed)
    {
        SetSensorOffline(channel);
        return false;
    }
    return true;
}

static TofReadyState CheckSensorReady(uint8_t channel)
{
    VL53L0X_DEV device = &channels[channel].device;
    uint8_t sample_ready = 0u;
    VL53L0X_Error status;

    device->io_failed = false;
    status = VL53L0X_GetMeasurementDataReady(device, &sample_ready);

    /*
     * 测距状态有异常时，芯片仍可能给出可读结果。此时继续看就绪标志，
     * 由后续读数返回 RangeStatus。通信失败或其他驱动错误走离线恢复。
     */
    if (device->io_failed || (status != VL53L0X_ERROR_NONE &&
                              status != VL53L0X_ERROR_RANGE_ERROR))
    {
        SetSensorOffline(channel);
        return TOF_RESULT_ERROR;
    }

    return sample_ready != 0u ? TOF_RESULT_READY : TOF_RESULT_WAITING;
}

static bool ReadSensorResult(uint8_t channel, uint16_t *distance_mm, uint8_t *range_status)
{
    VL53L0X_DEV device = &channels[channel].device;
    VL53L0X_RangingMeasurementData_t result;

    /*
     * 先取出距离和 RangeStatus，再清除传感器内部的中断。
     * 清除成功后 GPIO1 可回到高电平，为下一轮就绪下降沿做准备。
     */
    device->io_failed = false;
    if (VL53L0X_GetRangingMeasurementData(device, &result) != VL53L0X_ERROR_NONE ||
        VL53L0X_ClearInterruptMask(device, 0u) != VL53L0X_ERROR_NONE ||
        device->io_failed)
    {
        SetSensorOffline(channel);
        return false;
    }

    *distance_mm = result.RangeMilliMeter;
    *range_status = result.RangeStatus;
    return true;
}

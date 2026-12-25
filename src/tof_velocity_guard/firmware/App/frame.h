#ifndef FRAME_H
#define FRAME_H

#include "board.h"

/*
 * ASCII $TOF1 帧最大长度（与 ROS1 serial_range_node.cpp 协议完全一致）：
 * $TOF1,<seq>,<t_ms>,<f_mm>,<f_st>,<r_mm>,<r_st>,<l_mm>,<l_st>,<ri_mm>,<ri_st>*<CRC16>\r\n
 * 最坏情况下不超过 76 字节，远小于 serial_range_node 的 80 字节上限。
 */
#define FRAME_MAX_SIZE 80u
#define DISTANCE_INVALID 0xFFFFu
#define STATUS_TIMEOUT 0xF0u
#define STATUS_ACQUISITION_ERROR 0xF1u
#define STATUS_OFFLINE 0xF2u

typedef struct {
    uint16_t distance_mm;
    uint8_t status;
} RangeSample;

uint8_t Frame_Encode(uint8_t output[FRAME_MAX_SIZE], uint32_t sequence, uint32_t start_ms,
                     const RangeSample samples[CHANNEL_COUNT]);

#endif

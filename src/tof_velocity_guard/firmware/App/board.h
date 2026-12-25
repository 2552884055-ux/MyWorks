#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

#define CHANNEL_COUNT 4u

void Board_Init(void);
uint32_t Board_Millis(void);
void Board_DelayMs(uint32_t milliseconds);
void Board_Idle(void);

void Board_SetSensorEnabled(uint8_t channel, bool enabled);
void Board_ArmSensorInterrupts(uint8_t channel_mask);
uint8_t Board_TakeSensorInterrupts(void);

bool Board_I2cWrite(uint8_t address7, uint8_t reg, const uint8_t *data,
                    uint16_t count);
bool Board_I2cRead(uint8_t address7, uint8_t reg, uint8_t *data, uint16_t count);
bool Board_QueueUart(const uint8_t *data, uint8_t count);

#endif

#include <string.h>
#include "board.h"
#include "vl53l0x_platform.h"

static VL53L0X_Error TransportError(VL53L0X_DEV dev)
{
    /* Preserve transport errors across ST API calls that issue several I/Os. */
    dev->io_failed = true;
    return VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV dev, uint8_t reg,
                                uint8_t *data, uint32_t count)
{
    if (count > UINT16_MAX || !Board_I2cWrite(dev->address7, reg, data,
                                            (uint16_t)count)) {
        return TransportError(dev);
    }
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV dev, uint8_t reg,
                               uint8_t *data, uint32_t count)
{
    if (count > UINT16_MAX || count == 0u) {
        return TransportError(dev);
    }
    if (!Board_I2cRead(dev->address7, reg, data, (uint16_t)count)) {
        memset(data, 0, count);
        return TransportError(dev);
    }
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV dev, uint8_t reg, uint8_t value)
{
    return VL53L0X_WriteMulti(dev, reg, &value, 1u);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV dev, uint8_t reg, uint16_t value)
{
    uint8_t data[2] = { (uint8_t)(value >> 8), (uint8_t)value };
    return VL53L0X_WriteMulti(dev, reg, data, sizeof(data));
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV dev, uint8_t reg, uint32_t value)
{
    uint8_t data[4] = {
        (uint8_t)(value >> 24), (uint8_t)(value >> 16),
        (uint8_t)(value >> 8), (uint8_t)value
    };
    return VL53L0X_WriteMulti(dev, reg, data, sizeof(data));
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV dev, uint8_t reg, uint8_t *value)
{
    return VL53L0X_ReadMulti(dev, reg, value, 1u);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV dev, uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    VL53L0X_Error result = VL53L0X_ReadMulti(dev, reg, data, sizeof(data));
    *value = ((uint16_t)data[0] << 8) | data[1];
    return result;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV dev, uint8_t reg, uint32_t *value)
{
    uint8_t data[4];
    VL53L0X_Error result = VL53L0X_ReadMulti(dev, reg, data, sizeof(data));
    *value = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
             ((uint32_t)data[2] << 8) | data[3];
    return result;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV dev, uint8_t reg,
                                uint8_t and_mask, uint8_t or_mask)
{
    uint8_t value;
    VL53L0X_Error result = VL53L0X_RdByte(dev, reg, &value);
    if (result != VL53L0X_ERROR_NONE) {
        return result;
    }
    return VL53L0X_WrByte(dev, reg, (value & and_mask) | or_mask);
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV dev)
{
    (void)dev;
    Board_DelayMs(1u);
    return VL53L0X_ERROR_NONE;
}

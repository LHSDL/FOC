#include "as5600.h"
#include "i2c.h"

/* ================================================================
 * AS5600_Init — 检测 AS5600 是否连接
 *   返回: 0=成功, 1=未检测到
 * ================================================================ */
uint8_t AS5600_Init(void)
{
    /* 读状态寄存器确认设备存在 */
    uint8_t status;
    if (HAL_I2C_Mem_Read(&hi2c1,
            (uint16_t)(AS5600_I2C_ADDR << 1),
            AS5600_STATUS_REG,
            I2C_MEMADD_SIZE_8BIT,
            &status, 1, 10) != HAL_OK)
    {
        return 1;   /* 未连接 */
    }
    return 0;       /* 正常 */
}

/* ================================================================
 * AS5600_ReadRawAngle — 读原始角度 (0~4095)
 *   返回: 0~4095 正常, 0xFFFF 读取失败
 * ================================================================ */
uint16_t AS5600_ReadRawAngle(void)
{
    uint8_t buf[2];

    if (HAL_I2C_Mem_Read(&hi2c1,
            (uint16_t)(AS5600_I2C_ADDR << 1),
            AS5600_ANGLE_REG,
            I2C_MEMADD_SIZE_8BIT,
            buf, 2, 10) != HAL_OK)
    {
        return 0xFFFF;  /* 读取失败 */
    }

    return (((uint16_t)buf[0] << 8) | buf[1]) & 0x0FFF;
}

/* ================================================================
 * AS5600_ReadAngle — 读角度 (°) 0.0 ~ 360.0
 * ================================================================ */
float AS5600_ReadAngle(void)
{
    uint16_t raw = AS5600_ReadRawAngle();
    if (raw == 0xFFFF)
    {
        return -1.0f;   /* 错误 */
    }
    return (float)raw * 360.0f / 4096.0f;
}

/* ================================================================
 * AS5600_ReadMagnitude — 读磁场强度
 *   正常范围: 500~3000
 *   < 500: 磁铁太远/没装
 *   > 3000: 磁铁太近
 * ================================================================ */
uint16_t AS5600_ReadMagnitude(void)
{
    uint8_t buf[2];

    if (HAL_I2C_Mem_Read(&hi2c1,
            (uint16_t)(AS5600_I2C_ADDR << 1),
            AS5600_MAGN_REG,
            I2C_MEMADD_SIZE_8BIT,
            buf, 2, 10) != HAL_OK)
    {
        return 0xFFFF;
    }

    return (((uint16_t)buf[0] << 8) | buf[1]) & 0x0FFF;
}

uint8_t AS5600_ReadStatus(void)
{
    uint8_t status = 0;

    if (HAL_I2C_Mem_Read(&hi2c1,
            (uint16_t)(AS5600_I2C_ADDR << 1),
            AS5600_STATUS_REG,
            I2C_MEMADD_SIZE_8BIT,
            &status, 1, 10) != HAL_OK)
    {
        return 0;
    }

    return status;
}

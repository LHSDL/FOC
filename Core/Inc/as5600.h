#ifndef __AS5600_H__
#define __AS5600_H__

#include "main.h"

#define AS5600_I2C_ADDR   0x36U      /* 7-bit I2C address */
#define AS5600_STATUS_REG 0x0BU      /* status: MD/ML/MH */
#define AS5600_ANGLE_REG  0x0CU      /* raw angle high byte, 0x0C~0x0D */
#define AS5600_AGC_REG    0x1AU      /* automatic gain control */
#define AS5600_MAGN_REG   0x1BU      /* magnitude high byte, 0x1B~0x1C */

#define AS5600_STATUS_MH  0x08U      /* magnet too strong */
#define AS5600_STATUS_ML  0x10U      /* magnet too weak */
#define AS5600_STATUS_MD  0x20U      /* magnet detected */

uint8_t  AS5600_Init(void);
uint16_t AS5600_ReadRawAngle(void);
float    AS5600_ReadAngle(void);
uint16_t AS5600_ReadMagnitude(void);
uint8_t  AS5600_ReadStatus(void);

#endif

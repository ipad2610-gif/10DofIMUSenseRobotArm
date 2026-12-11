#ifndef BMX160_H
#define BMX160_H

/*
 * Platform-independent BMX160 driver (ISO C99).
 * Adapted from DFRobot_BMX160 (MIT):
 * https://github.com/DFRobot/DFRobot_BMX160
 * Copyright (c) 2010 DFRobot Co.Ltd (original project).
 *
 * Platform access is injected via read_reg/write_reg/mdelay/handle.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BMX160_ADDR_SDO_LOW    (0x68U << 1)  /* 7-bit I2C address */
#define BMX160_ADDR_SDO_HIGH   (0x69U << 1)
#define BMX160_CHIP_ID_VALUE   (0xD8U)

#define REG_CHIP_ID      (0x00U)
#define REG_MAG_DATA     (0x04U)
#define REG_ACC_CONF     (0x40U)
#define REG_ACC_RANGE    (0x41U)
#define REG_GYR_CONF     (0x42U)
#define REG_GYR_RANGE    (0x43U)
#define REG_MAG_CONF     (0x44U)
#define REG_MAG_IF_0     (0x4CU)
#define REG_MAG_IF_1     (0x4DU)
#define REG_MAG_IF_2     (0x4EU)
#define REG_MAG_IF_3     (0x4FU)
#define REG_CMD          (0x7EU)

#define CMD_SOFT_RESET   (0xB6U)
#define CMD_ACC_NORMAL   (0x11U)
#define CMD_GYR_NORMAL   (0x15U)
#define CMD_MAG_NORMAL   (0x19U)
#define CMD_ACC_SUSPEND  (0x10U)
#define CMD_GYR_SUSPEND  (0x14U)
#define CMD_MAG_SUSPEND  (0x18U)

#define REG_NORMAL_BW    (0x20U)
#define MAG_ODR_100HZ    (0x08U)

/* Callbacks: 0 = success; any nonzero value = transport failure.
 * The callbacks receive REG addresses, NOT the I2C slave address.
 * Select slave address in the bus adapter (or adapter context).
 * The driver never shifts I2C addresses.
 */
typedef int32_t (*BMX160_WriteReg_Func)(void *handle, uint8_t reg,
                                         const uint8_t *data, uint16_t len);
typedef int32_t (*BMX160_ReadReg_Func)(void *handle, uint8_t reg,
                                        uint8_t *data, uint16_t len);
typedef void (*BMX160_Delay_Func)(uint32_t milliseconds);

typedef enum {
    BMX160_OK                =  0,
    BMX160_E_NULL_PTR        = 0xF0, /* Null dev or output pointer */
    BMX160_E_CALLBACK        = 0xF1, /* Missing callback or opaque bus handle */
    BMX160_E_INVALID_PARAM   = 0xF2, /* Unsupported range / ODR */
    BMX160_E_IO_READ         = 0xF3, /* read_reg() returned nonzero */
    BMX160_E_IO_WRITE        = 0xF4, /* write_reg() returned nonzero */
    BMX160_E_CHIP_ID         = 0xF5, /* Device did not return 0xD8 */
    BMX160_E_NOT_INITIALIZED = 0xF6,  /* Read attempted before init or while asleep */
		BMX160_E_MAG_TRIM     = 0xF7,
		BMX160_E_MAG_OVERFLOW = 0xF8,
		BMX160_E_TIMEOUT      = 0xF9
} BMX160_Status_t;

typedef enum {
    BMX160_ACCEL_2G  = 2,
    BMX160_ACCEL_4G  = 4,
    BMX160_ACCEL_8G  = 8,
    BMX160_ACCEL_16G = 16
} BMX160_AccelRange_t;

typedef enum {
    BMX160_GYRO_125DPS  = 125,
    BMX160_GYRO_250DPS  = 250,
    BMX160_GYRO_500DPS  = 500,
    BMX160_GYRO_1000DPS = 1000,
    BMX160_GYRO_2000DPS = 2000
} BMX160_GyroRange_t;

typedef enum {
    BMX160_ODR_25HZ   = 0x06,
    BMX160_ODR_50HZ   = 0x07,
    BMX160_ODR_100HZ  = 0x08,
    BMX160_ODR_200HZ  = 0x09,
    BMX160_ODR_400HZ  = 0x0A,
    BMX160_ODR_800HZ  = 0x0B,
    BMX160_ODR_1600HZ = 0x0C
} BMX160_ODR_t;

typedef enum {
    BMX160_MAG_ODR_12_5HZ = 0x05,
    BMX160_MAG_ODR_25HZ   = 0x06,
    BMX160_MAG_ODR_50HZ   = 0x07,
    BMX160_MAG_ODR_100HZ  = 0x08
} BMX160_MagODR_t;

typedef enum {
    BMX160_LPF_OSR4   = 0x00,
    BMX160_LPF_OSR2   = 0x01,
    BMX160_LPF_NORMAL = 0x02
} BMX160_LPF_t;

typedef struct { int16_t x, y, z; } BMX160_Raw3_t;
typedef struct { float x, y, z; } BMX160_Vector3f_t;
typedef struct {
    int8_t x1, y1;
    int8_t x2, y2;
    int8_t xy2;
    uint8_t xy1;
    int16_t z2, z3, z4;
    uint16_t z1, xyz1;
} BMX160_MagTrim_t;

typedef struct {
    float bias[3];
    float A[3][3];
} BMX160_MagCal_t;

typedef struct {
    BMX160_Raw3_t mag_raw;          /* BMM150 raw (X/Y 13-bit, Z 15-bit) */
		BMX160_Vector3f_t mag_uT;
		uint8_t mag_valid;
    BMX160_Raw3_t gyro_raw;         /* signed register counts */
    BMX160_Raw3_t accel_raw;
    BMX160_Vector3f_t gyro_rps;     /* radian per second */
    BMX160_Vector3f_t accel_g;      /* g */
    uint16_t mag_hall_raw;          /* BMM150 Hall signal, for compensation */
    uint8_t mag_data_ready;
    uint32_t sensor_time_ticks;     /* 24-bit counter, nominal 25600 Hz */
} BMX160_Data_t;

typedef struct {
    /* User-owned transport configuration, set BEFORE BMX160_Init(). */
    BMX160_WriteReg_Func write_reg;
    BMX160_ReadReg_Func read_reg;
    void *handle;
    BMX160_Delay_Func mdelay;

    /* Driver-maintained state: do not set directly. */
    BMX160_AccelRange_t accel_range;
    BMX160_GyroRange_t gyro_range;
    BMX160_ODR_t odr;
    uint8_t initialized;
		BMX160_MagTrim_t mag_trim;
		uint8_t mag_trim_valid;
} BMX160_Handle_t;

/* Alias for applications already using *ctx naming like ST sensors. */
typedef BMX160_Handle_t bmx160_ctx_t;

/* Always initialize callback fields before calling Init.
 * Init verifies chip ID, resets, wakes sensors and configures the BMM150.
 * Blocking: transport callbacks and mdelay must not run in a hard ISR.
 */
BMX160_Status_t BMX160_Init(BMX160_Handle_t *dev);
BMX160_Status_t BMX160_ReadChipID(const BMX160_Handle_t *dev, uint8_t *chip_id);
BMX160_Status_t BMX160_SoftReset(BMX160_Handle_t *dev);
BMX160_Status_t BMX160_SetAccelRange(BMX160_Handle_t *dev, BMX160_AccelRange_t range);
BMX160_Status_t BMX160_SetGyroRange(BMX160_Handle_t *dev, BMX160_GyroRange_t range);
BMX160_Status_t BMX160_SetLPF(BMX160_Handle_t *dev,BMX160_LPF_t acc_lpf,BMX160_LPF_t gyr_lpf);
/* Sets accel and gyro ODR together (mag ODR configured separately). */
BMX160_Status_t BMX160_SetODR(BMX160_Handle_t *dev, BMX160_ODR_t odr);
BMX160_Status_t BMX160_SetMagODR(BMX160_Handle_t *dev,BMX160_MagODR_t odr);
/* One burst of 23 bytes, starting at register 0x04. */
BMX160_Status_t BMX160_ReadAll(const BMX160_Handle_t *dev, BMX160_Data_t *out);
/* Suspend all sensors; WakeUp re-enables and reconfigures mag. */
BMX160_Status_t BMX160_SetLowPower(BMX160_Handle_t *dev);
BMX160_Status_t BMX160_WakeUp(BMX160_Handle_t *dev);
BMX160_Status_t BMX160_LoadMagTrim(BMX160_Handle_t *dev);
BMX160_Status_t BMX160_CompensateMag(const BMX160_Handle_t *dev,BMX160_Data_t *data);

#ifdef __cplusplus
}
#endif
#endif /* BMX160_H */

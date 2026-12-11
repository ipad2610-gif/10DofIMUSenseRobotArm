#ifndef MTB_BMX160_H
#define MTB_BMX160_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "bmi160.h"
#include "bmm150.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 0 = success. Nonzero = error; Bosch driver codes are returned directly
 * except when errors originate from HAL. */
#define MTB_BMX160_OK             0
#define MTB_BMX160_ERROR_ARG     0xFF
#define MTB_BMX160_ERROR_HAL     0xFE

typedef struct {
		I2C_HandleTypeDef *hi2c;
    struct bmi160_dev sensor1;
    struct bmm150_dev sensor2;
} mtb_bmx160_t;

typedef struct {
    struct bmi160_sensor_data accel;
    struct bmi160_sensor_data gyro;
    struct bmm150_mag_data mag;
} mtb_bmx160_data_t;

typedef enum {
    MTB_BMX160_ADDRESS_DEFAULT = (0x68U << 8) | 0x10U,
    MTB_BMX160_ADDRESS_68_10   = (0x68U << 8) | 0x10U,
    MTB_BMX160_ADDRESS_68_12   = (0x68U << 8) | 0x12U,
    MTB_BMX160_ADDRESS_69_11   = (0x69U << 8) | 0x11U,
    MTB_BMX160_ADDRESS_69_13   = (0x69U << 8) | 0x13U
} mtb_bmx160_address_t;

/* TIM1 must be running with 1 MHz counter clock and ARR >= 1000. */
int32_t writeI2CReg(void *handle, uint8_t dev_addr, uint8_t reg,
                            const uint8_t *bufp, uint16_t len);
int32_t readI2CReg(void *handle, uint8_t dev_addr, uint8_t reg,
                           uint8_t *bufp, uint16_t len);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
int32_t mtb_bmx160_init_i2c(mtb_bmx160_t *obj, I2C_HandleTypeDef *hi2c,
                             mtb_bmx160_address_t address);
int32_t mtb_bmx160_config_default(mtb_bmx160_t *obj);
int32_t mtb_bmx160_read(mtb_bmx160_t *obj, mtb_bmx160_data_t *data);
struct bmi160_dev *mtb_bmx160_get_motion(mtb_bmx160_t *obj);
struct bmm150_dev *mtb_bmx160_get_geo(mtb_bmx160_t *obj);
int32_t mtb_bmx160_selftest(mtb_bmx160_t *obj);
void mtb_bmx160_free(mtb_bmx160_t *obj);

#ifdef __cplusplus
}
#endif
#endif

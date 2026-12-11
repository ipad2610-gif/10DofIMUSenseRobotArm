/* STM32F407 HAL port of Infineon sensor-orientation-bmx160.
 * Derived from Infineon mtb_bmx160.c (Apache-2.0).
 * I2C-only, polling-only, with a separate bus handle per device.
 * Copyright 2021-2022 Cypress Semiconductor Corporation (an Infineon company).
 * Modifications: STM32 HAL I2C/TIM1 integration.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "mtb_bmx160.h"
#include <stddef.h>

/* Defined by CubeMX-generated tim.c (or your application). No main.h needed. */
extern TIM_HandleTypeDef htim1;

#define BMX160_I2C_TIMEOUT_MS 1000U
#define SOFT_RESET_DELAY_US   300U

/* Bosch BMI160 driver expects a 7-bit dev_addr; STM32 HAL expects left-shifted 8-bit. */
int32_t writeI2CReg(void *handle, uint8_t dev_addr, uint8_t reg,
                            const uint8_t *bufp, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write((I2C_HandleTypeDef *)handle,
        (uint16_t)dev_addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
        (uint8_t *)bufp, len, BMX160_I2C_TIMEOUT_MS);
    return (int32_t)st;
}

int32_t readI2CReg(void *handle, uint8_t dev_addr, uint8_t reg,
                           uint8_t *bufp, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read((I2C_HandleTypeDef *)handle,
        (uint16_t)dev_addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
        bufp, len, BMX160_I2C_TIMEOUT_MS);
    return (int32_t)st;
}

/* Uses TIM1 at 1 MHz. Called only after HAL_TIM_Base_Start(&htim1).
 * Avoid assuming TIM1 counts for more than 1ms before wrapping. */
void delay_us(uint32_t us)
{
    while (us != 0U) {
        uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
        uint32_t step = (us > 1000U) ? 1000U : us;
        if (arr < step) step = arr;
        if (step == 0U) return; /* Timer configuration invalid. */
        uint32_t start = __HAL_TIM_GET_COUNTER(&htim1);
        uint32_t modulus = arr + 1U;
        while (((__HAL_TIM_GET_COUNTER(&htim1) + modulus - start) % modulus) < step) { }
        us -= step;
    }
}

void delay_ms(uint32_t ms)
{
    while (ms--) delay_us(1000U);
}

static int8_t _bmx160_i2c_write_bytes(uint8_t dev_addr, uint8_t reg_addr,
                                      uint8_t *data, uint16_t len, void *intf_ptr)
{
    if (intf_ptr == NULL) return BMI160_E_COM_FAIL;
    return (writeI2CReg(intf_ptr, dev_addr, reg_addr, data, len) == HAL_OK)
           ? BMI160_OK : BMI160_E_COM_FAIL;
}

static int8_t _bmx160_i2c_read_bytes(uint8_t dev_addr, uint8_t reg_addr,
                                     uint8_t *data, uint16_t len, void *intf_ptr)
{
    if (intf_ptr == NULL) return BMI160_E_COM_FAIL;
    return (readI2CReg(intf_ptr, dev_addr, reg_addr, data, len) == HAL_OK)
           ? BMI160_OK : BMI160_E_COM_FAIL;
}

static int8_t _bmm150_aux_read(uint8_t reg_addr, uint8_t *reg_data,
                               uint32_t len, void *intf_ptr)
{
    return bmi160_aux_read(reg_addr, reg_data, len, (struct bmi160_dev *)intf_ptr);
}

static int8_t _bmm150_aux_write(uint8_t reg_addr, uint8_t *reg_data,
                                uint32_t len, void *intf_ptr)
{
    return bmi160_aux_write(reg_addr, reg_data, len, (struct bmi160_dev *)intf_ptr);
}

static void delay_ms_wrapper(uint32_t ms) { delay_ms(ms); }
static void delay_us_wrapper(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    delay_us(period);
}

static int32_t _mtb_bmx160_init_common(mtb_bmx160_t *obj, uint8_t bmm_addr)
{
    int8_t status;
    obj->sensor1.aux_cfg.aux_i2c_addr = bmm_addr;
    obj->sensor1.aux_cfg.aux_sensor_enable = BMI160_ENABLE;
    obj->sensor1.aux_cfg.manual_enable = BMI160_ENABLE;
    obj->sensor1.aux_cfg.aux_rd_burst_len = BMI160_AUX_READ_LEN_2;
    obj->sensor2.intf = BMM150_I2C_INTF;
    obj->sensor2.read = (bmm150_read_fptr_t)_bmm150_aux_read;
    obj->sensor2.write = (bmm150_write_fptr_t)_bmm150_aux_write;
    obj->sensor2.delay_us = delay_us_wrapper;
    obj->sensor2.intf_ptr = &(obj->sensor1);

    status = bmi160_init(&(obj->sensor1));
    if (status != BMI160_OK) return status;
    delay_us(SOFT_RESET_DELAY_US);
    status = bmi160_aux_init(&(obj->sensor1));
    if (status != BMI160_OK) return status;
    status = bmm150_init(&(obj->sensor2));
    if (status != BMM150_OK) return status;
    return mtb_bmx160_config_default(obj);
}

int32_t mtb_bmx160_init_i2c(mtb_bmx160_t *obj, I2C_HandleTypeDef *hi2c,
                             mtb_bmx160_address_t address)
{
    if (obj == NULL || hi2c == NULL) return MTB_BMX160_ERROR_ARG;
    obj->hi2c = hi2c;
    obj->sensor1.id = (uint8_t)(address >> 8);
    obj->sensor1.intf = BMI160_I2C_INTF;
    obj->sensor1.intf_ptr = hi2c;
    obj->sensor1.read = NULL;
    obj->sensor1.write = NULL;
    obj->sensor1.read_ctx = _bmx160_i2c_read_bytes;
    obj->sensor1.write_ctx = _bmx160_i2c_write_bytes;
    obj->sensor1.delay_ms = delay_ms_wrapper;

    int32_t status = _mtb_bmx160_init_common(obj, (uint8_t)(address & 0xFFU));
    if (status != MTB_BMX160_OK) mtb_bmx160_free(obj);
    return status;
}

int32_t mtb_bmx160_config_default(mtb_bmx160_t *obj)
{
    if (obj == NULL) return MTB_BMX160_ERROR_ARG;
    obj->sensor1.accel_cfg.odr   = BMI160_ACCEL_ODR_1600HZ;
    obj->sensor1.accel_cfg.range = BMI160_ACCEL_RANGE_4G;
    obj->sensor1.accel_cfg.bw    = BMI160_ACCEL_BW_NORMAL_AVG4;
    obj->sensor1.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;
    obj->sensor1.gyro_cfg.odr    = BMI160_GYRO_ODR_1600HZ;
    obj->sensor1.gyro_cfg.range  = BMI160_GYRO_RANGE_1000_DPS;
    obj->sensor1.gyro_cfg.bw     = BMI160_GYRO_BW_NORMAL_MODE;
    obj->sensor1.gyro_cfg.power  = BMI160_GYRO_NORMAL_MODE;

    int8_t status = bmi160_set_sens_conf(&(obj->sensor1));
    if (status != BMI160_OK) return status;
    struct bmm150_settings bmm_settings = {0};
    bmm_settings.pwr_mode = BMM150_POWERMODE_FORCED;
    bmm_settings.preset_mode = BMM150_PRESETMODE_REGULAR;
    status = bmm150_set_presetmode(&bmm_settings, &(obj->sensor2));
    if (status != BMM150_OK) return status;
    status = bmm150_set_op_mode(&bmm_settings, &(obj->sensor2));
    if (status != BMM150_OK) return status;
    uint8_t aux_addr = 0x42;
    obj->sensor1.aux_cfg.aux_odr = 8;
    status = bmi160_config_aux_mode(&(obj->sensor1));
    if (status != BMI160_OK) return status;
    return bmi160_set_aux_auto_mode(&aux_addr, &(obj->sensor1));
}

int32_t mtb_bmx160_read(mtb_bmx160_t *obj, mtb_bmx160_data_t *sensor_data)
{
    if (obj == NULL || sensor_data == NULL) return MTB_BMX160_ERROR_ARG;
    int8_t status = bmi160_get_sensor_data(
        BMI160_ACCEL_SEL | BMI160_GYRO_SEL | BMI160_TIME_SEL,
        &(sensor_data->accel), &(sensor_data->gyro), &(obj->sensor1));
    if (status != BMI160_OK) return status;
    uint8_t mag_data[8];
    status = bmi160_read_aux_data_auto_mode(mag_data, &(obj->sensor1));
    if (status != BMI160_OK) return status;
    return bmm150_aux_mag_data(mag_data, &(sensor_data->mag), &(obj->sensor2));
}

struct bmi160_dev *mtb_bmx160_get_motion(mtb_bmx160_t *obj)
{
    return obj ? &(obj->sensor1) : NULL;
}

struct bmm150_dev *mtb_bmx160_get_geo(mtb_bmx160_t *obj)
{
    return obj ? &(obj->sensor2) : NULL;
}

int32_t mtb_bmx160_selftest(mtb_bmx160_t *obj)
{
    if (obj == NULL) return MTB_BMX160_ERROR_ARG;
    int8_t status = bmi160_perform_self_test(BMI160_ACCEL_SEL, &(obj->sensor1));
    delay_us(SOFT_RESET_DELAY_US);
    if (status != BMI160_OK) return status;
    status = bmi160_perform_self_test(BMI160_GYRO_SEL, &(obj->sensor1));
    delay_us(SOFT_RESET_DELAY_US);
    if (status != BMI160_OK) return status;
    status = bmi160_aux_init(&(obj->sensor1));
    if (status != BMI160_OK) return status;
    return bmm150_perform_self_test(BMM150_SELF_TEST_NORMAL, &(obj->sensor2));
}

void mtb_bmx160_free(mtb_bmx160_t *obj)
{
    if (obj == NULL) return;
    obj->hi2c = NULL;
    obj->sensor1.intf_ptr = NULL;
}

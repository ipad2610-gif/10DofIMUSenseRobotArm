/* Platform-independent BMX160 C driver. Original project (MIT):
 * https://github.com/DFRobot/DFRobot_BMX160
 */
#include "BMX160.h"
#include "stddef.h"

static BMX160_Status_t validate_io(const BMX160_Handle_t *dev)
{
    if (dev == NULL) return BMX160_E_NULL_PTR;
    if ((dev->write_reg == NULL) || (dev->read_reg == NULL) ||
        (dev->mdelay == NULL) || (dev->handle == NULL)) return BMX160_E_CALLBACK;
    return BMX160_OK;
}

static BMX160_Status_t write_u8(const BMX160_Handle_t *dev,
                                uint8_t reg, uint8_t value)
{
    if (dev == NULL) return BMX160_E_NULL_PTR;
    if ((dev->write_reg == NULL) || (dev->handle == NULL)) return BMX160_E_CALLBACK;
    return (dev->write_reg(dev->handle, reg, &value, 1U) == 0) ? BMX160_OK : BMX160_E_IO_WRITE;
}

static BMX160_Status_t read_bytes(const BMX160_Handle_t *dev, uint8_t reg,
                                  uint8_t *dst, uint16_t count)
{
    if ((dev == NULL) || (dst == NULL)) return BMX160_E_NULL_PTR;
    if (count == 0U) return BMX160_E_INVALID_PARAM;
    if ((dev->read_reg == NULL) || (dev->handle == NULL)) return BMX160_E_CALLBACK;
    return (dev->read_reg(dev->handle, reg, dst, count) == 0)
               ? BMX160_OK : BMX160_E_IO_READ;
}

/* BMM150 auxiliary interface: manual write via MAG_IF_3 / MAG_IF_2. */
static BMX160_Status_t mag_write_reg(const BMX160_Handle_t *dev,
                                     uint8_t mag_reg, uint8_t value)
{
    BMX160_Status_t st = write_u8(dev, REG_MAG_IF_3, value);
    if (st != BMX160_OK) return st;
    st = write_u8(dev, REG_MAG_IF_2, mag_reg);
    if (st != BMX160_OK) return st;
    dev->mdelay(3U);
    return BMX160_OK;
}

static BMX160_Status_t mag_aux_read8(BMX160_Handle_t *dev,uint8_t bmm_reg, uint8_t out[8])
{
    uint8_t status;
    BMX160_Status_t rc;

    // MAG_IF[1]: trigger indirect read
    rc = write_u8(dev, 0x4D, bmm_reg);
    if (rc != BMX160_OK) return rc;
    dev->mdelay(2);
    // STATUS bit 2: mag_man_op
    for (uint8_t i = 0; i < 10; i++)
    {
        rc = read_bytes(dev, 0x1B, &status, 1);
        if (rc != BMX160_OK) return rc;
        if ((status & 0x04U) == 0U) return read_bytes(dev, 0x04, out, 8);
        dev->mdelay(1);
    }
    return BMX160_E_TIMEOUT;
}

static int8_t mag_s8(uint8_t x)
{
    return (int8_t)((x & 0x80U)? ((int16_t)x - 256): (int16_t)x);
}

static int16_t mag_s16(uint8_t lo, uint8_t hi)
{
    uint16_t u = (uint16_t)lo |((uint16_t)hi << 8);
    return (int16_t)((u & 0x8000U)? ((int32_t)u - 65536): (int32_t)u);
}

static uint16_t mag_u16(uint8_t lo, uint8_t hi)
{
    return (uint16_t)lo | ((uint16_t)hi << 8);
}
static int16_t signed_n(uint16_t raw, uint8_t bits)
{
    const uint32_t sign = (uint32_t)1U << (bits - 1U);
    const uint32_t full = (uint32_t)1U << bits;
    const uint32_t mask = full - 1U;
    uint32_t v = ((uint32_t)raw) & mask;
    return (int16_t)((v & sign) ? ((int32_t)v - (int32_t)full) : (int32_t)v);
}

static int16_t little_endian_i16(uint8_t lo, uint8_t hi)
{
    return signed_n((uint16_t)(((uint16_t)hi << 8U) | lo), 16U);
}

BMX160_Status_t BMX160_ReadChipID(const BMX160_Handle_t *dev, uint8_t *chip_id)
{
    return read_bytes(dev, REG_CHIP_ID, chip_id, 1U);
}

BMX160_Status_t BMX160_SoftReset(BMX160_Handle_t *dev)
{
    BMX160_Status_t st = validate_io(dev);
    if (st != BMX160_OK) return st;
    st = write_u8(dev, REG_CMD, CMD_SOFT_RESET);
    if (st != BMX160_OK) return st;
    dev->initialized = 0U;
		dev->mag_trim_valid = 0U;
    dev->mdelay(20U);
    dev->accel_range = BMX160_ACCEL_4G;
    dev->gyro_range = BMX160_GYRO_1000DPS;
    dev->odr = BMX160_ODR_800HZ;
    return BMX160_OK;
}

BMX160_Status_t BMX160_SetAccelRange(BMX160_Handle_t *dev, BMX160_AccelRange_t range)
{
    uint8_t value;
    BMX160_Status_t st;
    if (dev == NULL) return BMX160_E_NULL_PTR;
    switch (range) {
        case BMX160_ACCEL_2G:  value = 0x03U; break;
        case BMX160_ACCEL_4G:  value = 0x05U; break;
        case BMX160_ACCEL_8G:  value = 0x08U; break;
        case BMX160_ACCEL_16G: value = 0x0CU; break;
        default: return BMX160_E_INVALID_PARAM;
    }
    st = write_u8(dev, REG_ACC_RANGE, value);
    if (st == BMX160_OK) dev->accel_range = range;
    return st;
}

BMX160_Status_t BMX160_SetGyroRange(BMX160_Handle_t *dev, BMX160_GyroRange_t range)
{
    uint8_t value;
    BMX160_Status_t st;
    if (dev == NULL) return BMX160_E_NULL_PTR;
    switch (range) {
        case BMX160_GYRO_2000DPS: value = 0x00U; break;
        case BMX160_GYRO_1000DPS: value = 0x01U; break;
        case BMX160_GYRO_500DPS:  value = 0x02U; break;
        case BMX160_GYRO_250DPS:  value = 0x03U; break;
        case BMX160_GYRO_125DPS:  value = 0x04U; break;
        default: return BMX160_E_INVALID_PARAM;
    }
    st = write_u8(dev, REG_GYR_RANGE, value);
    if (st == BMX160_OK) dev->gyro_range = range;
    return st;
}

BMX160_Status_t BMX160_SetODR(BMX160_Handle_t *dev, BMX160_ODR_t odr)
{
    if (dev == NULL) return BMX160_E_NULL_PTR;
    if (odr < BMX160_ODR_25HZ || odr > BMX160_ODR_1600HZ)return BMX160_E_INVALID_PARAM;
    uint8_t conf;
    BMX160_Status_t st;

    // Accelerometer
    st = read_bytes(dev, REG_ACC_CONF, &conf, 1);
    if (st != BMX160_OK) return st;
    conf = (conf & 0xF0U) | (uint8_t)odr;
    st = write_u8(dev, REG_ACC_CONF, conf);
    if (st != BMX160_OK) return st;

    // Gyroscope
    st = read_bytes(dev, REG_GYR_CONF, &conf, 1);
    if (st != BMX160_OK) return st;
    conf = (conf & 0xF0U) | (uint8_t)odr;
    st = write_u8(dev, REG_GYR_CONF, conf);
    if (st == BMX160_OK)
        dev->odr = odr;

    return st;
}
BMX160_Status_t BMX160_SetMagODR(BMX160_Handle_t *dev,BMX160_MagODR_t odr)
{
	if (dev == NULL)
			return BMX160_E_NULL_PTR;

	if (dev->write_reg == NULL)
			return BMX160_E_CALLBACK;

	if (odr < BMX160_MAG_ODR_12_5HZ ||
			odr > BMX160_MAG_ODR_100HZ)
			return BMX160_E_INVALID_PARAM;

	return write_u8(dev, 0x44, (uint8_t)odr);
}

BMX160_Status_t BMX160_SetLPF(BMX160_Handle_t *dev,BMX160_LPF_t acc_lpf,BMX160_LPF_t gyr_lpf)
{
		uint8_t reg;
		if (dev == NULL) return BMX160_E_NULL_PTR;
		if (dev->read_reg == NULL ||dev->write_reg == NULL)
				return BMX160_E_CALLBACK;
		if (acc_lpf > BMX160_LPF_NORMAL ||gyr_lpf > BMX160_LPF_NORMAL)
				return BMX160_E_INVALID_PARAM;
		if (dev->read_reg(dev->handle, 0x40,&reg, 1) != 0)return BMX160_E_IO_READ;
		reg = (reg & 0x0F) |((uint8_t)acc_lpf << 4);
		if (dev->write_reg(dev->handle, 0x40,&reg, 1) != 0) return BMX160_E_IO_WRITE;
		if (dev->read_reg(dev->handle, 0x42,&reg, 1) != 0)
				return BMX160_E_IO_READ;
		reg = (reg & 0x0F) |((uint8_t)gyr_lpf << 4);
		if (dev->write_reg(dev->handle, 0x42,&reg, 1) != 0)
				return BMX160_E_IO_WRITE;
		return BMX160_OK;
}
static BMX160_Status_t mag_configure(const BMX160_Handle_t *dev)
{
    BMX160_Status_t st;

    // Enable manual mode
    st = write_u8(dev, REG_MAG_IF_0, 0x80U);
    if (st != BMX160_OK) return st;
    dev->mdelay(50U);

    // BMM150 power on
    st = mag_write_reg(dev, 0x4B, 0x01);
    if (st != BMX160_OK) return st;
    dev->mdelay(10U);

    // Regular preset
    st = mag_write_reg(dev, 0x51, 0x04);
    if (st != BMX160_OK) return st;

    st = mag_write_reg(dev, 0x52, 0x0E);
    if (st != BMX160_OK) return st;

    // BMM150 forced mode
    st = mag_write_reg(dev, 0x4C, 0x02);
    if (st != BMX160_OK) return st;

    // Configure automatic forced measurements
    st = write_u8(dev, REG_MAG_IF_3, 0x02);
    if (st != BMX160_OK) return st;

    st = write_u8(dev, REG_MAG_IF_2, 0x4C);
    if (st != BMX160_OK) return st;

    st = write_u8(dev, REG_MAG_IF_1, 0x42);
    if (st != BMX160_OK) return st;

    // 25 Hz magnetometer ODR
    st = write_u8(dev, REG_MAG_CONF,BMX160_MAG_ODR_25HZ);
    if (st != BMX160_OK) return st;

    st = write_u8(dev, REG_MAG_IF_0, 0x03);
    if (st != BMX160_OK) return st;

    st = write_u8(dev, REG_CMD, 0x1A);
    if (st != BMX160_OK) return st;

    dev->mdelay(50U);
    return BMX160_OK;
}
BMX160_Status_t BMX160_Init(BMX160_Handle_t *dev)
{
    uint8_t chip_id = 0U;
    BMX160_Status_t st = validate_io(dev);
    if (st != BMX160_OK) return st;
    dev->initialized = 0U;

    /* Reading CHIP_ID serves as an I2C device-presence check. */
//    st = BMX160_ReadChipID(dev, &chip_id);
//    if (st != BMX160_OK) return st;
//    if (chip_id != BMX160_CHIP_ID_VALUE) return BMX160_E_CHIP_ID;

    st = BMX160_SoftReset(dev);
    if (st != BMX160_OK) return st;
    st = BMX160_ReadChipID(dev, &chip_id);
    if (st != BMX160_OK) return st;
    if (chip_id != BMX160_CHIP_ID_VALUE) return BMX160_E_CHIP_ID;

    st = write_u8(dev, REG_CMD, CMD_ACC_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(50U);
    st = write_u8(dev, REG_CMD, CMD_GYR_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(100U);
    st = write_u8(dev, REG_CMD, CMD_MAG_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(10U);

    st = BMX160_SetAccelRange(dev, BMX160_ACCEL_4G);
    if (st != BMX160_OK) return st;
    st = BMX160_SetGyroRange(dev, BMX160_GYRO_1000DPS);
    if (st != BMX160_OK) return st;
    st = BMX160_SetODR(dev, BMX160_ODR_400HZ);
    if (st != BMX160_OK) return st;
    st = mag_configure(dev);
    if (st == BMX160_OK) dev->initialized = 1U;
    return st;
}

BMX160_Status_t BMX160_ReadAll(const BMX160_Handle_t *dev, BMX160_Data_t *out)
{
    uint8_t b[23];
    BMX160_Data_t tmp = {0};
    BMX160_Status_t st;
    if ((dev == NULL) || (out == NULL)) return BMX160_E_NULL_PTR;
    if (dev->initialized == 0U) return BMX160_E_NOT_INITIALIZED;
    st = read_bytes(dev, REG_MAG_DATA, b, (uint16_t)sizeof(b));
    if (st != BMX160_OK) return st;

    /* BMM150: signed 13-bit X/Y, signed 15-bit Z. */
    tmp.mag_raw.x = signed_n((uint16_t)(((uint16_t)b[1] << 5U) | (b[0] >> 3U)), 13U);
    tmp.mag_raw.y = signed_n((uint16_t)(((uint16_t)b[3] << 5U) | (b[2] >> 3U)), 13U);
    tmp.mag_raw.z = signed_n((uint16_t)(((uint16_t)b[5] << 7U) | (b[4] >> 1U)), 15U);
    tmp.mag_hall_raw = (uint16_t)(((uint16_t)b[7] << 6U) | (b[6] >> 2U));
    tmp.mag_data_ready = (uint8_t)(b[6] & 0x01U);
		BMX160_Status_t mag_rc = BMX160_CompensateMag(dev, &tmp);
		if (mag_rc != BMX160_OK)
		{
				tmp.mag_valid = 0;
				return mag_rc;
		}
    tmp.gyro_raw.x = little_endian_i16(b[8], b[9]);
    tmp.gyro_raw.y = little_endian_i16(b[10], b[11]);
    tmp.gyro_raw.z = little_endian_i16(b[12], b[13]);
    tmp.accel_raw.x = little_endian_i16(b[14], b[15]);
    tmp.accel_raw.y = little_endian_i16(b[16], b[17]);
    tmp.accel_raw.z = little_endian_i16(b[18], b[19]);

    tmp.gyro_rps.x = (float)tmp.gyro_raw.x * (float)dev->gyro_range / 32768.0f;
		tmp.gyro_rps.x *= 0.0174533f;
    tmp.gyro_rps.y = (float)tmp.gyro_raw.y * (float)dev->gyro_range / 32768.0f;
		tmp.gyro_rps.y *= 0.0174533f;
    tmp.gyro_rps.z = (float)tmp.gyro_raw.z * (float)dev->gyro_range / 32768.0f;
		tmp.gyro_rps.z *= 0.0174533f;
    tmp.accel_g.x = (float)tmp.accel_raw.x * (float)dev->accel_range / 32768.0f;
    tmp.accel_g.y = (float)tmp.accel_raw.y * (float)dev->accel_range / 32768.0f;
    tmp.accel_g.z = (float)tmp.accel_raw.z * (float)dev->accel_range / 32768.0f;

    tmp.sensor_time_ticks = (uint32_t)b[20] |
                            ((uint32_t)b[21] << 8U) |
                            ((uint32_t)b[22] << 16U);
    *out = tmp;  /* Assign only after complete, successful read. */
    return BMX160_OK;
}

BMX160_Status_t BMX160_SetLowPower(BMX160_Handle_t *dev)
{
    BMX160_Status_t st = validate_io(dev);
    if (st != BMX160_OK) return st;
    st = write_u8(dev, REG_CMD, CMD_MAG_SUSPEND);
    if (st != BMX160_OK) return st;
    /* Once any sensor is suspended, data is no longer a complete live sample. */
    dev->initialized = 0U;
    dev->mdelay(10U);
    st = write_u8(dev, REG_CMD, CMD_GYR_SUSPEND);
    if (st != BMX160_OK) return st;
    dev->mdelay(10U);
    st = write_u8(dev, REG_CMD, CMD_ACC_SUSPEND);
    if (st != BMX160_OK) return st;
    dev->mdelay(10U);
    dev->initialized = 0U;
    return BMX160_OK;
}

BMX160_Status_t BMX160_WakeUp(BMX160_Handle_t *dev)
{
    BMX160_Status_t st = validate_io(dev);
    if (st != BMX160_OK) return st;
    dev->initialized = 0U;
    st = write_u8(dev, REG_CMD, CMD_ACC_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(50U);
    st = write_u8(dev, REG_CMD, CMD_GYR_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(100U);
    st = write_u8(dev, REG_CMD, CMD_MAG_NORMAL);
    if (st != BMX160_OK) return st;
    dev->mdelay(10U);
    st = mag_configure(dev);
    if (st == BMX160_OK) dev->initialized = 1U;
    return st;
}
BMX160_Status_t BMX160_LoadMagTrim(BMX160_Handle_t *dev)
{
    if (dev == NULL) return BMX160_E_NULL_PTR;

    if (!dev->read_reg || !dev->write_reg || !dev->mdelay) return BMX160_E_CALLBACK;

    uint8_t buf[24];
    uint8_t id[8];
    BMX160_MagTrim_t t = {0};
    BMX160_Status_t rc, r;
    dev->mag_trim_valid = 0;
    // Enable MAG interface normal power mode
    rc = write_u8(dev, 0x7E, 0x19);
    if (rc != BMX160_OK) return rc;
    dev->mdelay(2);
    // Manual mode, 8-byte burst
    rc = write_u8(dev, 0x4C, 0x83);
    if (rc != BMX160_OK) goto restore;
    // Check BMM150 CHIP_ID = 0x32
    rc = mag_aux_read8(dev, 0x40, id);
    if (rc != BMX160_OK) goto restore;
    if (id[0] != 0x32U)
    {
        rc = BMX160_E_CHIP_ID;
        goto restore;
    }
    // Read BMM150 factory trim registers
    for (uint8_t i = 0; i < 3; i++)
    {
        rc = mag_aux_read8( dev, (uint8_t)(0x5D + 8*i), &buf[8*i]);
        if (rc != BMX160_OK) goto restore;
    }
    // Decode trim registers
    t.x1   = mag_s8(buf[0]);    // 0x5D
    t.y1   = mag_s8(buf[1]);    // 0x5E

    t.z4   = mag_s16(buf[5], buf[6]); // 0x62
    t.x2   = mag_s8(buf[7]);          // 0x64
    t.y2   = mag_s8(buf[8]);          // 0x65

    t.z2   = mag_s16(buf[11], buf[12]); // 0x68
    t.z1   = mag_u16(buf[13], buf[14]); // 0x6A

    t.xyz1 = (uint16_t)
             (mag_u16(buf[15], buf[16]) & 0x7FFFU);

    t.z3   = mag_s16(buf[17], buf[18]); // 0x6E
    t.xy2  = mag_s8(buf[19]);           // 0x70
    t.xy1  = buf[20];                   // 0x71

    if (!t.xyz1 || !t.z1 || !t.z2) rc = BMX160_E_MAG_TRIM;

restore:
    // Restore BMX160 automatic magnetometer read
    r = write_u8(dev, 0x4F, 0x02);
    if (rc == BMX160_OK) rc = r;

    r = write_u8(dev, 0x4E, 0x4C);
    if (rc == BMX160_OK) rc = r;

    r = write_u8(dev, 0x4D, 0x42);
    if (rc == BMX160_OK) rc = r;

    // Data mode, 8-byte burst
    r = write_u8(dev, 0x4C, 0x03);
    if (rc == BMX160_OK) rc = r;

    // MAG interface low power mode
    r = write_u8(dev, 0x7E, 0x1A);
    if (rc == BMX160_OK) rc = r;

    if (rc == BMX160_OK)
    {
        dev->mag_trim = t;
        dev->mag_trim_valid = 1;
    }
    return rc;
}

BMX160_Status_t BMX160_CompensateMag(const BMX160_Handle_t *dev, BMX160_Data_t *data)
{
    if (!dev || !data) return BMX160_E_NULL_PTR;
    data->mag_valid = 0;
    if (!dev->mag_trim_valid) return BMX160_E_MAG_TRIM;
	
    const BMX160_MagTrim_t *t = &dev->mag_trim;
	
    int16_t x = data->mag_raw.x;
    int16_t y = data->mag_raw.y;
    int16_t z = data->mag_raw.z;
    uint16_t h = data->mag_hall_raw;

    // BMM150 ADC overflow values
    if (x == -4096 || y == -4096 || z == -16384 || h == 0)return BMX160_E_MAG_OVERFLOW;
    if (!t->xyz1 || !t->z1 || !t->z2) return BMX160_E_MAG_TRIM;

    // Common XY compensation terms
    float q = (float)t->xyz1 * 16384.0f / (float)h - 16384.0f;
    float k = (float)t->xy2 *(q * q / 268435456.0f);
    k += q * (float)t->xy1 / 16384.0f;
    k += 256.0f;
    // Compensate X
    float mx = ((float)x * k *((float)t->x2 + 160.0f) / 8192.0f +(float)t->x1 * 8.0f) / 16.0f;
    // Compensate Y
    float my = ((float)y * k *((float)t->y2 + 160.0f) /8192.0f + (float)t->y1 * 8.0f) / 16.0f;
    // Compensate Z
    float den = (float)t->z2 + (float)t->z1 * (float)h / 32768.0f;
    if (den > -1.0e-6f && den < 1.0e-6f) return BMX160_E_MAG_TRIM;
    float mz = (((float)z - (float)t->z4) * 131072.0f - (float)t->z3 * ((float)h - (float)t->xyz1)) / (den * 64.0f);

    data->mag_uT.x = mx;
    data->mag_uT.y = my;
    data->mag_uT.z = mz;

    data->mag_valid = 1;

    return BMX160_OK;
}
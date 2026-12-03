#include "mpu6050.h"

#include <errno.h>
#include <string.h>

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I 0x75

#define GYRO_LSB_PER_DPS 65.5f    /* ±500 °/s */
#define ACCEL_LSB_PER_G 16384.0f  /* ±2 g */
#define DEG2RAD 0.017453292519943295f
#define G0 9.80665f

void mpu6050_init(mpu6050_t *m, const mpu_transport_t *t)
{
	memset(m, 0, sizeof(*m));
	m->t = *t;
}

static int wr(mpu6050_t *m, uint8_t reg, uint8_t val)
{
	return m->t.reg_write(m->t.ctx, reg, val) == 0 ? 0 : -EIO;
}

int mpu6050_configure(mpu6050_t *m)
{
	uint8_t who = 0;

	m->ready = false;
	m->cal_n = 0;
	if (m->t.reg_read(m->t.ctx, REG_WHO_AM_I, &who, 1) != 0) {
		return -EIO;
	}
	m->who = who;
	if (wr(m, REG_PWR_MGMT_1, 0x01) != 0 ||   /* despierta; reloj del PLL del gyro X */
	    wr(m, REG_CONFIG, 0x04) != 0 ||       /* DLPF ~21 Hz (gyro a 1 kHz interno) */
	    wr(m, REG_SMPLRT_DIV, 9) != 0 ||      /* 1 kHz / (1 + 9) = 100 Hz */
	    wr(m, REG_GYRO_CONFIG, 0x08) != 0 ||  /* ±500 °/s */
	    wr(m, REG_ACCEL_CONFIG, 0x00) != 0) { /* ±2 g */
		return -EIO;
	}
	m->ready = true;
	return 0;
}

static int16_t be16(const uint8_t *p)
{
	return (int16_t)(uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

void mpu6050_convert(const uint8_t raw[14], float gyro[3], float accel[3])
{
	for (int i = 0; i < 3; i++) {
		accel[i] = (float)be16(&raw[2 * i]) / ACCEL_LSB_PER_G * G0;
		gyro[i] = (float)be16(&raw[8 + 2 * i]) / GYRO_LSB_PER_DPS * DEG2RAD;
	}
}

int mpu6050_read(mpu6050_t *m, bno08x_data_t *out)
{
	uint8_t raw[14];
	float g[3], a[3];

	if (m->t.reg_read(m->t.ctx, REG_ACCEL_XOUT_H, raw, sizeof(raw)) != 0) {
		m->ready = false;
		return -EIO;
	}
	mpu6050_convert(raw, g, a);
	if (!m->biased) {
		if (m->cal_n == 0) {
			memset(m->cal_sum, 0, sizeof(m->cal_sum));
			m->cal_min_z = g[2];
			m->cal_max_z = g[2];
		}
		for (int i = 0; i < 3; i++) {
			m->cal_sum[i] += g[i];
		}
		m->cal_min_z = g[2] < m->cal_min_z ? g[2] : m->cal_min_z;
		m->cal_max_z = g[2] > m->cal_max_z ? g[2] : m->cal_max_z;
		if (++m->cal_n >= MPU_CAL_SAMPLES) {
			if (m->cal_max_z - m->cal_min_z > MPU_CAL_MAX_RANGE) {
				m->cal_n = 0; /* se movía: volver a medir */
				m->cal_retries++;
				return 0;
			}
			for (int i = 0; i < 3; i++) {
				m->bias[i] = m->cal_sum[i] / (float)m->cal_n;
			}
			m->biased = true;
		}
		return 0;
	}
	memset(out, 0, sizeof(*out));
	out->quat[0] = 1.0f;
	for (int i = 0; i < 3; i++) {
		out->gyro[i] = g[i] - m->bias[i];
		out->accel[i] = a[i];
	}
	out->accel_accuracy = 3;
	out->updated = BNO_UPD_GYRO | BNO_UPD_ACCEL;
	return 1;
}

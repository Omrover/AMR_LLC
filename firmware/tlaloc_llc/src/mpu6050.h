/*
 * MPU-6050 (o MPU-6500/9250) por I2C como respaldo de la BNO080 (3 dic 2026, la BNO se
 * dañó). Solo giroscopio y acelerómetro crudos: el núcleo usa el giro z en el EKF (sin
 * orientación absoluta). C portable: el transporte de registros lo pone el HAL.
 */
#ifndef TLALOC_MPU6050_H
#define TLALOC_MPU6050_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bno08x.h" /* bno08x_data_t: la misma forma de datos que entrega la BNO080 */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	void *ctx;
	int (*reg_write)(void *ctx, uint8_t reg, uint8_t val);
	int (*reg_read)(void *ctx, uint8_t reg, uint8_t *buf, size_t n);
} mpu_transport_t;

#define MPU_CAL_SAMPLES 200       /* 2 s a 100 Hz para medir el sesgo del giro */
#define MPU_CAL_MAX_RANGE 0.05f   /* rad/s (~3 °/s) de pico a pico: más = el robot se movía */

typedef struct {
	mpu_transport_t t;
	bool ready;        /* configurada desde el último error de bus */
	bool biased;       /* sesgo medido (se conserva aunque se reconfigure) */
	float bias[3];     /* rad/s */
	uint8_t who;       /* WHO_AM_I leído al configurar */
	uint16_t cal_n;
	float cal_sum[3];
	float cal_min_z;
	float cal_max_z;
	uint32_t cal_retries; /* veces que la medición del sesgo se repitió por movimiento */
} mpu6050_t;

void mpu6050_init(mpu6050_t *m, const mpu_transport_t *t);
/* Despierta y configura: 100 Hz, DLPF ~44 Hz, ±500 °/s, ±2 g. 0 o <0 (error de bus). */
int mpu6050_configure(mpu6050_t *m);
/* Lee una muestra. 1: `out` tiene giro/aceleración listos (sin sesgo); 0: midiendo el
 * sesgo (robot quieto); <0: error de bus (hay que volver a configurar). */
int mpu6050_read(mpu6050_t *m, bno08x_data_t *out);
/* 14 bytes desde ACCEL_XOUT_H (big endian) -> rad/s y m/s^2. */
void mpu6050_convert(const uint8_t raw[14], float gyro[3], float accel[3]);

#ifdef __cplusplus
}
#endif

#endif

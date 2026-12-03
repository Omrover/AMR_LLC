/* Pruebas en host del driver de la MPU-6050 (registros simulados). */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "mpu6050.h"

static int failures;
#define CHECK(c) do { if (!(c)) { failures++; printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

typedef struct {
	uint8_t regs[128];
	int fail;          /* >0: las siguientes lecturas fallan */
	float gz_dps;      /* giro z que "mide" el sensor */
	float noise_dps;   /* alterna +/- este ruido */
	int n;
} fake_t;

static void put16(uint8_t *p, int v)
{
	p[0] = (uint8_t)((v >> 8) & 0xFF);
	p[1] = (uint8_t)(v & 0xFF);
}

static int f_write(void *ctx, uint8_t reg, uint8_t val)
{
	fake_t *f = ctx;
	f->regs[reg] = val;
	return 0;
}

static int f_read(void *ctx, uint8_t reg, uint8_t *buf, size_t n)
{
	fake_t *f = ctx;

	if (f->fail > 0) {
		f->fail--;
		return -EIO;
	}
	if (reg == 0x3B) {
		float gz = f->gz_dps + ((f->n++ & 1) ? f->noise_dps : -f->noise_dps);
		put16(&f->regs[0x3B], 0);
		put16(&f->regs[0x3D], 0);
		put16(&f->regs[0x3F], 16384);                       /* 1 g en z */
		put16(&f->regs[0x43], 131);                         /* 2 °/s en x */
		put16(&f->regs[0x45], -66);                         /* ~-1 °/s en y */
		put16(&f->regs[0x47], (int)lroundf(gz * 65.5f));
	}
	memcpy(buf, &f->regs[reg], n);
	return 0;
}

int main(void)
{
	fake_t f;
	mpu6050_t m;
	mpu_transport_t t = {&f, f_write, f_read};
	bno08x_data_t d;
	int rc;

	memset(&f, 0, sizeof(f));
	f.regs[0x75] = 0x68;
	f.gz_dps = 0.5f;          /* sesgo del sensor: 0.5 °/s con el robot quieto */
	f.noise_dps = 0.1f;
	mpu6050_init(&m, &t);
	CHECK(mpu6050_configure(&m) == 0);
	CHECK(m.ready && m.who == 0x68);
	CHECK(f.regs[0x6B] == 0x01 && f.regs[0x19] == 9 && f.regs[0x1A] == 0x04);
	CHECK(f.regs[0x1B] == 0x08 && f.regs[0x1C] == 0x00);

	/* 2 s quieto: mide el sesgo y no entrega datos todavía */
	for (int i = 0; i < MPU_CAL_SAMPLES - 1; i++) {
		CHECK(mpu6050_read(&m, &d) == 0);
	}
	CHECK(mpu6050_read(&m, &d) == 0);
	CHECK(m.biased);
	CHECK(NEAR(m.bias[2], 0.5 * M_PI / 180.0, 2e-4));

	/* gira a 30 °/s: entrega el giro sin el sesgo, en rad/s */
	f.gz_dps = 30.5f;
	f.noise_dps = 0.0f;
	rc = mpu6050_read(&m, &d);
	CHECK(rc == 1);
	CHECK(NEAR(d.gyro[2], 30.0 * M_PI / 180.0, 2e-3));
	CHECK(NEAR(d.accel[2], 9.80665, 1e-3));
	CHECK(d.quat[0] == 1.0f && d.updated == (BNO_UPD_GYRO | BNO_UPD_ACCEL));

	/* error de bus: pide reconfigurar y conserva el sesgo */
	f.fail = 1;
	CHECK(mpu6050_read(&m, &d) < 0);
	CHECK(!m.ready);
	CHECK(mpu6050_configure(&m) == 0 && m.biased);
	CHECK(mpu6050_read(&m, &d) == 1);

	/* arranque con el robot moviéndose: repite la medición hasta que esté quieto */
	mpu6050_init(&m, &t);
	CHECK(mpu6050_configure(&m) == 0);
	f.gz_dps = 0.5f;
	f.noise_dps = 3.0f;       /* ±3 °/s: se mueve */
	for (int i = 0; i < MPU_CAL_SAMPLES; i++) {
		(void)mpu6050_read(&m, &d);
	}
	CHECK(!m.biased && m.cal_retries == 1);
	f.noise_dps = 0.05f;
	for (int i = 0; i < MPU_CAL_SAMPLES; i++) {
		(void)mpu6050_read(&m, &d);
	}
	CHECK(m.biased && NEAR(m.bias[2], 0.5 * M_PI / 180.0, 2e-4));

	/* conversión: signo y escala del giro */
	{
		uint8_t raw[14] = {0};
		float g[3], a[3];

		put16(&raw[12], -655);   /* -10 °/s en z */
		put16(&raw[4], -16384);  /* -1 g en z */
		mpu6050_convert(raw, g, a);
		CHECK(NEAR(g[2], -10.0 * M_PI / 180.0, 1e-4));
		CHECK(NEAR(a[2], -9.80665, 1e-3));
	}

	printf("mpu6050: %s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}

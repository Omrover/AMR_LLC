/* Configuración del núcleo a partir de Kconfig (prj.conf y boards/<board>.conf). */
#include "app_config.h"

void app_config(llc_cfg_t *cfg)
{
	llc_default_cfg(cfg);

	cfg->drive.counts_per_rev = (float)CONFIG_TLALOC_COUNTS_PER_REV;
	/* Límite por rueda: el menor entre el QPPS de las RoboClaw (3 % de margen)
	 * y la velocidad física del motorreductor (10 % de margen). */
	{
		float by_qpps = 0.97f * (float)CONFIG_TLALOC_MAX_QPPS * 6.28318530718f /
				cfg->drive.counts_per_rev;
		float by_rpm = 0.9f * (float)CONFIG_TLALOC_WHEEL_MAX_RPM * 6.28318530718f / 60.0f;

		cfg->drive.max_wheel_rad_s = by_qpps < by_rpm ? by_qpps : by_rpm;
	}
	cfg->drive.rc_serial_timeout_ds = (uint8_t)CONFIG_TLALOC_RC_SERIAL_TIMEOUT_DS;
	for (int i = 0; i < GIM_ARM_JOINTS; i++) {
		cfg->arm.pos_min[i] = -CONFIG_TLALOC_ARM_LIMIT_COUNTS;
		cfg->arm.pos_max[i] = CONFIG_TLALOC_ARM_LIMIT_COUNTS;
	}
	cfg->arm.estop_dec_rpm_s = (float)CONFIG_TLALOC_ARM_ESTOP_DEC_RPM_S;
#ifdef CONFIG_TLALOC_ESTOP_HW
	cfg->estop_trip_ms = CONFIG_TLALOC_ESTOP_TRIP_MS;
#endif
#ifdef CONFIG_TLALOC_ESTOP_AUTO_RELEASE
	cfg->estop_auto_release = true;
	cfg->estop_release_ms = CONFIG_TLALOC_ESTOP_RELEASE_MS;
#else
	cfg->estop_auto_release = false;
#endif
	cfg->drive.map[0].sign = (int8_t)CONFIG_TLALOC_SIGN_WHEEL1_FL;
	cfg->drive.map[1].sign = (int8_t)CONFIG_TLALOC_SIGN_WHEEL2_RL;
	cfg->drive.map[2].sign = (int8_t)CONFIG_TLALOC_SIGN_WHEEL3_RR;
	cfg->drive.map[3].sign = (int8_t)CONFIG_TLALOC_SIGN_WHEEL4_FR;

	cfg->imu_z_sign = IS_ENABLED(CONFIG_TLALOC_IMU_Z_DOWN) ? -1.0f : 1.0f;

	cfg->grip.travel_ms = CONFIG_TLALOC_GRIP_TRAVEL_MS;
	cfg->grip.move_duty = (float)CONFIG_TLALOC_GRIP_MOVE_DUTY_PCT / 100.0f;
	cfg->grip.stall_a = (float)CONFIG_TLALOC_GRIP_STALL_MA / 1000.0f;
	cfg->grip.stall_close_a = (float)(CONFIG_TLALOC_GRIP_STALL_CLOSE_MA > 0
					  ? CONFIG_TLALOC_GRIP_STALL_CLOSE_MA
					  : CONFIG_TLALOC_GRIP_STALL_MA) / 1000.0f;
	cfg->grip.mv_per_a = (float)CONFIG_TLALOC_ACS712_MV_PER_A_X10 / 10.0f;
}

/*
 * HAL de la Tlaloc (FRDM-A-S32K344) sobre drivers de Zephyr 4.5.
 *
 *   RoboClaw: LPUART3 a 115200 por interrupciones (sin espera activa)
 *   BNO080:   LPI2C0 a 400 kHz, INT en PTA21 (EIRQ3)
 *   Servo:    eMIOS1 ch10 (PTA27), 50 Hz
 *   ACS712:   ADC0 precisión ch0 (PTD1), 14 bits, promedio de 4
 *   FS26:     watchdog por LPSPI0 (driver nxp,fs26-wdog)
 *   Brazo:    FlexCAN0 (zephyr,canbus) a 1 Mbps, 4 GIM6010-8
 */
#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>

#include "hal.h"

LOG_MODULE_REGISTER(hal_tlaloc, LOG_LEVEL_INF);

#define USER_NODE DT_PATH(zephyr_user)

/* ------------------------------------------------------------------ RoboClaw */

/*
 * RX: FIFO de un productor (ISR) y un consumidor (hilo de control); índices
 * libres que solo escribe su dueño, tamaño potencia de 2.
 * TX: una trama a la vez (el driver espera la respuesta antes de la siguiente).
 */
#define RC_RX_SIZE 256U
static const struct device *const rc_uart = DEVICE_DT_GET(DT_ALIAS(roboclaw_uart));
static uint8_t rc_rx[RC_RX_SIZE];
static volatile uint32_t rc_rx_head; /* escribe la ISR */
static volatile uint32_t rc_rx_tail; /* escribe el hilo */
static uint8_t rc_tx[64];
static volatile uint32_t rc_tx_len;
static volatile uint32_t rc_tx_pos;
static K_SEM_DEFINE(rc_rx_sem, 0, 1);
static K_SEM_DEFINE(rc_tx_idle, 1, 1);
/* Diagnóstico (shell `rc stat`): bytes que salen y entran por la UART. */
static volatile uint32_t rc_n_tx, rc_n_rx, rc_n_drop, rc_n_err;

static void rc_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	uart_irq_update(dev);
	if (uart_err_check(dev) != 0) { /* framing/ruido/overrun: baud o nivel */
		rc_n_err++;
	}
	if (uart_irq_rx_ready(dev)) {
		uint8_t buf[16];
		int n;

		while ((n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
			rc_n_rx += (uint32_t)n;
			for (int i = 0; i < n; i++) {
				uint32_t head = rc_rx_head;

				if (head - rc_rx_tail < RC_RX_SIZE) {
					rc_rx[head % RC_RX_SIZE] = buf[i];
					rc_rx_head = head + 1U;
				} else {
					rc_n_drop++; /* lleno: se descarta */
				}
			}
		}
		k_sem_give(&rc_rx_sem);
	}
	if (uart_irq_tx_ready(dev)) {
		if (rc_tx_pos < rc_tx_len) {
			int w = uart_fifo_fill(dev, &rc_tx[rc_tx_pos], (int)(rc_tx_len - rc_tx_pos));

			if (w > 0) {
				rc_tx_pos += (uint32_t)w;
				rc_n_tx += (uint32_t)w;
			}
		} else {
			uart_irq_tx_disable(dev);
			k_sem_give(&rc_tx_idle);
		}
	}
}

static int uart_rc_write(void *ctx, const uint8_t *buf, size_t n)
{
	ARG_UNUSED(ctx);

	if (n > sizeof(rc_tx)) {
		return -EMSGSIZE;
	}
	/* 64 bytes a 115200 baud tardan ~6 ms: 20 ms es una trama atascada */
	if (k_sem_take(&rc_tx_idle, K_MSEC(20)) != 0) {
		uart_irq_tx_disable(rc_uart);
	}
	memcpy(rc_tx, buf, n);
	rc_tx_pos = 0;
	rc_tx_len = (uint32_t)n;
	uart_irq_tx_enable(rc_uart);
	return (int)n; /* contrato de rc_transport_t: bytes escritos */
}

/* Contrato de rc_transport_t (roboclaw.h): devuelve los bytes leídos, 0..n
 * (menos de n = se agotó timeout_ms). Antes devolvía 0 en éxito y la librería
 * lo tomaba como timeout: ninguna transacción con las RoboClaw salía bien. */
static int uart_rc_read(void *ctx, uint8_t *buf, size_t n, uint32_t timeout_ms)
{
	ARG_UNUSED(ctx);
	int64_t deadline = k_uptime_get() + timeout_ms;
	size_t got = 0;

	while (got < n) {
		uint32_t tail = rc_rx_tail;

		while (got < n && tail != rc_rx_head) {
			buf[got++] = rc_rx[tail % RC_RX_SIZE];
			tail++;
		}
		rc_rx_tail = tail;
		if (got >= n) {
			break;
		}
		int64_t left = deadline - k_uptime_get();

		if (left <= 0 || k_sem_take(&rc_rx_sem, K_MSEC(left)) != 0) {
			break;
		}
	}
	return (int)got;
}

static void rc_flush_rx(void *ctx)
{
	ARG_UNUSED(ctx);
	rc_rx_tail = rc_rx_head;
	k_sem_reset(&rc_rx_sem);
}

rc_transport_t hal_roboclaw_transport(void)
{
	rc_transport_t t = {uart_rc_write, uart_rc_read, rc_flush_rx, NULL};

	return t;
}

void hal_rc_stats(hal_rc_stats_t *s)
{
	s->tx_bytes = rc_n_tx;
	s->rx_bytes = rc_n_rx;
	s->rx_dropped = rc_n_drop;
	s->uart_errors = rc_n_err;
}

/* ------------------------------------------------------------- paro físico */

/* Botón NC entre 3.3 V y PTB21 con pull-down interno: cerrado = alto (normal),
 * presionado o cable roto = bajo (paro; la polaridad está en el overlay,
 * gpio_pin_get_dt() devuelve 1 = paro). Solo se lee el NIVEL en cada ciclo de
 * control: antes una interrupción enclavaba cualquier flanco y un pico de ruido
 * de microsegundos (motores o gripper arrancando) paraba el robot. El filtro de
 * tiempo está en llc_estop_input (TLALOC_ESTOP_TRIP_MS); un botón de paro real
 * queda enclavado, así que no hace falta cazar pulsos cortos. */
#define ESTOP_HW (IS_ENABLED(CONFIG_TLALOC_ESTOP_HW) && DT_NODE_HAS_PROP(USER_NODE, estop_gpios))

#if ESTOP_HW
static const struct gpio_dt_spec estop_in = GPIO_DT_SPEC_GET(USER_NODE, estop_gpios);
static bool estop_ok;
#endif

bool hal_estop_hw(void)
{
#if ESTOP_HW
	if (!estop_ok) {
		return true; /* pin sin configurar: a prueba de fallas */
	}
	return gpio_pin_get_dt(&estop_in) != 0; /* error de lectura (<0) = paro */
#else
	return false;
#endif
}

static void estop_init(void)
{
#if ESTOP_HW
	estop_ok = gpio_is_ready_dt(&estop_in) &&
		   gpio_pin_configure_dt(&estop_in, GPIO_INPUT) == 0;
	if (estop_ok) {
		LOG_INF("e-stop físico en PTB21: %s",
			gpio_pin_get_dt(&estop_in) != 0 ? "ACTIVO (botón o cable abierto)"
							: "liberado");
	} else {
		LOG_ERR("e-stop: no se pudo configurar PTB21; la base queda en paro");
	}
#endif
}

/* -------------------------------------------------------------------- BNO080 */

static const struct device *const imu_bus = DEVICE_DT_GET(DT_ALIAS(imu_i2c));
static K_SEM_DEFINE(imu_int_sem, 0, 1);

#if DT_NODE_HAS_PROP(USER_NODE, imu_int_gpios)
static const struct gpio_dt_spec imu_int = GPIO_DT_SPEC_GET(USER_NODE, imu_int_gpios);
static struct gpio_callback imu_int_cb;
static bool imu_int_ok;

static void imu_int_handler(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	k_sem_give(&imu_int_sem);
}
#endif

/* Dirección en uso: la de Kconfig, o la otra (0x4A <-> 0x4B) si hal_imu_scan solo
 * encuentra esa (SA0 en alto por un pull-up mal puesto, p. ej.). */
static volatile uint8_t imu_addr = CONFIG_TLALOC_BNO080_ADDR;

static int imu_write(void *ctx, const uint8_t *buf, size_t n)
{
	ARG_UNUSED(ctx);
	return i2c_write(imu_bus, buf, (uint32_t)n, imu_addr);
}

static int imu_read(void *ctx, uint8_t *buf, size_t n)
{
	ARG_UNUSED(ctx);
	return i2c_read(imu_bus, buf, (uint32_t)n, imu_addr);
}

uint8_t hal_imu_addr(void)
{
	return imu_addr;
}

int hal_imu_reg_write(uint8_t addr, uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(imu_bus, addr, reg, val);
}

int hal_imu_reg_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n)
{
	/* Escritura del registro y lectura por separado (STOP en medio), como el
	 * transporte de la BNO080: con i2c_burst_read (repeated start) el LPI2C0 quedaba
	 * trabado tras la primera lectura y ya nadie contestaba en el bus (3 dic 2026). */
	int rc = i2c_write(imu_bus, &reg, 1, addr);

	if (rc != 0) {
		return rc;
	}
	return i2c_read(imu_bus, buf, (uint32_t)n, addr);
}

#if DT_NODE_HAS_PROP(USER_NODE, imu_rst_gpios)
static const struct gpio_dt_spec imu_rst = GPIO_DT_SPEC_GET(USER_NODE, imu_rst_gpios);
static bool imu_rst_ok;
#endif

int hal_imu_hw_reset(void)
{
#if DT_NODE_HAS_PROP(USER_NODE, imu_rst_gpios)
	if (!imu_rst_ok) {
		return -ENODEV;
	}
	/* Salida solo durante el pulso (activo = NRST en bajo); en reposo, entrada con
	 * pull-up: la BNO tiene su propio regulador y no se le inyecta 3.3 V por NRST. */
	if (gpio_pin_configure_dt(&imu_rst, GPIO_OUTPUT_ACTIVE) != 0) {
		return -EIO;
	}
	k_msleep(10);
	(void)gpio_pin_configure_dt(&imu_rst, GPIO_INPUT | GPIO_PULL_UP);
	imu_addr = CONFIG_TLALOC_BNO080_ADDR;  /* SA0 se vuelve a leer al arrancar */
	return 0;
#else
	return -ENOTSUP;
#endif
}

int hal_imu_scan(char *out, size_t out_size)
{
	size_t len = 0;
	int found = 0;
	bool cur = false, other = false;
	uint8_t alt = (imu_addr == 0x4A) ? 0x4B : 0x4A;

	if (out_size > 0U) {
		out[0] = '\0';
	}
	if (!device_is_ready(imu_bus)) {
		return -ENODEV;
	}
	for (uint8_t a = 0x08; a <= 0x77; a++) {
		uint8_t b;

		/* leer 1 byte: la BNO080 contesta con su encabezado SHTP; otros chips, lo que
		 * tengan. Solo importa si hay ACK de la dirección. */
		if (i2c_read(imu_bus, &b, 1, a) != 0) {
			continue;
		}
		found++;
		cur = cur || (a == imu_addr);
		other = other || (a == alt);
		if (len + 6U < out_size) {
			len += (size_t)snprintk(&out[len], out_size - len, "0x%02x ", a);
		}
	}
	if (!cur && other) {
		imu_addr = alt;
	}
	return found;
}

bno_transport_t hal_imu_transport(void)
{
	bno_transport_t t = {imu_write, imu_read, NULL};

	return t;
}

void hal_imu_wait(int32_t timeout_ms)
{
#if DT_NODE_HAS_PROP(USER_NODE, imu_int_gpios)
	if (imu_int_ok && gpio_pin_get_dt(&imu_int) > 0) {
		return; /* INT ya activo: hay datos pendientes */
	}
#endif
	(void)k_sem_take(&imu_int_sem, K_MSEC(timeout_ms));
}

/* ------------------------------------------------- DRV8833 del gripper y ACS712 */

static const struct pwm_dt_spec grip_in1 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, grip_in1);
static const struct pwm_dt_spec grip_in2 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, grip_in2);
static const struct gpio_dt_spec grip_nsleep = GPIO_DT_SPEC_GET(USER_NODE, grip_nsleep_gpios);
static const struct gpio_dt_spec grip_nfault = GPIO_DT_SPEC_GET(USER_NODE, grip_fault_gpios);
static struct gpio_callback grip_fault_cb;
static atomic_t grip_fault_edge;
static bool grip_ok;
static bool grip_fault_ok;
static const struct adc_dt_spec acs712 = ADC_DT_SPEC_GET_BY_IDX(USER_NODE, 0);
static bool adc_ok;

static void grip_fault_handler(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	atomic_set(&grip_fault_edge, 1);
}

/*
 * duty > 0 cierra: "forward" del DRV8833 con decaimiento lento (IN1 alto, IN2 con
 * PWM; el motor se energiza mientras IN2 está bajo). duty < 0 abre ("reverse":
 * IN2 alto, IN1 con PWM). duty 0 despierto = ambos altos = freno. sleep: nSLEEP
 * bajo y entradas en 0 (salidas en alta impedancia, motor suelto).
 */
static int grip_drive(void *ctx, float duty, bool sleep)
{
	ARG_UNUSED(ctx);
	uint32_t period = grip_in1.period;
	uint32_t low;
	int rc;

	if (!grip_ok) {
		return -ENODEV;
	}
	if (sleep) {
		rc = pwm_set_pulse_dt(&grip_in1, 0);
		rc |= pwm_set_pulse_dt(&grip_in2, 0);
		rc |= gpio_pin_set_dt(&grip_nsleep, 0);
		return rc;
	}
	if (IS_ENABLED(CONFIG_TLALOC_GRIP_INVERT)) {
		duty = -duty;
	}
	duty = CLAMP(duty, -1.0f, 1.0f);
	low = (uint32_t)((float)period * (1.0f - fabsf(duty)));
	rc = gpio_pin_set_dt(&grip_nsleep, 1);
	if (duty >= 0.0f) {
		rc |= pwm_set_pulse_dt(&grip_in1, period);
		rc |= pwm_set_pulse_dt(&grip_in2, low);
	} else {
		rc |= pwm_set_pulse_dt(&grip_in2, period);
		rc |= pwm_set_pulse_dt(&grip_in1, low);
	}
	return rc;
}

static bool grip_fault(void *ctx)
{
	ARG_UNUSED(ctx);
	bool edge = atomic_set(&grip_fault_edge, 0) != 0;

	return grip_fault_ok && (edge || gpio_pin_get_dt(&grip_nfault) > 0);
}

static int drv8833_init(void)
{
	grip_ok = pwm_is_ready_dt(&grip_in1) && pwm_is_ready_dt(&grip_in2) &&
		  gpio_is_ready_dt(&grip_nsleep) &&
		  gpio_pin_configure_dt(&grip_nsleep, GPIO_OUTPUT_INACTIVE) == 0;
	if (!grip_ok) {
		LOG_ERR("DRV8833 del gripper no disponible (PWM o nSLEEP)");
		return -ENODEV;
	}
	grip_fault_ok = gpio_is_ready_dt(&grip_nfault) &&
			gpio_pin_configure_dt(&grip_nfault, GPIO_INPUT) == 0;
	if (grip_fault_ok &&
	    gpio_pin_interrupt_configure_dt(&grip_nfault, GPIO_INT_EDGE_TO_ACTIVE) == 0) {
		gpio_init_callback(&grip_fault_cb, grip_fault_handler, BIT(grip_nfault.pin));
		(void)gpio_add_callback(grip_nfault.port, &grip_fault_cb);
	}
	if (!grip_fault_ok) {
		LOG_WRN("nFAULT del DRV8833 (PTE2) no disponible");
	}
	return 0;
}

static int adc_read_mv(void *ctx, float *mv)
{
	ARG_UNUSED(ctx);
	int16_t raw;
	int32_t val;
	struct adc_sequence seq = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};

	if (!adc_ok || adc_sequence_init_dt(&acs712, &seq) != 0 || adc_read_dt(&acs712, &seq) != 0) {
		return -EIO;
	}
	val = raw;
	if (adc_raw_to_millivolts_dt(&acs712, &val) != 0) {
		return -EIO;
	}
	*mv = (float)val;
	return 0;
}

llc_io_t hal_io(void)
{
	llc_io_t io = {grip_drive, adc_read_mv, grip_fault, NULL};

	return io;
}

/* ------------------------------------------------------------------- FS26 */

#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(watchdog0)) && defined(CONFIG_TLALOC_FS26_WATCHDOG)
static const struct device *const wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static int wdt_channel = -1;
static uint32_t wdt_last_ms;

int hal_wdt_start(void)
{
	/* Ventana de 128 ms con la parte cerrada mínima (~40 ms): se alimenta cada
	 * ~60 ms (pasados 50 ms), siempre dentro de la parte abierta, y un ciclo de
	 * control lento (hasta ~75 ms) no alcanza a dispararlo. Un MCU colgado -> RSTB. */
	struct wdt_timeout_cfg cfg = {
		.window = {.min = 0, .max = 128},
		.flags = WDT_FLAG_RESET_SOC,
	};

	if (!device_is_ready(wdt)) {
		LOG_ERR("FS26 no listo: revisar LPSPI0 o modo debug del SBC");
		return -ENODEV;
	}
	wdt_channel = wdt_install_timeout(wdt, &cfg);
	if (wdt_channel < 0 || wdt_setup(wdt, 0) != 0) {
		LOG_ERR("FS26: no se pudo activar el watchdog (%d)", wdt_channel);
		wdt_channel = -1;
		return -EIO;
	}
	wdt_last_ms = k_uptime_get_32();
	LOG_INF("FS26 watchdog activo (128 ms)");
	return 0;
}

void hal_wdt_kick(uint32_t now_ms)
{
	if (wdt_channel >= 0 && (uint32_t)(now_ms - wdt_last_ms) >= 50U) {
		if (wdt_feed(wdt, wdt_channel) == 0) {
			wdt_last_ms = now_ms;
		}
	}
}
#else
int hal_wdt_start(void)
{
	return -ENOTSUP;
}

void hal_wdt_kick(uint32_t now_ms)
{
	ARG_UNUSED(now_ms);
}
#endif

/* ------------------------------------------------------------------- init */

uint16_t hal_broker_port(void)
{
	return CONFIG_TLALOC_BROKER_PORT;
}

const char *hal_mqtt_prefix(void)
{
	return CONFIG_TLALOC_MQTT_PREFIX;
}

/* ---------------------------------------------------------------- CAN brazo */

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
/* Solo IDs estándar 0x000-0x0FF: respuestas de los motores (ID = addr). El eco
 * propio de las tramas 0x100|addr no pasa el filtro. */
CAN_MSGQ_DEFINE(can_rx_q, 16);
static bool can_ok;

static void can_tx_done(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(error);
	ARG_UNUSED(user_data);
}

static int can_tx(void *ctx, uint16_t id, const uint8_t *data, uint8_t len)
{
	struct can_frame f = {0};
	enum can_state state;

	ARG_UNUSED(ctx);
	if (len > 8U) {
		return -EINVAL;
	}
	/* Sin nadie en el bus (motores apagados o desconectados) no hay ACK: FlexCAN
	 * reintenta la trama indefinidamente y el contador de errores deja el
	 * controlador en error-passive. No se encolan más tramas hasta que las
	 * pendientes salgan; el brazo queda offline (fault 255) sin bloquear. */
	if (can_get_state(can_dev, &state, NULL) == 0 &&
	    (state == CAN_STATE_ERROR_PASSIVE || state == CAN_STATE_BUS_OFF)) {
		return -ENETDOWN;
	}
	f.id = id;
	f.dlc = can_bytes_to_dlc(len);
	memcpy(f.data, data, len);
	k_msgq_purge(&can_rx_q); /* una respuesta vieja no debe confirmar este comando */
	/* Con callback, can_send() no espera a que la trama salga: sin él espera el
	 * fin de la transmisión sin límite, y sin ACK eso nunca pasa (el hilo de
	 * control quedaba bloqueado con core_lock tomado y MQTT dejaba de publicar).
	 * La confirmación real es la respuesta del motor que lee can_rx(). */
	return can_send(can_dev, &f, K_NO_WAIT, can_tx_done, NULL);
}

static int can_rx(void *ctx, uint16_t *id, uint8_t data[8], uint8_t *len, uint32_t timeout_ms)
{
	struct can_frame f;

	ARG_UNUSED(ctx);
	if (k_msgq_get(&can_rx_q, &f, K_MSEC(timeout_ms)) != 0) {
		return 0;
	}
	*id = (uint16_t)f.id;
	*len = can_dlc_to_bytes(f.dlc);
	if (*len > 8U) {
		*len = 8U;
	}
	memcpy(data, f.data, *len);
	return 1;
}

gim_transport_t hal_can_transport(void)
{
	gim_transport_t t = {NULL, NULL, NULL};

	if (can_ok) {
		t.send = can_tx;
		t.recv = can_rx;
	}
	return t;
}

static int can_setup(void)
{
	const struct can_filter filter = {.id = 0x000, .mask = 0x700, .flags = 0};
	int rc;

	if (!device_is_ready(can_dev)) {
		return -ENODEV;
	}
	rc = can_set_bitrate(can_dev, 1000000);
	if (rc == 0) {
		rc = can_set_mode(can_dev, CAN_MODE_NORMAL);
	}
	if (rc == 0) {
		rc = can_add_rx_filter_msgq(can_dev, &can_rx_q, &filter);
		rc = rc < 0 ? rc : 0;
	}
	if (rc == 0) {
		rc = can_start(can_dev);
	}
	return rc;
}

int hal_init(void)
{
	int rc;

	if (!device_is_ready(rc_uart)) {
		LOG_ERR("UART de las RoboClaw no lista");
		return -ENODEV;
	}
	uart_irq_rx_disable(rc_uart);
	uart_irq_tx_disable(rc_uart);
	rc = uart_irq_callback_user_data_set(rc_uart, rc_uart_isr, NULL);
	if (rc != 0) {
		LOG_ERR("UART RoboClaw sin modo por interrupciones (%d)", rc);
		return rc;
	}
	uart_irq_rx_enable(rc_uart);

	if (!device_is_ready(imu_bus)) {
		LOG_ERR("I2C de la BNO080 no listo");
		return -ENODEV;
	}
#if DT_NODE_HAS_PROP(USER_NODE, imu_rst_gpios)
	imu_rst_ok = gpio_is_ready_dt(&imu_rst) &&
		     gpio_pin_configure_dt(&imu_rst, GPIO_INPUT | GPIO_PULL_UP) == 0;
	if (!imu_rst_ok) {
		LOG_WRN("NRST de la BNO080 declarado pero no configurable");
	}
#endif
#if DT_NODE_HAS_PROP(USER_NODE, imu_int_gpios)
	if (gpio_is_ready_dt(&imu_int) && gpio_pin_configure_dt(&imu_int, GPIO_INPUT) == 0 &&
	    gpio_pin_interrupt_configure_dt(&imu_int, GPIO_INT_EDGE_TO_ACTIVE) == 0) {
		gpio_init_callback(&imu_int_cb, imu_int_handler, BIT(imu_int.pin));
		imu_int_ok = gpio_add_callback(imu_int.port, &imu_int_cb) == 0;
	}
	if (!imu_int_ok) {
		LOG_WRN("INT de la BNO080 no disponible: se sondea cada 5 ms");
	}
#endif

	estop_init();

	rc = drv8833_init();
	if (rc != 0) {
		return rc;
	}
	adc_ok = adc_is_ready_dt(&acs712) && adc_channel_setup_dt(&acs712) == 0;
	if (!adc_ok) {
		LOG_WRN("ADC del ACS712 no disponible: el gripper no detecta agarre");
	}
	rc = can_setup();
	can_ok = rc == 0;
	if (!can_ok) {
		/* Sin CAN la base funciona igual; cmd/arm se rechaza. */
		LOG_WRN("FlexCAN0 no disponible (%d): brazo deshabilitado", rc);
	}
	return 0;
}

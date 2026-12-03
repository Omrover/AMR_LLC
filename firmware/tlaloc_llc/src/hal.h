/*
 * Capa de hardware de tlaloc_llc. Dos implementaciones:
 *   hal_tlaloc.c: Zephyr en la Tlaloc (LPUART3, LPI2C0, eMIOS1, ADC0, FS26, FlexCAN0)
 *   hal_sim.c:    native_sim, con los simuladores de RoboClaw, BNO080 y GIM6010-8
 * Todo lo demás (llc.c y las librerías de lib/) es igual en ambas.
 */
#ifndef TLALOC_HAL_H
#define TLALOC_HAL_H

#include <stdbool.h>
#include <stdint.h>

#include "bno08x.h"
#include "gim6010.h"
#include "llc.h"
#include "roboclaw.h"

int hal_init(void);
rc_transport_t hal_roboclaw_transport(void);
/* Contadores de la UART de las RoboClaw desde el arranque (diagnóstico). */
typedef struct {
	uint32_t tx_bytes;
	uint32_t rx_bytes;
	uint32_t rx_dropped;
	uint32_t uart_errors;
} hal_rc_stats_t;
void hal_rc_stats(hal_rc_stats_t *s);
/* Paro físico: true si el botón (NC) está presionado, el cable está abierto o
 * hubo un flanco de activación desde la última llamada (pulsos cortos no se
 * pierden). Sin paro físico configurado devuelve false. */
bool hal_estop_hw(void);
bno_transport_t hal_imu_transport(void);
/* Bus CAN del brazo. send/recv en NULL si el bus no está disponible. */
gim_transport_t hal_can_transport(void);
llc_io_t hal_io(void);
/* Bloquea hasta la interrupción de la BNO080 o hasta timeout_ms. */
void hal_imu_wait(int32_t timeout_ms);
/* Diagnóstico del bus de la BNO080 cuando no contesta: escribe en `out` las direcciones
 * de 7 bits que responden (p. ej. "0x4b 0x28") y, si la BNO no está en la dirección
 * actual pero sí en la otra (0x4A <-> 0x4B, según SA0), la cambia. Devuelve cuántas
 * direcciones respondieron (<0 si el bus no está). hal_imu_addr(): la dirección en uso. */
int hal_imu_scan(char *out, size_t out_size);
uint8_t hal_imu_addr(void);
/* Pulso de 10 ms en el NRST de la BNO080 (imu-rst-gpios del overlay). 0 si lo dio,
 * -ENOTSUP si el pin no está cableado/declarado. */
int hal_imu_hw_reset(void);
/* Registros por I2C en el bus de la IMU (para la MPU-6050): 0 o <0. */
int hal_imu_reg_write(uint8_t addr, uint8_t reg, uint8_t val);
int hal_imu_reg_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
/* Arranca el watchdog externo (FS26). 0 si quedó activo, <0 si no hay. */
int hal_wdt_start(void);
/* Llamar desde el lazo de control cada ~20 ms; el HAL respeta la ventana. */
void hal_wdt_kick(uint32_t now_ms);
/* Destino MQTT. En la Tlaloc sale de Kconfig; en native_sim se puede cambiar
 * con --broker-port=N y --prefix=STR (pruebas de integración en paralelo). */
uint16_t hal_broker_port(void);
const char *hal_mqtt_prefix(void);

#endif /* TLALOC_HAL_H */

# Incidente de realimentación LB — 1 de diciembre de 2026

La rueda trasera izquierda (LB) presentó pérdida intermitente de realimentación durante pruebas manuales. No se confirmó una causa física y no se modificaron firmware, ganancias ni protecciones para resolver este incidente.

- El diagnóstico guardó **12 de 12 incidentes con fallo `0x80`**, máscara de falta de respuesta `4` (LB) y máscara de fallos de driver `0`.
- En 23 publicaciones de control durante movimiento del intervalo investigado, A de LB cambió, B apareció en `1` y las cuentas permanecieron entre `−1` y `0`; las otras ruedas acumularon miles de cuentas.
- En un arranque anterior del mismo registro, LB sí acumuló cuentas, alcanzó aproximadamente 291 revoluciones por minuto y mostró los cuatro estados A/B. El problema no estuvo presente durante toda la captura.
- Mantener B para borrar el fallo permitió avances breves, seguidos de reincidencia. B libera un fallo retenido; esta acción no demuestra que haya corregido su causa.
- No se registró una medición de batería que permita atribuir el incidente a su tensión.

El firmware STM32 `autonomous-lidar` fast-r2 configura LB con A en **PD12**, B en **PD13**, función alternativa 2 y temporizador TIM4. La revisión del código no encontró otro periférico seleccionado que reconfigure esos pines o ese temporizador. LED1 usa PG2, la IMU PB8/PB9 y el LiDAR PC10/PC11. PE13 del PWM es un pin distinto de PD13.

Las muestras A/B son observaciones instantáneas y pueden presentar aliasing; B siempre alto en esas muestras no prueba que el canal esté físicamente averiado. La falta de avance acumulado sí indica que no se obtuvo la realimentación esperada en ese intervalo. El estado de lectura válida comprueba el periférico y la conversión, no la continuidad eléctrica del encoder. Ninguno de esos datos confirma por sí solo que la rueda estuviera detenida ni identifica un fallo del driver.

## Estado posterior observado

El usuario informó que ya funciona. La GUI mostró el carrito desarmado, Xbox conectado y sin fallo en el encabezado: LB tenía `−13947` cuentas, `12.32` vueltas indicadas, velocidad `0`, A/B `0/0` y contador de errores `0`. Esto documenta recuperación de cuentas y reposo en ese momento; no explica qué la produjo ni acredita una solución permanente.

La IMU quedó sin calibrar tras el reinicio. Antes de retomar el mapeo se solicitó mantener Menu tres segundos y dejar el conjunto inmóvil durante la calibración.

En el ensayo manual con LiDAR posterior, LB volvió a reportar movimiento: 59 de 60 estados de marcha tenían velocidad LB distinta de cero y su máximo fue de 28.872 revoluciones por minuto. Los 862 estados de la ventana revisada no registraron fallos de motor/driver y conservaron las cuatro lecturas válidas. Es una comprobación funcional corta de recuperación; la causa física anterior sigue sin confirmar. Véase `LIDAR_MANUAL_MAPPING_TEST_2026-12-01.md`.

## Próximas comprobaciones

1. Con Xbox apagado y accionamiento desarmado, girar LB lentamente a mano en ambos sentidos y comprobar avance de cuentas, cambio de signo y observación de ambos niveles de A/B.
2. Si reincide, conservar el arranque y la captura antes de reiniciar; separar el movimiento físico observado de la respuesta del encoder y del evento de protección.
3. Repetir una prueba manual breve y comprobar que no reaparezcan falta de respuesta LB ni cuentas estancadas. B no sustituye esta comprobación.
4. Retomar mapeo con calibración válida, guardando qué arranque, condiciones y señales respaldan cada resultado.

## Evidencia local

- Captura lógica: `C:/Users/alfon/Downloads/A-CAR-capture-2026-12-01T07-06-38-987Z (1).log`.
- Diagnóstico: `C:/Users/alfon/Downloads/A-CAR-diagnostic-2026-12-01T07-29-03-433Z.json`.
- Identidad del firmware: `build/lidar-wireless-20261130/stm-wireless-fast-r2/build_info.json` y manifiesto `stm-wireless-fast-r2-inputs-independent.json` en su directorio padre.
- Referencias de código: `acar_control/encoders_stm32.c`, `encoder_peripheral_health.h`, `motor_supervisor.c`, `main.c`, `imu_stm32.c` y `lidar_uart_stm32.c`.

Estas rutas identifican evidencia privada local; los registros originales no deben añadirse a Git. La observación posterior de la GUI procede de la sesión y no se presenta como una nueva captura instrumental.

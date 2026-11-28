# Menu mantenido — ESP32 v29, 28 de noviembre de 2026

El miembro del equipo confirmó que mantenía Menu. La telemetría registró
el botón pulsado, pero la aplicación no registró eventos HID nuevos durante
la ventana: la edad del último evento aumentó mientras el enlace interno
seguía respondiendo. El gesto permaneció esperando liberación y no produjo
una nueva calibración ni un nuevo cero.

| Observación | Resultado |
| --- | --- |
| Tramas completas | 18 JSON; P1, N1, Q1 e I1 válidos por CRC y campos; 18 rutas válidas por FNV. |
| Menu y edad HID | Bit Menu activo en las 18 muestras; `input_age_ms` de 7065 a 10656 ms. |
| Gesto | Flags 112: palanca centrada, ACK vigente y guarda BLE activa; estado `needs_release`, resultado 10, solicitud 0. |
| Enlace STM32 | Edad ACK entre 36 y 231 ms; su secuencia avanzó. |
| IMU y ruta | Origen IMU 2, flags 31, calibración 2, fallo 0; marco 2, ruta vacía, revisión 3. Sin cambio de origen o marco. |
| Control | Desarmado, sin fallos, cuatro encoders válidos, RPM y duty en cero. No se enviaron órdenes desde la herramienta de captura. |

La IMU ya estaba calibrada por el
[diagnóstico C1 anterior](../xbox_menu_20261128/README.md). Sus valores válidos
no demuestran una nueva calibración por este intento de Menu. El carácter
`K` del diagnóstico tampoco demuestra transmisión: el resultado fue
`NEEDS_RELEASE` y la solicitud permaneció en cero.

**No se midió el tráfico de radio.** La edad de un evento HID observada por
la aplicación no demuestra silencio Bluetooth ni pérdida del enlace.
Este ensayo no valida navegación autónoma ni movimiento.

Fuentes, conservadas sin copiar registros completos:

- [Metadatos de la captura](../../../build/xbox-route/deployment-v29-20261128/menu-held.json).
- [Registro serie original](../../../captures/xbox_route_v29_20261128/receiver_20261128_023254_404.log).
- [Resumen seleccionado y hashes SHA-256](diagnostic.json).

Ventana UTC: 08:32:54.4136032–08:32:58.5426357. Se excluyó la última línea
incompleta de 672 bytes; no se contó como una trama completa con CRC erróneo.

La revisión **ESP32 v30** es candidata y necesita validación física. Separa
la supervisión de vigencia Bluetooth de la edad del último evento HID para
los gestos y el permiso autónomo, con coordinación periódica P/G de 50 ms.
La auditoría de las guardas corresponde al firmware. Esta evidencia es de
v29 y no demuestra el resultado de la corrección candidata. Antes de otro
intento debe soltarse Menu para restablecer la secuencia de pulsación.

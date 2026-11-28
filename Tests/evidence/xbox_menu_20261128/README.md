# Xbox Menu y calibración IMU — 28 de noviembre de 2026

La verificación posterior al intento con **Menu** en el ESP32 v28 no mostró
calibración ni un nuevo cero efectivos. La orden diagnóstica explícita
**C1 IMU_CALIBRATE** sí fue aceptada y produjo telemetría calibrada. Estos
resultados no establecen una causa definitiva del fallo de la vía Menu.

| Comprobación | Resultado observado |
| --- | --- |
| Menu, captura `menu4-verify` | 19 JSON válidos; I1 permaneció en origen 1, flags 7, calibración 0 y fallo 0. P1 siguió inválido; ruta vacía en marco 1, revisión 2. |
| C1, operación 5 | Una solicitud, respuesta A1 con estado 0. Las 37 observaciones A1 corresponden a esa misma solicitud. |
| Telemetría posterior a C1 | I1 en origen 2, flags 31, calibración 2 y fallo 0; P1 válido en marco 2. La ruta continuó vacía, revisión 3. |
| Accionamiento | No se enviaron órdenes de movimiento en el diagnóstico. El control observado permaneció desarmado, sin fallos y con RPM y duty en cero. |

La aceptación A1 confirma la recepción de la solicitud; la calibración se
confirma por el I1 posterior. La prueba no valida enseñanza con X, navegación
autónoma ni precisión física del recorrido. El sensor y la ruta de calibración
por C1 respondieron en esta comprobación; la vía Menu requiere otra prueba.

Las fuentes permanecen en sus ubicaciones originales:

- [Resumen Menu](../../../build/xbox-route/deployment-20261128/menu4-verify.json)
  y [registro serie original](../../../captures/xbox_route_20261128/receiver_20261128_020434_677.log).
  Ventana UTC: 08:04:34.6865895–08:04:38.7949982.
- [Resumen C1](../../../build/xbox-route/deployment-20261128/imu-radio-diagnostic.json)
  y [registro serie original](../../../build/xbox-route/deployment-20261128/imu-radio-diagnostic.log).
- [Datos seleccionados y hashes SHA-256](diagnostic.json).

Se validaron las tramas con los parsers reales de la GUI y el checksum FNV
de las rutas. No se copiaron los registros completos, archivos personales
ni binarios NVS a esta carpeta.

La revisión **ESP32 v29** es una candidata pendiente de carga y comprobación
física. Retira los registros serie periódicos del perfil ESP-NOW y añade
diagnóstico de botones y gestos; el límite calculado de snapshot es de 4038
bytes, dentro de los 4096 permitidos. La evidencia física anterior corresponde
a v28 y no demuestra que estos cambios resuelvan el problema.

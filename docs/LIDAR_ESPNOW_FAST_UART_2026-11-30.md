# LiDAR inalámbrico: prueba real y candidata de menor demora

Continuación y resultados de carga:
[Estado del 1 de diciembre](LIDAR_ESPNOW_STATUS_2026-12-01.md).

## Resultado de la primera prueba

Se probó con el receptor COM10 por USB y el carrito únicamente en pila,
sin ST-LINK. La GUI aceptó START y STOP del sensor. Llegaron ocho nubes
completas, con 154–168 sectores con retorno y tres testigos de posición válidos.
Durante el intervalo de escaneo, 50 registros de control mostraron estado
desarmado, cero fallos, cuatro encoders válidos y las cuatro velocidades y
salidas en cero. X/Y permanecieron constantes.

Las nubes tenían entre 552 y 732 ms de edad estimada en su punto medio.
La GUI las rechazó correctamente por superar 500 ms. **No se creó ni guardó
un mapa en esta prueba.** No se observaron nuevos fallos de paquetes,
descartes de nubes ni aplazamientos de prioridad durante ese intervalo.
La adquisición y la recepción funcionan; falta reducir el retraso para mapear.

También se corrigió una carrera del botón START: una pulsación puede esperar
hasta 1500 ms por una lectura de control nueva, con identidad, reposo y estado
del sensor comprobados otra vez antes de enviar. RENEW admite una espera de
hasta 500 ms por identificación nueva. Ninguna espera rejuvenece un dato,
modifica el límite de 600 ms de comandos ni renueva motores. La GUI pasó
367 pruebas y una auditoría adicional de 11 escenarios.

## Pareja fast-r2 / v37, cargada y verificada posteriormente

Debe cargarse la pareja completa:

| Equipo | Candidata | Cambio |
| --- | --- | --- |
| STM32 | autonomous-lidar, fast-r2 | USART2 a 460800; S1 y tres L3 en una transferencia |
| ESP32 del carrito | 37, car-v37-r2 | Serial2 a 460800 en el perfil ESP-NOW |
| Receptor extra | 6, ya cargado | Sin cambios |

La transferencia obligatoria máxima probada mide 1232 bytes: 26.74 ms a
460800 baudios, 8N1. Con T1 o D1 opcionales, el límite es 1400 bytes:
30.38 ms dentro de la ranura existente de 50 ms. S1 permanece primero y P1
conserva su ranura. Se mantienen 500 ms entre nubes nuevas, vencimiento de
250 ms del envío pendiente, testigos originales y prioridad del control.

El límite de cola UART del ESP32 pasa de 512 a 2048 bytes al cuadruplicar
la velocidad: sigue representando 44.44 ms de datos en el cable. La barrera
que exige una S1 nueva después de vaciar una acumulación sigue activa.
El margen de edad UART de 50 ms no se reduce. No cambian los límites de
antigüedad del mapa, la radio ni los algoritmos de motores y navegación.
Los perfiles STM32 anteriores conservan 115200; el ESP32 Wi-Fi también.

## Artefactos locales

- STM32: `build/lidar-wireless-20261130/stm-wireless-fast-r2/autonomous-lidar.hex`
  SHA-256 `1e185c5a0245957cdf7122aaf07f6df24944ea1edac043b94c07a209af2c0619`.
- ESP32: `build/lidar-wireless-20261130/car-v37-r2/manual_drive.ino.bin`
  SHA-256 `411c77fb26220802e5f75170fba6f253537c367c6a8ddca6b399b4612f92cdf4`.
- Análisis de la prueba: `build/lidar-wireless-20261130/gui-first-scan-analysis.json`.
- Preflight ESP32: `build/lidar-wireless-20261130/car-v37-preflight.json`.

Estas huellas identifican los binarios cargados. Su identidad y verificación
posterior se documentan en la continuación; no equivalen a aceptación de un
mapa. Los binarios anteriores y sus recibos se conservan.
Pasaron las 74 suites portables y la reproducción de motores, sin cambios de
fuente durante las pruebas. El preflight independiente del STM32 verificó
182 entradas y 61 archivos de control idénticos al respaldo. El preflight del
ESP32 verificó 50 entradas y las imágenes; su tabla de particiones coincide
con la versión cargada. Estas comprobaciones no sustituyen la prueba real.
No se debe combinar STM32 rápido con ESP32 36 ni STM32 anterior con ESP32 37:
sus velocidades UART son distintas. El rollback requiere restaurar la pareja.

## Siguiente comprobación

1. Cargar ambos procesadores con Xbox apagado y ruedas levantadas. Verificar
   las aplicaciones sin borrar las particiones ni el emparejamiento Bluetooth.
2. Volver a poner el extra como receptor, con todos sus pines libres.
3. Retirar ST-LINK del carrito y comprobar telemetría por COM10.
4. Calibrar la IMU con el carrito inmóvil, iniciar LiDAR y registrar nubes,
   edades, continuidad del control y renovaciones durante al menos 20 segundos.
5. Crear una referencia estática provisional, integrar tres nubes útiles como
   mínimo, finalizar y guardar el JSON. Detener después el LiDAR.

El montaje cero sigue siendo provisional hasta medir su desplazamiento y
orientación. Este ensayo no valida precisión de mapa móvil, SLAM, evitación
de obstáculos ni fusión del LiDAR en Pure Pursuit.

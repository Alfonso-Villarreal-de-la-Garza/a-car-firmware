# A-CAR firmware

Firmware de la NUCLEO-H753ZI para cuatro motores GM25-370 con drivers
DRV8874. El objetivo inmediato es regular la velocidad de cada rueda y
conservar una adquisición reproducible por USB.

## Documentación completa de programación

[Arquitectura, conexiones, lógica y diagramas de flujo — 28 de noviembre de 2026](docs/ACAR_PROGRAMACION_COMPLETA_2026-11-28.md).
Incluye control manual, PID, IMU, navegación, comunicación ESP-NOW, GUI,
LiDAR, versiones, evidencia y pendientes del conjunto actual.

## Respaldo funcional de referencia

El equipo eligió la versión del **25 de noviembre de 2026** como respaldo
funcional actual. La guía central reúne versiones, conexiones, manejo,
telemetría, Reset, evidencia, pendientes y recuperación:
[RESPALDO_FUNCIONAL_2026-11-25.md](docs/RESPALDO_FUNCIONAL_2026-11-25.md).
La etiqueta `backup-functional-2026-11-25` identifica el conjunto en los
repositorios de firmware y GUI. Los binarios exactos y sus SHA-256 están
inventariados en [el manifiesto](docs/baselines/functional-2026-11-25.json).

## Estado

- **Perfil Xbox al 80 % cargado; figura corta nueva completada el 29 de noviembre:** referencias
  de hasta 264 revoluciones por minuto en rectas largas, frenado anticipado y
  giro limitado a 0.30 rad/s. La corrección r3 separa el circuito autorizado
  del límite de diagnóstico USB que detuvo los primeros intentos antes de
  moverse. Pasaron 62 suites portables y 325 pruebas GUI; la carga y el arranque
  detenido están verificados. El equipo confirmó la finalización de una figura
  nueva de cuatro puntos con aproximadamente 1–2 pulgadas (2.54–5.08 cm) de
  desplazamiento final; el ángulo físico no se especificó. La captura pasiva
  solo cubre ventanas de ejecución y finalización, con intervalos sin datos:
  no acredita todos los puntos ni la velocidad máxima. La prueba larga al 80 %
  y la captura continua fiable en la GUI siguen pendientes. El primer intento
  del día fue cancelado con B antes de un obstáculo y no tuvo captura GUI;
  se mantiene separado de la figura completada.
  [Seguimiento corto y alcance de los datos](Tests/evidence/xbox_speed80_20261128/physical_short_20261129/README.md).
  [Implementación, evidencia y límites](docs/XBOX_ADAPTIVE_SPEED_80.md).

- **Corrección del giro fino probada en una figura completa:** recuperación de integral negativa tras
  reposo continuo a baja referencia, habilitada solo en autónomo Xbox.
  Conserva tolerancias, ganancias, límites y protecciones. STM32 actualizado;
  cuatro perfiles ARM y 60 suites nativas verificados. Cinco puntos recorridos,
  cierre y orientación confirmados; desplazamiento físico aproximado de una pulgada.
  [Detalle y evidencia](docs/LOW_RPM_TURN_RECOVERY.md).

- **Circuito cerrado completo Xbox probado con cinco puntos:** LB desde el último punto
  se traslada al primero y después recorre todos los checkpoints en orden,
  cierra al primero y recupera su orientación. STM32 y ESP32 33 conservan límites
  de actuación y guardas. El [ensayo completado y sus datos](Tests/evidence/xbox_fine_turn_20261128/physical_trial_01/README.md)
  confirma el orden 1→2→3→4→5→1 y salidas finales en cero.
  [Lógica y procedimiento](docs/XBOX_CLOSED_CIRCUIT.md).
  El [primer ensayo con datos](Tests/evidence/xbox_closed_circuit_20261128/physical_trial_01/README.md)
  se detuvo en la alineación inicial, cerca de 1.15° del objetivo, antes del traslado.

- Registro de la etapa anterior, antes del circuito completo: Xbox de **0.25 m/s**, 28 de noviembre, **cargado y verificado, con arranque
  confirmado; prueba física de velocidad pendiente**. Solo el regreso directo
  iniciado con LB usa la política explícita de hasta 90 revoluciones por minuto,
  salida del 45 % y kS provisional de 0.14. Conserva ganancias, rampas, giro
  de 0.6 rad/s, tolerancias de llegada y guardas. Los perfiles PATH y giro anteriores
  conservan 45 revoluciones por minuto, salida autónoma del 25 % y crucero
  por defecto de Pure Pursuit de 0.08 m/s; C1/PATH_CONFIG de banco conserva
  el máximo de 0.12 m/s. La prueba de un metro mantiene sus límites propios
  de 0.15 m/s y salida del 35 %, sin cambios.
  ESP32 del carrito **32** cargado, con referencias observacionales N1
  de hasta ±90 revoluciones por minuto; receptor USB **4** sin cambios y GUI
  compatible. Compilaron cuatro perfiles ARM sin advertencias y ESP32 32;
  pasaron el preflight, 59 suites nativas, 311 pruebas Node de GUI y 11
  comprobaciones visuales sin desbordamiento a 1280×720 y 1440×900.
  Las fuentes quedaron verificadas antes/después durante esas pruebas de software.
  También pasaron las pruebas focales del núcleo, actuador y navegación;
  un retorno sintético de 10 m completó en 51.73 s, sin validar precisión física.
  El candidato de 0.12 m/s `e98de4e` se conserva y queda sustituido sin haberse
  cargado. Ahora están cargados STM32 fuente `6e4bef91…`/HEX `82067472…`
  y ESP32 32 APP `2b95063b…`, con NVS conservada. El arranque mostró ESP-NOW
  listo y manejo desarmado; las comprobaciones de reposo del STM32 dieron
  cuatro mediciones válidas, fallos cero y salidas cero. El recibo conserva
  el alcance temporal de cada captura, anterior o posterior al RESET del ESP32.
  Con el extra restaurado como receptor, llegaron 28 registros JSON válidos
  en seis segundos, con ruedas detenidas y ruta vacía; prueba de velocidad pendiente.
  El desvío físico reportado de unos 50 cm en |X| del ensayo anterior sigue
  abierto: no se corrigió la odometría con ese único dato.
  [Configuración, verificaciones y pendientes](Tests/evidence/xbox_speed250_20261128/README.md).

- Ensayo de unos **9.71 m estimados**, 28 de noviembre: la GUI confirmó cierre
  completado, Desarmado y salidas cero. El usuario indicó que **el ángulo quedó
  como al inicio**, pero el carrito terminó con **unos 50 cm de desplazamiento
  longitudinal |X| y aproximadamente cero en Y**. Es una confirmación
  cualitativa de orientación y un desvío físico reportado; no una validación
  de posición precisa. El signo de X y el método de medición siguen sin
  confirmar; no se concluye si faltó recorrido o se pasó. La distancia de
  ida no se midió externamente.
  Los aproximadamente 1.75 cm de la GUI son una estimación y no sustituyen
  el reporte físico. La velocidad cargada sigue en **0.08 m/s**.
  [Observaciones, secuencia y límites](Tests/evidence/xbox_10m_trial_20261128/README.md).

- Candidata 31 de rutas largas, 28 de noviembre: **cargada, verificada y
  con arranque confirmado; prueba física larga pendiente**. Admite 32 puntos, coordenadas de ±100 m
  por eje, 200 m enseñados y cierre directo de hasta 100 m. El presupuesto
  es distancia/velocidad × 1.25 + 40 s, con base de **180 s (3 min)** y
  techo de **1800 s (30 min)**; conserva 0.08 m/s, kS 0.14 solo en cierre
  Xbox, salida máxima del 25 % y las guardas existentes. Compilaron cuatro
  perfiles ARM sin advertencias; pasaron 59 suites nativas, 310 pruebas Node
  de la GUI y 11 comprobaciones visuales sin hardware. La simulación de
  50 m terminó en 653.46 s: es software, no un recorrido físico. Se verificó
  la carga STM32 HEX `18af47e3…` y ESP32 31 APP `e3cd6e97…`, conservando NVS
  idéntica antes/después. El arranque mostró ESP-NOW listo/desarmado y 24
  muestras STM32 sin fallos de motor/driver, cuatro mediciones válidas y
  salidas cero. El último cierre físico completado corresponde al conjunto
  anterior ESP32 30 + STM32 fuente `e47654bf…`; el receptor 4 es compatible. La revisión
  `47a4affa…` y el respaldo del primer cierre se conservan, junto con la
  línea funcional del 25 de noviembre. Ki 0.006 fue temporal en RAM;
  el valor inicial persistente sigue en 0.003. C1/PATH de banco mantienen
  3 m/5 m/180 s. El respaldo nuevo está en
  `build/backups/xbox-long-routes-candidate-20261128_104415_315206Z`;
  la prueba física de más de 50 m sigue pendiente.
  [Validación y límites](Tests/evidence/xbox_long_routes_20261128/README.md) y
  [carga/arranque](Tests/evidence/xbox_long_routes_20261128/deployment.json).

- Pure Pursuit, 28 de noviembre: operación desde Xbox implementada. X guarda
  hasta 32 checkpoints en el STM32; LB desde el último punto ejecuta el
  cierre directo hasta el primero y recupera su orientación, sin mantener RB.
  La GUI solo observa y recupera la ruta íntegra al reconectar. Menu calibra
  y fija un origen explícito con ruta vacía; View + X borra puntos sin cambiar
  la pose. Están cargados `autonomous-imu`, carrito ESP32 v30 y receptor USB v4.
  En la sesión anterior, Menu completó calibración y cambio de origen/marco;
  dos checkpoints quedaron confirmados en la ruta íntegra. El primer LB inició alineación y paró por
  fallo 128: LB reportó 0 revoluciones por minuto con referencia 16.851 y duty
  14.2 %, sin fallo del driver. B mantenido unos dos segundos recuperó el
  supervisor de motores, pero N1 conservó FAULT/motivo 6. El retorno **no pasó**.
  La corrección del STM32 ya cargada aplica recuperación explícita R en el
  siguiente muestreo válido dentro de 100 ms, sin armar ni borrar pose, marco
  o ruta. Conserva el límite autónomo del 25 %, supervisión de respuesta de
  un segundo y ganancias iniciales de velocidad 0.002/0.003/0. Compilaron los cuatro
  perfiles ARM sin advertencias. La carga anterior por ST-LINK añadió la corrección
  del reloj de calibración: boot `98361520`, Menu confirmado con marco 1→2 e
  IMU origen 1→3/calibrada. X/Y reportan cero y el giro final es −0.560°.
  La GUI confirma dos X: `(0,0)` y `(−0.762,+0.033)` m estimados, con orientación
  de casa aproximada de −0.2°. El usuario aclaró que el avance no fue de 30 cm;
  no hay medición externa de distancia. Para el ensayo se ajustó Ki a
  0.006 por GUI, con ACK y lectura posterior en las cuatro ruedas; Kp sigue
  0.002 y Kd 0. Es temporal en RAM y también afecta al manejo manual.
  El nuevo LB terminó en **Sin avance, motivo 10**, con fallo motor 0.
  Se registraron 19 muestras activas: referencias cercanas a 2 revoluciones
  por minuto, duty del 1.2 al 5.5 % y velocidades publicadas en cero; después,
  todas las salidas quedaron en cero. El usuario lo vio prácticamente quieto.
  La última carga, boot `2064243306`, añade un aporte estático provisional
  kS de 0.14 solo al cierre Xbox, antes del PID y la saturación, con límite
  del 25 %. No impone un duty mínimo; el PID puede reducirlo. Manual conserva
  kS 0. Carga y arranque verificados, sin fallos ni salidas activas; IMU sin
  calibrar, marco 1 y ruta vacía tras reiniciar. Ki 0.006 se reaplicó por GUI
  a las cuatro ruedas con ACK y lectura posterior. **Con este conjunto,
  incluido kS, se completó un primer cierre físico**: el usuario confirmó
  regreso al inicio y recuperación de orientación, y la GUI mostró Circuito
  completado y después Desarmado con referencias, velocidades y salidas cero.
  El error final estimado por GUI fue de aproximadamente 1.6 cm y 0.65–0.7°;
  no se midió con regla ni se repitió una serie. El raw confirma dos X
  aceptados y el inicio autónomo, pero acaba antes de la llegada/parada final.
  El movimiento a mano posterior no cuenta como error de retorno. Ruta y Ki
  0.006 son volátiles; el valor inicial persistente de Ki sigue en 0.003.
  La recuperación R ante fallo real sigue sin prueba física. El ensayo no
  fue idéntico al fallido anterior y no demuestra eficacia aislada de kS.
  La etiqueta
  GUI del motivo 6 ya indica supervisión de motores; pasaron 28 pruebas focales.
  LiDAR no participa en este control. [Menu verificado](Tests/evidence/xbox_menu_v30_20261128/README.md),
  [ruta e intento LB](Tests/evidence/xbox_route_v30_20261128/README.md),
  [carga anterior de recuperación](Tests/evidence/xbox_route_v30_20261128/deployed-recovery.json),
  [carga anterior y Menu/X](Tests/evidence/xbox_route_v30_20261128/clock-deployed.json),
  [LB sin avance](Tests/evidence/xbox_route_v30_20261128/clock-lb-return.json),
  [última carga con kS](Tests/evidence/xbox_route_v30_20261128/friction-deployed.json),
  [primer cierre completado](Tests/evidence/xbox_route_v30_20261128/friction-first-return.json) y
  [uso y límites](docs/PURE_PURSUIT_TEACH_REPEAT.md).

- Control angular, 27 de noviembre: prueba independiente `heading-bench`
  exclusivamente por comandos USB ST-LINK. No está integrado al manejo
  Xbox, al ESP32 ni a la GUI. Incluye PID, anti-windup, heartbeat, duración
  acotada y cambio de sentido con reposo previo. Carga verificada y pruebas
  por ST-LINK de 15°→0°, repetición, 45° y 90° completadas sin fallos. Las
  lecturas adquirieron la banda de 2°; la precisión angular externa sigue
  pendiente de medir. El manejo manual anterior se conserva.
  La revisión posterior aplica 0.5°/1° con las mismas ganancias: la nueva
  prueba de +90° terminó en 89.506°, sin fallos y con STOP confirmado.
  [Comandos y metodología](docs/CONTROL_ANGULAR_PID.md).

- Corrección de latencia UART LiDAR, 26 de noviembre: UART4 ahora puede
  interrumpir el cálculo de control y sus secciones críticas en el perfil
  diagnóstico. La revisión final también protege las ventanas de lectura de
  contadores y recuperación. Pasaron 40 suites portables y tres escaneos
  físicos de 60 s (760 nubes), sin errores UART ni desbordamientos.
  Se comprobó el zoom con puntos nuevos en Chrome. La referencia
  local de 155 nubes se conserva y el respaldo funcional etiquetado permanece
  intacto. [Causa, validación y límites](docs/LIDAR_LIVE_USB.md#corrección-de-latencia-de-recepción-26-de-noviembre).

- La GUI local orienta 0° del LiDAR hacia arriba y estima ΔX/ΔY comparando
  escaneos contra una referencia cruda fija, separada de Ruedas X/Y. Pasaron
  199 pruebas Node y 30 comprobaciones de navegador. La prueba manual medida
  de 20 cm reportó 20 cm en la pantalla; faltan repeticiones y validación de Y.
  El nuevo mapa de 98 nubes está guardado localmente. La etiqueta del respaldo
  funcional anterior no cambia y la estimación aún no alimenta el controlador.

- Escaneo LiDAR por USB, 26 de noviembre: el ensayo de cinco segundos
  pasó con 14 315 mediciones y cobertura acumulada de 36/36 sectores.
  El flujo nuevo entregó 34 nubes completas en diez segundos, sin partes
  inválidas ni errores UART. La GUI añade nube de 180 sectores, radio
  configurable y controles de escaneo acotado a 60 s; 154 pruebas y
  18 comprobaciones headless aprobadas. La prueba física posterior en
  Chrome/COM8 mostró puntos reales, secuencias en avance y cierre automático
  correcto de la sesión de 60 s. Se corrigió una pérdida UART por overrun:
  recepción FIFO por lotes acotados, con prioridades y parada por error
  conservadas. Pasaron 38 suites portables; la repetición de 30 s recibió
  128 nubes completas sin errores ni desbordamientos. Durante el ensayo la
  GUI reportó una falla de lectura IMU, pendiente de diagnóstico separado.
  **El STM32 quedó en `lidar-diagnostic`, con motores bloqueados y LiDAR
  detenido por STOP.** Restaurar `manual-imu` para recuperar manejo Xbox.
  El respaldo etiquetado sigue intacto. [Operación y límites](docs/LIDAR_LIVE_USB.md)
  y [prueba real en Chrome](Tests/evidence/lidar_gui_20261126/live_chrome_observation.json).

- LiDAR, 26 de noviembre: `LIDAR CHECK` ya obtuvo identidad del C1
  (modelo 65, firmware 1.2, hardware 18) y salud normal, sin código de error.
  Recibió 37 bytes sin errores UART ni desbordamientos. No se envió SCAN.
  Se restauró y verificó `manual-imu` del respaldo; cuatro salidas cero,
  desarmado y cuatro encoders válidos. La recarga borró la calibración IMU
  en RAM; repetirla antes de usar el giro. Escaneo e integración siguen
  pendientes. [Evidencia de conexión](Tests/evidence/lidar_20261126/summary.json).

- ESP-NOW: emisor v23 del carrito y receptor USB v2 cargados y verificados.
  El extra es el receptor de MAC `08:d1:f9:a3:95:98`, actualmente en COM9,
  con todos sus pines libres. Seleccionar el reloj UART APB corrigió la
  salida ilegible a 230400 baudios: en 12 s se recibieron 624 bytes,
  seis líneas de estadísticas limpias y cero bytes con el bit alto activo.
  Esa prueba aislada se hizo con el carrito apagado; no valida radio.
  [Captura del receptor v2](Tests/evidence/espnow_20261125/receiver_20261125_212922_619.json).
  La versión 23 confirmó la cancelación de búsqueda Bluetooth clásica y
  mantuvo el escaneo BLE. El receptor recibió 215 mensajes válidos en 45 s,
  con secuencias continuas y separación máxima de 249.8 ms, frente a
  4.23 s en v22. Las ruedas permanecieron vigentes después de los primeros
  86.6 ms de adquisición. El ensayo fue en reposo y con Xbox apagado;
  falta comprobar la coexistencia con el mando conectado.
  [Recepción real y tiempos del host](Tests/evidence/espnow_20261125/receiver_v23_analysis.json).
  [Estado y conexión](docs/ESP_NOW_USB.md).

- La GUI local abre en `http://localhost:8766`, sin internet, con pestañas
  Odometría del vehículo, Navegación con todos los instrumentos y PID.
  Pasaron 37 suites portables, 144 pruebas de GUI y 15 comprobaciones
  visuales sin scroll. Esta versión de la GUI todavía no está publicada
  en el dominio.
  Posición, giro y velocidad conservan su última lectura hasta cinco segundos,
  con edad visible y sin cambios rápidos de apariencia. Ambos paneles usan
  el mismo giro IMU. Reset ajusta solo las referencias locales con lecturas
  válidas mostradas de menos de cinco segundos, una IMU calibrada y cuatro
  ruedas coherentes del mismo arranque y fuente. Conserva coordenadas,
  rutas, RPM y PID, y pausa la grabación X. La captura X y la vigencia
  interna de posición e IMU mantienen sus plazos de 500 ms.

- La recalibración provisional de IMU de las 22:11 aceptó 200 muestras,
  sin rechazos, errores ni huecos; habilitó sesgo y ángulo válidos.
  El montaje sigue suelto y no se ha validado su precisión final.

- Respaldo normal del STM32: se restauró y verificó el perfil
  `manual-imu`, fuente
  `44cc40feab5538418e26d9089e6863749b6eb27d1ad264b1e6408c9759d1a68f`,
  HEX `361109c0e930ff3e4ed657439db5637f90b85b0d64993374a7efd7c5d6bdb8e3`.
  El arranque físico posterior confirmó H/ACK, estado desarmado y las
  cuatro mediciones válidas, sin reinicios anómalos observados. La recarga
  borró la calibración previa en RAM. La IMU presentó inicialmente NACK
  (`fault=2`); `IMU RETRY` recuperó IDs 30/15 y muestras configuradas/válidas.
  La calibración de las 22:11 aceptó 200 muestras sin rechazos,
  sesgos X/Y/Z de 78/170/102 miligrados/s, cero errores/huecos, `cal=2`,
  banderas válidas y ángulo próximo a −0.04°. Sigue **provisional** porque
  el montaje continúa suelto; no valida precisión ni deriva.

- Histórico de Wi-Fi: ESP32 v19 se cargó y verificó en sus cuatro regiones,
  con NVS conservada y MAC `8c:8c:29:b2:a0:e8`, entonces en COM9. Aplicación SHA-256
  `c5b8866fe9ca4d3103d79985332526eb9859b207b532af3116452b30714e2c9e`.
  Es una prueba de `TCP_NODELAY` por socket: si la opción falla, cuenta el
  error y conserva el transporte anterior. `wifi_transport` añade
  `nodelay_set` y `socket_config_errors`; el cierre solo cierra sockets
  registrados para evitar el doble cierre de la ruta de apertura fallida
  del SDK. Conserva los 500 ms, 5 Hz, límites de sockets, JSON, recuperación
  GUI de v18, BLE y motores. El arranque confirmó `identity` 19, AP listo,
  H/ACK y estado desarmado, con `rx_bad=0` y sin reinicios anómalos observados.
  [Captura de arranque v19](Tests/evidence/imu_20261125/v19_boot_20261125_201439_791_esp.log).
  Se inició una captura de 120 s para repetir la aceptación de Safari;
  su evaluación sigue pendiente y no se declara resuelta la inestabilidad.

- Prueba histórica del RPLIDAR C1 del 25 de noviembre: se cargó temporalmente
  `lidar-diagnostic`, que bloquea las cuatro salidas de motor. `LIDAR CHECK`
  terminó por timeout de INFO, sin bytes recibidos ni errores UART durante
  la consulta. No se envió SCAN. Falta medir la alimentación del sensor y
  comprobar su conexión; no hay todavía un escaneo validado. Pasaron las
  35 suites portables. [Diagnóstico y conexiones](docs/LIDAR_C1_DIAGNOSTIC.md)
  y [evidencia de banco](Tests/evidence/lidar_20261125/summary.json).
  Después se restauró el perfil normal `manual-imu` indicado arriba;
  esa restauración corresponde al cierre del 25 de noviembre. La prueba
  del 26 usa otra vez `lidar-diagnostic`, como se indica arriba.

- En la aceptación de Wi-Fi v18, el usuario siguió viendo cortes y cambios
  entre WebSocket y HTTP en Safari en primer plano. La captura registró
  dos timeouts con `errno=11` (`EAGAIN`): de 1513 bytes solicitados se
  aceptaron 1204 y 1127 antes del fallo; después hubo `ECONNRESET` (104).
  Los bytes aceptados son progreso local de TCP, no entrega al celular;
  la causa del atasco sigue sin confirmar.
  [Captura v18](Tests/evidence/imu_20261125/v18_wifi_recovery_20261125_190721_898_esp.log).
  v18 había pasado preflight y 100 pruebas de GUI. Mantiene HTTP durante
  la comprobación de WebSocket y conserva el backoff después de conexiones breves. Añade
  diagnóstico de fallos de envío, sin cambiar los límites de tiempo ni
  el control de motores. v19 conserva esa recuperación y añade únicamente
  la prueba de socket y sus contadores, pendiente de aceptación física.

- Histórico de integración IMU del 25 de noviembre: se cargó y verificó
  el perfil STM32 `manual-imu`, fuente
  `ae554a12a5f8ee7eb1d8b75e49f0617f2a52712054a06ffd4723457d0612fd02`,
  HEX `004e0e6312b339ea302075bc5d7fed5d6d73ef522d147155310e675413bfe0a5`.
  ESP32 v16 incorporó I1 y su carga quedó verificada. La versión 17 añadió
  el cero local de referencias y se cargó entonces, con hashes verificados
  en las cuatro regiones y NVS conservada. Se identificó el ESP32 clásico
  ESP32-D0WD-V3 rev. 3.1, MAC `8c:8c:29:b2:a0:e8`, en COM9 (antes COM10).
  Aplicación SHA-256
  `bba028b0946f6f517d2c9ca37c32418ddd977b5cc10e5daee7ea5725971370a8`,
  40 fuentes, diez assets y RAM estática de 111 980 bytes.
  [Registro de carga v17](Tests/evidence/imu_20261125/esp32_v17_flash.log).
  El arranque posterior confirmó `identity` versión 17, AP listo en
  `192.168.4.1`, estado desarmado y ausencia de errores en la captura de 45 s.
- I1 añade ángulo relativo de IMU con CRC, edad, origen y validez. Se
  alterna con P1 a 10 Hz por flujo, con ACK primero y hasta 394 bytes
  frente al presupuesto UART de 480. La GUI tiene vigencia
  IMU independiente de las ruedas, de 500 ms. No hay fusión con odometría
  ni ejecución de Pure Pursuit. Pasaron 33 suites portables, 91 pruebas
  Node, 16 Python y 13 comprobaciones visuales en tres resoluciones sin
  scroll. La CI de los siete perfiles STM32 pasó en `99427f4`.
- Los resultados de calibración anteriores son **provisionales**: el
  usuario indicó que la IMU no estaba sobre una base estable y no solicita
  una calibración final.
  Una repetición anterior aceptó 200 muestras, sin rechazos; esto no
  establece precisión ni deriva formal. El ciclo de alimentación posterior
  borró la calibración en RAM. La repetición de las 18:45, con reposo
  confirmado por el usuario, completó 200 muestras sin rechazos, sesgos
  X/Y/Z de 118/127/93 miligrados/s, banderas 31 y ángulo próximo a −0.062°,
  sin errores ni huecos de muestreo. Esa captura precede a la carga del
  diagnóstico LiDAR y a la posterior restauración del perfil normal;
  ambas recargas borraron aquella calibración en RAM. Sus sesgos y banderas
  son históricos; la nueva repetición provisional de las 20:16 se describe
  en el estado actual. La calibración también se pierde al cortar alimentación.
  Montaje rígido y calibración
  final siguen pendientes.
  [Recalibración provisional](Tests/evidence/imu_20261125/imu_calibrate_20261125_184535_402.log).
  [Ensayo y límites](Tests/evidence/imu_20261125/summary.json).
- La versión anterior de la GUI publicada en [hub.kimi3d.com](https://hub.kimi3d.com) incluye «Poner referencias en
  cero»: giro, posición y cuentas/vueltas de esta sesión. Requiere todas
  las fuentes vigentes, conserva las coordenadas originales de las rutas
  y pausa la captura X. No cambia RPM, PID ni estado del vehículo.
  La publicación de `2244d93` verificó los diez assets. La aceptación física
  del ángulo por Wi-Fi y del botón de cero en el celular sigue pendiente.
- El 25 de noviembre se cargó la versión 15 al ESP32 de PCB1, MAC base
  `8c:8c:29:b2:a0:e8`, observado en COM10. Las cuatro regiones escritas
  verificaron sus hashes y se conservó NVS. Se observaron los contadores
  `wifi_transport`, introducidos en v15; no se capturó la línea inicial `identity`.
  Se conservan los límites de 264 RPM y 80 %. SHA-256 de aplicación:
  `7a5f6a961a8e24b4224ed6cec186405cc24549e4e2d8d0f6ade620a4e5ccafb9`.
- Durante aquella aceptación de Wi-Fi, la NUCLEO en COM8 ya coincidía con la fuente
  `c1d5536a282b69dcdb8c935642c6af80e51c48e35897c80070ad549bfec22846`
  y no se volvió a programar entonces. La actualización IMU posterior sí
  sustituyó ese firmware. En la captura inicial de reposo con v13, los 445 registros de
  control mantuvieron estado desarmado, `valid=15`, cero fallos y salidas
  en cero; los 686 registros del mando mantuvieron permiso cero, sin
  crashes. No se enviaron órdenes de movimiento.
- La carga inicial de v13 y el AP en `192.168.4.1` quedaron registrados. El usuario confirmó que su
  celular se une a A-CAR, abre la GUI local y actualiza cuentas, vueltas
  y velocidad al girar una rueda a mano, sin accionar motores. El Xbox no está disponible:
  reconexión, BLE + Wi-Fi simultáneos, memoria con el mando y pruebas
  físicas de X/Y siguen pendientes.
  [Registro del 25 de noviembre](Tests/evidence/wireless_20261125/load_status.json).
- Después se reportaron desapariciones intermitentes de la telemetría en v13.
  La v14 corrigió el orden de copia y lectura del reloj del ESP32 y
  evita borrar una muestra aún vigente por un paquete defectuoso aislado.
  Compiló y pasó 30 suites portables, 68 pruebas de GUI, 15 pruebas Python
  y la compilación CI de siete perfiles STM32; conserva el plazo de 1000 ms.
  Con v14, el usuario todavía veía guiones entre actualizaciones. Las capturas UART muestran 4.5–5
  instantáneas/s, `bad=0`, sin fallos de motor y duty cero.
  [Corrección y alcance](Tests/evidence/wireless_20261125/freshness_fix_status.json).
- Chromium con datos sintéticos constantes a 5 Hz y 100 RPM no mostró
  guiones en los fotogramas observados, ni en escritorio ni en móvil;
  los recortes antes/después fueron idénticos. Pausar la fuente 1250 ms
  sí produjo guiones. Las mutaciones síncronas del DOM no explican por sí
  mismas el parpadeo físico. El usuario confirmó Safari en iPhone,
  transporte **HTTP** y alternancia entre datos recientes y **Sin datos**.
  [Diagnóstico de render](Tests/evidence/wireless_20261125/render_diagnosis/results.json).
- La v15 incorporó permiso WebSocket
  explícito para Safari, corrige el plazo del handshake en sockets reutilizados
  y actualiza LRU con los envíos activos. El usuario confirmó **WebSocket**
  en Safari y lecturas estables tras recargar. En un tramo posterior de
  74.101 s se registraron 345 envíos WebSocket y cero rechazos, errores o
  timeouts; `api=7` y `accepts=3` quedaron sin cambios. Son contadores
  acumulativos, no tres clientes concurrentes. La edad de origen al formar
  el payload fue 206–418 ms; no es latencia extremo a extremo.
  Es una aceptación inicial de Wi-Fi sin Xbox: faltan diez minutos, dos
  clientes, coexistencia Bluetooth y pruebas físicas X/Y.
  [Aceptación inicial de Safari](Tests/evidence/wireless_20261125/safari_websocket_status.json).
- La práctica inicial usa un solo motor delantero izquierdo con el perfil
  `drv8871-bench`. Su PID, conexiones y prueba están en
  [DRV8871_BENCH.md](acar_control/DRV8871_BENCH.md).
- El usuario comprobó los cuatro pares de encoder con el mismo motor.
- La base de banco muestra cuentas, vueltas y velocidad por USB ST-LINK.
- El panel blanco incluye los cuatro encoders, una vista de rumbo y espacios
  para ultrasónico y LiDAR; estos dos últimos siguen pendientes de integración.
- Se conservan mediciones reales de encoders y comprobaciones del BMI088;
  la precisión de la navegación integrada todavía requiere ensayos.
- El archivo de fabricación de referencia es PCB1 del 11 de noviembre de 2026.
- La regulación de velocidad requiere caracterizar y ajustar cada conjunto en banco.
- La base `acar_control` integra los cuatro lazos, PWM, armado y timeout por USB.

El orden de integración y los criterios de aceptación están en
[CONTROL_PLAN.md](docs/CONTROL_PLAN.md). Primero se comprobarán Bluetooth y
Wi-Fi simultáneos; después X/Y, calibración y PID por rueda, IMU,
ultrasónico, odometría en el piso, Pure Pursuit y LiDAR.

Como antecedente de la preparación offline del 24 de noviembre, el ESP32
con revisión 12 había registrado error 86 al reservar 3732 bytes para
Bluetooth. Se preparó la candidata 13 con perfil Wi-Fi dinámico y menos
memoria duplicada. Ese estado histórico precede a la carga del día 25.

La versión 13 conserva el JSON de telemetría con menos almacenamiento
intermedio. Después de un error de asignación, solo permite solicitar de
nuevo la búsqueda si no hay dispositivos pendientes/listos ni propietario,
la radio está preparada y existe margen de memoria. Las comprobaciones se
espacian cinco segundos; esto no concede permiso a motores ni modifica claves.

Antes de una futura carga, `tools/verify_esp32_build.py` comprueba fuentes,
binarios, imagen del SDK y particiones y genera un plan local de cuatro
regiones que conserva NVS. La herramienta no abre puertos ni programa placas:

```text
python tools/verify_esp32_build.py --build-dir build/esp32-manual-drive --boot-app0 <SDK>/tools/partitions/boot_app0.bin --receipt build/esp32-manual-drive/preflight.json
```

## Archivos

| Ruta | Contenido |
|---|---|
| `acar_encoder_bench/` | Firmware de banco de cuatro encoders y compilación PowerShell |
| `acar_encoder_bench/dashboard/` | Panel local y protocolo de telemetría |
| `acar_control/` | Firmware de regulación, protocolo USB y pruebas |
| `hardware/pcb1_2026-11-11/` | Referencia de fabricación y auditoría de conexiones |
| `docs/CONTROL_PLAN.md` | Etapas de puesta en marcha, ajuste y automatización del carro |
| `Core/`, `Drivers/` | Soporte STM32 y proyecto original de adquisición de un motor |

El proyecto CubeIDE original en la raíz corresponde al banco anterior de un
motor. La base A-CAR usa su propio `main.c` y el script de compilación de
`acar_encoder_bench`. Para revisar el mapa final consulta la auditoría de hardware.

## Panel

Desde `acar_encoder_bench/dashboard`, ejecuta
`py -3 -m http.server 8765 --bind 127.0.0.1`.
Abre `http://localhost:8765` en Chrome o Edge y selecciona ST-LINK a
230400 baudios. El modo Demostración permite revisar las vistas con datos
simulados.

## Compilación STM32

En PowerShell ejecuta
`./acar_encoder_bench/build.ps1 -ToolchainBin '<directorio tools/bin de GNU Tools for STM32>'`.
El script produce el ELF y el HEX en `acar_encoder_bench`.
Los binarios se generan localmente. El código y los resultados de validación
se conservan mediante commits.

Las licencias de ST y Arm se incluyen en sus directorios de dependencias.

El firmware de regulación se compila con
`python tools/build_firmware.py --target motor-control --toolchain-bin '<tools/bin>'`.
Su protocolo y secuencia de prueba están en [acar_control/README.md](acar_control/README.md).

La prueba de un solo motor con módulo DRV8871 usa el perfil separado
`drv8871-bench`. Su cableado y puesta en marcha están en
[DRV8871_BENCH.md](acar_control/DRV8871_BENCH.md).

El banco de tres DRV8871 usa `--target drv8871-three`, con PID independiente
para LF, RF y LB y RB deshabilitado. El cableado conserva los pines de PCB1:
[DRV8871_THREE_WIRING.md](acar_control/DRV8871_THREE_WIRING.md).

La distribución de dos delanteros independientes y dos traseros en un
driver compartido usa `--target drv8871-rear-pair`: tres lazos y cuatro
encoders. Consulta [DRV8871_REAR_PAIR.md](acar_control/DRV8871_REAR_PAIR.md).
La prueba con potencia depende de validar el consumo conjunto y la alimentación.

## Histórico: diagnóstico y pruebas — 22 de noviembre de 2026

La investigación inicial se hizo sin conectar placas, abrir puertos ni accionar motores.
El STM32 quedó cargado y verificado el 22 de noviembre con el perfil
`manual-imu` de la revisión `ecc7a3b`. En ese momento el ESP32 conservaba su
versión anterior y la corrección inalámbrica aún requería cargarlo. Los
resultados de esta tabla proceden de capturas anteriores:

| Evidencia | Conclusión y límite |
|---|---|
| Referencia de 330 revoluciones por minuto; medidas LF/RF de 328.607/339.208 y LB/RB de −5.3/0, con salida trasera al 100 %. | Las delanteras respondieron. El usuario vio girar las cuatro: faltaba realimentación trasera fiable, no se demostró una rueda detenida. |
| LB después de reinsertar el conector: B alto, cuentas entre −1385 y −1384. | Falta distinguir encoder/cable de entrada LB de la PCB. |
| RB después de reiniciar y observar solo por serie: de 0 a 3800 cuentas y cuatro estados A/B al girarlo a mano. | Puede contar; la interferencia de la depuración sobre LPTIM2 sigue como hipótesis, sin aislar completamente su origen. |
| Wi-Fi anterior: 10 respuestas coherentes de 24, 14 fallos y separación máxima de 1.4 segundos entre muestras nuevas. | Hubo telemetría útil, pero no continuidad suficiente. |

Fuentes: [captura de encoders y potencia](Tests/evidence/encoder_feedback_20261122/summary.json)
y [validación Wi-Fi anterior](Tests/evidence/wifi_telemetry_20261122/wifi_api_validation.json).
El primer paro no quedó capturado antes de reiniciar el ESP32; no se midió
corriente y su causa permanece sin confirmar.

En la comprobación posterior a la carga y al RESET físico, LB acumuló 1857
cuentas en un sentido y tuvo un cambio neto de −3202 en el contrario.
Aparecieron los cuatro estados A/B, sin errores de lectura de encoder;
las salidas permanecieron en cero y no hubo señales de fallo de driver.
El usuario confirmó que había movido o reinsertado el conector. El fallo
B-alto anterior no se reprodujo: un contacto intermitente es posible, pero
conector, reinicio y firmware cambiaron entre ensayos, por lo que no se
atribuye la recuperación a una sola causa. No fue una prueba PID con potencia.
[Capturas y verificación de LB](Tests/evidence/lb_encoder_20261122/summary.json).

Después se accionaron individualmente los cuatro motores, con las ruedas
levantadas y pulsos solicitados de tres segundos, limitados al 25 %. Los
promedios de las muestras al 25 % fueron LF 75.4, RF 77.9, LB 77.9 y RB 78.3
revoluciones por minuto. Cada encoder acumuló cuentas con el signo esperado;
las cuentas de las ruedas no seleccionadas no cambiaron y sus salidas
permanecieron en cero. Se
confirmó STOP y reposo final en los cuatro ensayos, sin errores de lectura
de encoder ni señales de fallo de driver. Fue una prueba de accionamiento
y realimentación con Kp, Ki y Kd en cero, no una validación de seguimiento PID.
[Capturas y resultados por motor](Tests/evidence/motor_checks_20261122/summary.json).

**Recuperación.** Reiniciar el ESP32 no elimina un fallo enclavado en el
STM32. La versión nueva permite solicitar recuperación manteniendo B un
segundo, con palanca centrada y A/RB/Y sueltos. El STM32 exige salidas
deshabilitadas, cuatro mediciones válidas y recientes, reposo y entradas de
fallo de driver inactivas durante 500 milisegundos. Aceptarla deja el carro
desarmado; se necesita RB+A de nuevo. Conserva el diagnóstico histórico.
Esto explica cómo puede persistir un bloqueo, sin identificar el disparador
del paro original ni sustituir la reparación de un sensor.

**Hipótesis DRV8874.** TI documenta que la regulación ciclo por ciclo necesita
otro flanco de entrada después de recortar corriente y no admite esa
regulación con entrada fija al 100 %. En ese modo nFAULT también puede
indicar recorte. La auditoría encuentra resistencias de IMODE hacia tierra,
pero no confirma sus valores ensamblados. Comprobar IMODE, VREF, RIPROPI y
señales antes de atribuirles el paro; se mantiene la supervisión de nFAULT.
[TI, tabla 6 y sección 7.3.3.2.2](https://www.ti.com/lit/ds/symlink/drv8874.pdf).

**Transmisión recomendada.** Primero probar ESP32 como estación de una red
de 2.4 GHz compartida por computadora y teléfono. Abrir su IP local y usar
`/ws`, con `/api/telemetry` como alternativa, ambos de solo lectura. Se
conserva A-CAR directo por defecto y como alternativa al arranque. Espressif
clasifica STA+BLE conectado como estable y SoftAP con clientes+BLE como
soportado pero inestable; orienta la comparación, sin demostrar la causa
de «Failed to join». [Coexistencia ESP32](https://docs.espressif.com/projects/esp-idf/en/v5.0/esp32/api-guides/coexist.html).

Conservar `esp32/manual_drive/NetworkCredentials.h` local e ignorado. Para
STA, añadir `ACAR_WIFI_STA_SSID`, `ACAR_WIFI_STA_PASSWORD` y
`ACAR_WIFI_STA_TIMEOUT_MS`; SSID vacío mantiene el modo directo.
`ACAR_WIFI_SSID`, `ACAR_WIFI_PASSWORD` y `ACAR_WIFI_AP_CHANNEL` configuran el
AP. No publicar contraseñas. El perfil se fija al arrancar y no cambia
mientras se conduce. Detalles: [README del ESP32](esp32/manual_drive/README.md).

Pendientes después de cargar el STM32 y comprobar LB a mano:

1. Si reaparece el fallo de LB, con batería y USB desconectados intercambiar
   temporalmente LF y LB completos para distinguir encoder/cable de PCB;
   registrar y restaurar conexiones, siempre sin alimentación al cambiarlas.
2. La carga, RESET y prueba manual de LB ya se completaron, además de los
   cuatro pulsos individuales al 25 % con lectura de sus encoders. Sigue
   comprobar regulación PID y respuesta bajo carga por etapas.
3. La revisión del ESP32 y el STM32 ya se cargaron y verificaron el 24 de
   noviembre. Con ruedas levantadas, comprobar
   diagnóstico, recuperación por B y que recuperar, reconectar o reiniciar
   nunca arme motores.
4. Con realimentación resuelta, probar una rueda a baja referencia y luego
   las cuatro en modo normal; guardar cualquier paro antes de reiniciar.
5. Comparar STA y AP desde teléfono y computadora con Xbox conectado:
   pérdidas, edad, memoria y pila mínimas; después probar sin USB. Dejar
   máxima potencia pendiente hasta resolver sensores y corriente del driver.
6. El editor de waypoints ya permite añadir, mover, borrar, ordenar y
   guardar/cargar rutas en metros, con importación/exportación JSON.
   La actualización del 23 de noviembre incorpora captura con X de la posición
   relativa estimada, con llantas de 68 mm y separación de 200 mm informadas
   por el equipo. La GUI ya está publicada en https://hub.kimi3d.com;
   la carga de estos nuevos firmwares se completó el 24 de noviembre.
   Sigue integrar Pure Pursuit con posición/rumbo válidos, límites y activación explícita.
   Los requisitos están en [el plan de navegación](docs/CONTROL_PLAN.md#waypoints-y-seguimiento-de-rutas).

Verificación sin placas: los siete perfiles STM32 y el ESP32 compilan;
pasaron 22 suites C/C++, la reproducción con entradas guardadas y 30 pruebas
JavaScript. Chrome local con datos sintéticos comprobó el diagnóstico,
exportación y conservación del historial al vencer los datos. El panel
principal cabe sin desplazamiento en 1366×768, 1440×900 y 1920×1080.
Esto verifica software, no estabilidad de radio ni corriente del motor.
Los recibos y hashes están en
[la evidencia de investigación](Tests/evidence/offline_investigation_20261122/investigation.json).

Para repetir las regresiones: `python tools/run_host_tests.py --compiler gcc --cxx g++`.
Con Zig instalado, usar `--compiler '<ruta a zig>'`; añadir
`--gui-dir telemetry_hub` si también está disponible ese repositorio.
La comprobación visual opcional es `node tools/check_gui_headless.cjs`,
con Playwright y Chromium instalados. `ACAR_PLAYWRIGHT_MODULE` y
`ACAR_CHROME_BINARY` permiten usar instalaciones existentes. Esa prueba
crea únicamente un servidor en loopback y datos sintéticos; sus resultados
quedan en `build/gui-qa/`.

La actualización de waypoints pasó 27 suites portables C/C++, reproducción
de datos guardados, 59 pruebas JavaScript e interoperabilidad de tramas C/JS.
Chrome comprobó 32 casos del editor y de captura con X, sin errores de página
y sin scroll en 1280×720, 1366×768, 1440×900 y 1920×1080. Los siete perfiles
STM32 y el ESP32 compilan. Esta validación usa datos sintéticos; todavía no
comprueba la precisión de navegación física ni ejecuta Pure Pursuit.

El modo alto de Y se limitó después al 80 %: referencia máxima ±264 RPM y
PWM máximo 0.8, mientras el modo normal conserva ±80 RPM y PWM 0.25.
La carga a ambos procesadores se completó el 24 de noviembre. Este cambio no sustituye el
diagnóstico del paro observado al 100 %; requiere una prueba física posterior.

En la comprobación del arranque del 24 de noviembre, ESP32 anunció versión 10, máximo 264 RPM y
límite de salida 80 %. El enlace registró 59 conjuntos de telemetría y 133
poses sin errores de tramas; STM32 informó cuatro encoders válidos, cero
fallas y salidas desarmadas. No se enviaron comandos de movimiento ni se
probó todavía la pulsación física de X. La evidencia de programación,
verificación y arranque está en
[el recibo de carga](Tests/evidence/firmware_load_20261124/load_status.json).
Ese registro es histórico; la actualización posterior del ESP32 a v13
consta en [el recibo del 25 de noviembre](Tests/evidence/wireless_20261125/load_status.json).

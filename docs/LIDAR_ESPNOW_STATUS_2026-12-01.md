# LiDAR inalámbrico: estado del 1 de diciembre de 2026

## Hardware que sí se cargó y verificó

- STM32 `autonomous-lidar`, fast-r2: HEX
  `1e185c5a0245957cdf7122aaf07f6df24944ea1edac043b94c07a209af2c0619`.
- ESP32 del carrito 38: aplicación
  `68f1fa08b1451fdbc0096df1a9df0f06ac10269cb34ecf0cd2b1eee63faf6019`.
  Carga de aplicación y arranque verificados, con particiones/NVS idénticas.
  La identidad confirmó versión 38, ESP-NOW listo y control desarmado.
- Receptor extra 7, cargado el 1 de diciembre: aplicación
  `b5202dd921dce686db0dca00a87935dfe3598e21dbbb4735b79735e613a6fa65`.
  La carga fue solo de aplicación y conservó idénticos los 24576 bytes de
  particiones/NVS. Su arranque confirmó versión 7, `ready=1` y UART APB a
  230400 (230423 reportados). Una captura pasiva recibió 74 mensajes normales
  y 13 estados LiDAR, sin JSON malformado; 37 estados de control estaban
  desarmados, sin fallos y con las cuatro salidas en cero. El sensor estaba
  detenido: esto todavía no verifica continuidad de nubes ni creación del mapa.

La programación del ESP32 fue exclusivamente de aplicación. Los 24576 bytes
de particiones/NVS comparados antes y después quedaron idénticos. Se confirmó
arranque v38 desarmado y UART configurado a 460800, con 460929 reportados por
el periférico. El STM32 produjo 39 estados pasivos desarmados, sin fallos,
cuatro encoders válidos y las cuatro salidas en cero.

Después se retiró ST-LINK: el carrito quedó solo en pila y el extra solo por
USB, con sus pines libres. La calibración IMU por C1 fue aceptada: flags 31,
calibración 2, fallo 0 y P1 válida. No se enviaron comandos de movimiento.

## Qué demostraron los ensayos

El primer ensayo con UART rápido entregó 12 nubes completas. Cuatro tenían
menos de 500 ms de edad al punto medio; el ensayo anterior no tenía ninguna.
La media bajó de 649 a 537 ms. Durante el intervalo activo, los 55 estados de
control mostraron velocidades y salidas en cero, sin fallos. No hubo nuevos
errores de paquetes, abortos de familias, acumulación UART ni aplazamientos.
Estos números son edades declaradas/conservadas del transporte, no una medida
de precisión del sensor ni un reloj sincronizado de extremo a extremo.

La GUI mostró puntos, pero el mapa no se completó. Un ensayo posterior recibió
solo una nube; tenía 472.5 ms de edad pero sus tres testigos fueron enviados
por STM32 con `valid=0`, por lo que se rechazó correctamente para mapear.
Los P1 normales válidos no permiten inventar los testigos densos que faltaban.
La causa interna concreta de esa selección inválida todavía no está medida.

La captura también registra la renovación C1, solicitud 3, operación 16,
rechazada con `STALE`. Ese ACK se originó en el ESP32, que aplicaba al sensor
el mismo filtro de eco reciente del control de motores. La captura por sí sola
no separa la espera de paquete de 150 ms del filtro de eco de 600 ms.

Además, el receptor podía sustituir el contenido completo de su ensamblador
LiDAR antes de preparar su línea USB. Dos publicaciones de nube desaparecieron
entre publicaciones de estado, sin quedar contadas como errores de fragmentos.

En esos ensayos iniciales todavía no se guardó un mapa inalámbrico terminado.
La grabación con cero nubes no equivalía a un mapa útil. El ensayo corregido
del final de este documento sí produjo un mapa estático guardado.

## Correcciones de GUI comprobadas

La GUI pasó 375 pruebas. Mantiene blanco y sin scroll el panel.

- START puede esperar hasta 1500 ms por un core nuevo; conserva la validación
  final de 600 ms, reposo y estado del sensor.
- RENEW utiliza un L4 propio de menos de 1000 ms, vinculado a carrito, arranque,
  cliente y token. Si vence entre publicaciones, espera como máximo 500 ms por
  otro L4, sin rejuvenecer el anterior. No autoriza ni renueva motores.
- Crear mapa prepara la grabación con posición reciente, nombre y montaje
  confirmado, antes de la siguiente nube. Cada nube sigue pasando los límites
  de edad, referencia, testigos y movimiento. Finalizar/Guardar exige al menos
  tres nubes útiles y celdas ocupadas.

## Correcciones ESP32 cargadas

ESP32 del carrito 38 conserva identidad y espera de paquete menor de 150 ms.
La política de eco de 600 ms se mantiene para PID, START del sensor y comandos
de movimiento. Solo STOP y RENEW del sensor se añaden a las excepciones de
parada/supervisión existentes. El STM32 conserva propietario, token, secuencia
y vencimiento de tres segundos. No se cambia el firmware STM32 fast-r2.

La versión 38 compila y pasó 75 suites portables más la reproducción de
motores. Preflight local: 51 fuentes y binarios verificados, sin escribir
hardware. Aplicación SHA-256:
`68f1fa08b1451fdbc0096df1a9df0f06ac10269cb34ecf0cd2b1eee63faf6019`.

El receptor 7, ya cargado y comprobado en reposo, impide aceptar otra publicación LiDAR mientras una nube completa
espera preparación USB. La consume o vence con su límite existente de 300 ms;
la telemetría normal sigue teniendo prioridad. Los ensayos siguientes
comprobaron la recepción de nubes durante el escaneo.

## Ensayo con carrito 38 y receptor 7

Tras volver a receptor solo por USB y carrito solo por pila, la calibración
IMU fue aceptada y P1 quedó válida con X/Y en cero. La captura de la GUI
recibió 109 nubes completas y 438 estados LiDAR, sin JSON malformado ni
errores de campos/CRC. De esas nubes, 103 contenían tres testigos válidos;
36 cumplieron el límite de edad de 500 ms al punto medio. Son dos conteos
distintos y no implican 36 nubes integradas.

El estado LiDAR mantuvo el mismo permiso activo durante aproximadamente
79.9 segundos de reloj STM32, con renovaciones, hasta la parada solicitada.
START y STOP tuvieron ACK aceptado. Los contadores finales del receptor
mostraron cero descartes de cola/USB y cero rechazos. Esto no mide una tasa
de entrega RF ni sustituye una prueba con Xbox y motores en movimiento.

Los 1216 estados de control conservaron estado desarmado y salidas en cero.
Hubo variación de cuentas/posición y el usuario confirmó haber movido el
carrito o alguna rueda; no se interpreta como deriva de una prueba estática.

El mapa permaneció en cero nubes. Una P1 normal inválida transitoria borró
la pose de presentación; `LiveLidarMap.setPose(null)` llamó a `stop()` y pasó
la grabación de `building` a `ready`. Después llegaron nubes elegibles, pero
el modelo ya había terminado la grabación. El análisis de las clases reales
no detectó cambio de sesión, arranque, fuente ni reset del receptor en esa
captura. Se corrigió la pausa de grabación sin relajar las reglas de
integración ni conservar una pose como fresca. Una posición nueva y reciente
de la misma referencia permite continuar; los cambios de fuente, referencia
o conexión siguen deteniendo la grabación. La auditoría independiente y las
375 pruebas de GUI pasaron.

## Mapa estático finalizado y guardado

El segundo ensayo, con el conjunto inmóvil y la corrección de GUI, finalizó
y guardó un mapa de 12 nubes temporizadas. El archivo pasó `parseLidarMap`
de producción: 90 celdas ocupadas, 1458 libres, resolución de 10 cm.
SHA-256 del JSON:
`fe60600143c2964d48ec7dd8be03016e3a348b27c49d81479956259d11b88326`.
Una copia local está en
`Reports/Lidar_Wireless_2026-12-01/Prueba-ESP-NOW-estatica-provisional-2026-12-01.json`.
El mapa y los registros ambientales no se publican en Git; solo se guarda
evidencia resumida y hashes.

La captura incluyó 39 nubes completas y 14 cumplieron la edad al punto medio.
Los 624 estados de control estaban desarmados, sin fallos, con velocidades y
salidas en cero; X/Y se mantuvieron exactamente en cero. Hubo una línea
malformada al abrir USB, antes de la identidad `gateway ready`; no hubo JSON
malformado después de ese arranque ni errores de CRC/campos LiDAR.
La parada recibió ACK aceptado y el último L4 quedó inactivo, con token cero.

## Próximas pruebas

Se completó después una maniobra lenta con Xbox y LiDAR, guardando un mapa
de 128 nubes totales, con reposo y recorrido. Las cuatro ruedas dieron
realimentación y no se registraron fallos de motor/driver en los 862 estados
de la ventana revisada. El usuario no midió la distancia física. El detalle
está en [la prueba de conducción manual](LIDAR_MANUAL_MAPPING_TEST_2026-12-01.md).

Falta medir el montaje del LiDAR y validar desplazamientos con referencias
físicas. Los giros, recorridos más largos, relocalización y precisión móvil
todavía necesitan sus propios ensayos.

Pendiente técnico medido en software: una interrupción entre la lectura de
`now` y el bloqueo de `NavigationPose` puede producir una edad unsigned
incorrecta y limpiar la historia de testigos. Un harness aislado reprodujo
esa ventana y comprobó una corrección mínima, todavía sin aplicar al STM32.
No se atribuye por eso cada testigo inválido de las capturas a esa causa.
La GUI sigue rechazando esas nubes para mapear y conserva el borrador en pausa.

Los montajes `(0,0,0)` usados hasta ahora son referencias provisionales del
sensor. Estos ensayos no validan SLAM, precisión móvil, evitación de obstáculos
ni fusión del LiDAR en Pure Pursuit.

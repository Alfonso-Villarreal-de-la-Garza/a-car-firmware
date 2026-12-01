# LiDAR inalámbrico: estado del 1 de diciembre de 2026

## Hardware que sí se cargó y verificó

- STM32 `autonomous-lidar`, fast-r2: HEX
  `1e185c5a0245957cdf7122aaf07f6df24944ea1edac043b94c07a209af2c0619`.
- ESP32 del carrito 37: aplicación
  `411c77fb26220802e5f75170fba6f253537c367c6a8ddca6b399b4612f92cdf4`.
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
arranque v37 desarmado y UART configurado a 460800, con 460929 reportados por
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

**No hay todavía un mapa inalámbrico terminado y guardado de estos ensayos.**
La GUI llegó a preparar una grabación con cero nubes; no equivale a un mapa útil.

## Correcciones de GUI comprobadas

La GUI pasó 373 pruebas. Mantiene blanco y sin scroll el panel.

- START puede esperar hasta 1500 ms por un core nuevo; conserva la validación
  final de 600 ms, reposo y estado del sensor.
- RENEW utiliza un L4 propio de menos de 1000 ms, vinculado a carrito, arranque,
  cliente y token. Si vence entre publicaciones, espera como máximo 500 ms por
  otro L4, sin rejuvenecer el anterior. No autoriza ni renueva motores.
- Crear mapa prepara la grabación con posición reciente, nombre y montaje
  confirmado, antes de la siguiente nube. Cada nube sigue pasando los límites
  de edad, referencia, testigos y movimiento. Finalizar/Guardar exige al menos
  tres nubes útiles y celdas ocupadas.

## Corrección del carrito pendiente de carga

ESP32 del carrito 38 conserva identidad y espera de paquete menor de 150 ms.
La política de eco de 600 ms se mantiene para PID, START del sensor y comandos
de movimiento. Solo STOP y RENEW del sensor se añaden a las excepciones de
parada/supervisión existentes. El STM32 conserva propietario, token, secuencia
y vencimiento de tres segundos. No se cambia el firmware STM32 fast-r2.

La candidata 38 compila y pasó 75 suites portables más la reproducción de
motores. Preflight local: 51 fuentes y binarios verificados, sin escribir
hardware. Aplicación SHA-256:
`68f1fa08b1451fdbc0096df1a9df0f06ac10269cb34ecf0cd2b1eee63faf6019`.

El receptor 7, ya cargado y comprobado en reposo, impide aceptar otra publicación LiDAR mientras una nube completa
espera preparación USB. La consume o vence con su límite existente de 300 ms;
la telemetría normal sigue teniendo prioridad. Falta comprobar físicamente
ese comportamiento durante el escaneo.

## Próximo ensayo

Cargar la candidata 38 del carrito, conservar STM32 fast-r2 y receptor 7, volver a receptor
solo por USB y carrito solo en pila. Recalibrar tras el apagado, mantener Xbox
apagado y preparar el mapa antes de START. Registrar continuidad, renovaciones,
edades, testigos válidos y contadores de receptor. No aceptar una nube inválida
para conseguir el mapa. Si se integran tres o más, finalizar, guardar el JSON
y detener el sensor. Después comprobar Xbox sin movimiento y luego conducción
lenta por separado.

Los montajes `(0,0,0)` usados hasta ahora son referencias provisionales del
sensor. Estos ensayos no validan SLAM, precisión móvil, evitación de obstáculos
ni fusión del LiDAR en Pure Pursuit.

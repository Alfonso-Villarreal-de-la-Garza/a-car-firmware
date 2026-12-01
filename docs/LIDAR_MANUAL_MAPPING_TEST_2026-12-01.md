# Prueba de mapeo LiDAR con conducción manual — 1 de diciembre de 2026

Se comprobó el flujo Xbox por Bluetooth → ESP32 del carrito → STM32, junto con
LiDAR → STM32 → ESP-NOW → receptor USB → GUI local. El carrito funcionó solo
con pila; COM10 correspondía al ESP32 extra conectado por USB a la computadora.
No se modificaron firmware, ganancias ni protecciones durante esta prueba.

## Preparación y ejecución

- STM32 `autonomous-lidar` fast-r2, ESP32 del carrito v38 y receptor v7.
- Tras recuperar la realimentación de LB, el usuario calibró con Menu y dejó
  el conjunto quieto. La GUI mostró rumbo válido y carrito desarmado.
- Se creó `Prueba ESP-NOW movimiento provisional 2026-12-01` y se inició el
  sensor por la GUI. El mapa acumuló primero nubes en reposo.
- Se solicitó un avance corto y lento con RB + A, sin Y, LB, Menu ni Reset.
  El usuario confirmó que terminó. La distancia física no se midió.
- Se finalizó y descargó el mapa, se envió STOP del sensor y la GUI confirmó
  `LiDAR detenido`. El carrito quedó desarmado.

## Resultado observado

El archivo descargado pasó el validador `parseLidarMap` de producción:

- 128 nubes temporizadas integradas en total, incluyendo reposo y recorrido.
- 321 celdas ocupadas y 4618 libres, con celdas de 10 cm.
- Odometría final observada: X = 1.037 m, Y = 0.021 m.
- SHA-256 del mapa: `c460878b75d41653a3b7da71ee337f4448a8f7a3c8b792619bdfa29bb4e49a0f`.

En la ventana revisada hubo 862 estados de control: ninguno registró fallo de
motor ni driver y los cuatro encoders permanecieron válidos. Se observaron
60 estados de marcha, en un tramo de 12.84 segundos del reloj STM32. Las
cuatro ruedas reportaron velocidad; LB también recuperó avance de cuentas.
Sus máximos de velocidad medida estuvieron entre 27.1 y 32.1 revoluciones
por minuto. Xbox permaneció conectado y supervisado durante esas muestras;
la mayor edad de confirmación del STM32 reportada fue de 151 ms.

Las ganancias reportadas fueron Kp = 0.002, Ki = 0.003 y Kd = 0 en las cuatro
ruedas, sin cambios durante el tramo de marcha. Las referencias estuvieron
entre 3 y 24 revoluciones por minuto. Estos son parámetros observados de
esta ejecución, no una declaración de ajuste óptimo.

El estado LiDAR mantuvo el mismo permiso durante el tramo de marcha. La
parada posterior fue aceptada y terminó con el sensor inactivo y token cero.
Esto documenta convivencia en esta maniobra, no una garantía para cualquier
carga de radio, distancia o duración.

Se recibieron 262 nubes de la prueba: 250 contenían tres testigos válidos y
12 fueron solo para visualización por testigos inválidos. El análisis de
edades/testigos y límites de movimiento identificó 130 candidatas elegibles;
ocho elegibles tenían desplazamiento XY entre sus testigos. La GUI finalizó
128 nubes en total. La elegibilidad calculada no sustituye un diario real de
aceptación por nube ni reconstruye tiempos de llegada del computador.

En los contadores acotados a la prueba no hubo nuevos fallos de envío,
descartes LiDAR, acumulación UART ni descartes USB/cola del receptor. Hubo dos
abortos de una familia normal de telemetría y una sustitución de ensamblaje
parcial normal; no se interpretan los contadores como una tasa de pérdidas RF.

El mapa no conserva un diario de cada aceptación. El total de 128 no debe
presentarse como 128 nubes integradas mientras el carrito estaba avanzando.

Una copia local está en
`Reports/Lidar_Wireless_2026-12-01/Prueba-ESP-NOW-movimiento-provisional-2026-12-01.json`.
La captura lógica completa se descargó como
`C:/Users/alfon/Downloads/A-CAR-capture-2026-12-01T07-06-38-987Z (2).log`;
SHA-256 `0cfe894bd6009ff47d862a02655366cc7cc64f362972856582e9a518d97a3940`.
Ese archivo contiene historia previa: el análisis del ensayo debe limitarse
al arranque 1719953159, referencia 4 y prueba de sensor 1, alrededor del
intervalo STM32 de 1547712 a 1736365 ms y su parada posterior.

## Alcance

El resultado verifica el flujo de funcionamiento en esta maniobra corta.
El montaje `(0,0,0)` sigue siendo provisional y no medido. Al no existir una
distancia física de referencia, no se calcula error de distancia ni precisión.
No valida SLAM, relocalización, evitación de obstáculos ni una ruta larga.
Los mapas y capturas ambientales se conservan localmente; Git contiene
únicamente documentación y evidencia resumida.

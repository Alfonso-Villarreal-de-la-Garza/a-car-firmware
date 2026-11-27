# Mapa offline y comparación LiDAR — A-CAR

## Objetivo y estado

Crear una referencia fija del entorno, guardarla en la computadora y superponer
mediciones posteriores para comprobar su correspondencia. Todo puede funcionar
sin internet: adquisición en el carrito, transporte local y procesamiento en la PC.
Mapear construye la referencia; localizar estima dónde está el carrito dentro de ella.

El primer ensayo ya está preparado en
[`Reports/LidarMapTest/index.html`](../Reports/LidarMapTest/index.html). Es una
reproducción de datos reales grabados, no una conexión al carrito. Usa la captura
corregida de 30 segundos del 26 de noviembre: 128 nubes completas, sin errores CRC
ni conjuntos incompletos. Las primeras 64 crean el mapa; las otras 64 se comparan
después, sin modificarlo. Son datos de la misma sesión en reposo: comprueban
consistencia del procesamiento, no precisión absoluta ni localización al conducir.

## Metodología para el mapa real

1. **Preparar un entorno verificable.** Elegir una zona con paredes y objetos fijos.
   Marcar físicamente el inicio y su dirección cero; medir varias distancias con
   cinta para disponer de una comprobación independiente del LiDAR. Fijar el sensor
   horizontal y medir su desplazamiento y ángulo respecto al centro del carrito.
2. **Registrar, sin construir el mapa en el microcontrolador.** Guardar puntos
   originales del LiDAR con tiempos, calidad y revoluciones completas; también
   encoders, pose de odometría y estado/tiempo de la IMU. Conservar los archivos
   originales. La computadora reconstruirá el mapa offline. El primer ensayo
   físico debe hacerse quieto; después se pueden usar varias posiciones conocidas.
3. **Construir y revisar la referencia.** Convertir cada retorno válido a metros,
   situarlo en un mismo marco y acumular evidencia por celda. Antes del impacto,
   el rayo aporta espacio libre; el impacto aporta un obstáculo; lo no observado
   permanece desconocido. Un retorno cero no demuestra espacio libre. Revisar
   paredes duplicadas, escala y cierre de la trayectoria antes de aceptar el mapa.
   Para un recorrido continuo harán falta alineación de escaneos y, posteriormente,
   SLAM con corrección de deriva; acumular nubes usando solo odometría no basta.
4. **Guardar una versión congelada.** Exportar mapa, resolución, origen, ejes,
   montaje del sensor, parámetros, datos de procedencia y un `map_id`. Conservar
   JSON para nuestra aplicación y PGM/YAML para intercambio. Las rutas deberán
   declarar ese mismo marco y versión. Poner la GUI en cero solo cambia referencias
   de visualización; no debe mover un mapa guardado ni sus waypoints.
5. **Comparar una captura nueva.** Volver a una pose inicial conocida y cargar el
   mapa congelado. Primero comprobar quieto; después traslaciones y giros medidos.
   Transformar la nube nueva al marco del mapa, superponerla y calcular cobertura,
   puntos coincidentes y distancia a obstáculos conocidos. Probar también un
   objeto añadido: debe aparecer como cambio local, sin reescribir la referencia.
   Si casi toda la nube queda desplazada, revisar la pose/alineación antes de
   interpretar los puntos como obstáculos nuevos.

Transformación necesaria, usando vectores columna en metros:

```text
p_mapa = T_mapa_carrito(t) · T_carrito_lidar · p_lidar
```

La segunda transformación es el montaje fijo; la primera es la pose del carrito
en cada instante. Los tiempos deben ser coherentes. En el prototipo ambas son
identidad y se supone que el LiDAR permanece inmóvil. No se estima una pose nueva.

## Qué compara el prototipo

| Dato | Definición inicial |
| --- | --- |
| Marco | `lidar_local_reference`: X a la derecha del sensor, Y hacia su cero |
| Resolución | 0.10 m por celda; tamaño de almacenamiento, no precisión garantizada |
| Mapa | Ocupado, libre o desconocido/incierto; evidencia limitada por celda |
| Fuente | Flujo L1: 180 sectores de 2°, con el retorno más cercano de cada sector |
| Tolerancia | 0.20 m respecto al centro de una celda ocupada; provisional |
| Cobertura | Puntos nuevos que caen en celdas conocidas / puntos nuevos válidos |
| Coincidencia | Puntos dentro de tolerancia / puntos en celdas conocidas |
| Soporte total | Puntos conocidos y coincidentes / todos los puntos válidos |
| Sin solapamiento | Cobertura menor a 50%; criterio provisional, sin concluir alineación |

Los puntos desconocidos se identifican aparte; no se califican automáticamente
como errores. La distancia al centro de una celda incluye cuantización del mapa:
no equivale al error físico del sensor. Los cambios de posición/giro del visor
son artificiales, no una prueba de movimiento del carrito.

La vista L1 es suficiente para este ensayo, pero su reducción angular no es la
fuente definitiva para un mapa fino: a 4 m, ubicar un retorno en el centro de un
sector de 2° introduce hasta unos 7 cm de incertidumbre lateral angular. Para el
mapa real se priorizarán los puntos originales y sus tiempos, sin esta reducción.

## Resultado del ensayo y pendientes concretos

La comparación reservada contiene 10,335 puntos: 99.66% cae en celdas conocidas y
99.39% del total está dentro de la tolerancia provisional. Un desplazamiento
artificial de 0.5 m reduce la cobertura a 8.21%; por eso una coincidencia alta
entre unos pocos puntos conocidos nunca se presenta sola como un resultado bueno.
Los resultados completos y el hash de la captura quedan en `metrics.json`.

Antes del mapa móvil: fijar y medir el montaje; resolver la falla de lectura de
la IMU observada en el último ensayo LiDAR; validar distancia y giro de la
odometría sobre el suelo; registrar y transportar los puntos originales; integrar
alineación/localización con el mapa. El flujo actual de nubes LiDAR es por USB;
todavía no está transportado por ESP-NOW. El firmware diagnóstico conserva los
motores bloqueados. Este prototipo no cambia esos firmwares ni la GUI funcional.

Referencias de formato: la cuadrícula conserva resolución y origen, y distingue
lo desconocido, como el esquema
[OccupancyGrid de ROS](https://github.com/ros2/common_interfaces/blob/rolling/nav_msgs/msg/OccupancyGrid.msg).
El guardado/cargado de mapas como referencia separada sigue el enfoque de
[Map Server de Nav2](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/map_server/configuring_map_server/).
No se requiere instalar ROS para ejecutar este ensayo.

## Flujo integrado en la GUI — 26 de noviembre de 2026

La GUI local ya incorpora **Navegación → Mapa LiDAR**: Crear, Finalizar,
Guardar/Cargar JSON y Comparar con nubes nuevas por USB directo. El editor de
Waypoints permanece en una pestaña contigua. X/Y muestra la odometría relativa
a la primera pose válida de la conexión o a Reset X/Y; crear un mapa no altera
ese cero de vista. Reiniciar una tarjeta o cambiar de marco requiere volver a
confirmar físicamente el inicio antes de comparar.

La guía operativa está en `telemetry_hub/docs/MAPAS_LIDAR.md`. Este flujo usa el
formato de vehículo `acar.lidar-map/v1`; el ejemplo grabado anterior conserva su
formato y marco del sensor. Las pruebas de la integración usan escenas simuladas
y un puerto Web Serial simulado: no sustituyen la validación física en la zona
de pruebas. La evidencia está en `Tests/evidence/lidar_mapping_gui_20261126/`.

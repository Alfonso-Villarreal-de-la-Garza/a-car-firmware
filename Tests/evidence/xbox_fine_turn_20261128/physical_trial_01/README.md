# Circuito Xbox después de corregir el giro fino

**CIRCUIT_COMPLETED_USER_CONFIRMED — 28 de noviembre de 2026.** La NUCLEO ejecutó el traslado desde el último punto al primero, recorrió la figura completa en orden **1 → 2 → 3 → 4 → 5 → 1** y recuperó la orientación inicial. Al terminar, las cuatro velocidades y salidas quedaron en cero, sin fallos reportados de motores o drivers.

El equipo confirmó visualmente el recorrido y la orientación: «Aproximadamente una pulgada desplazado, todo lo demás perfecto». Se registra como desplazamiento aproximado de 2.5 cm, no como medición de precisión. La pose interna estimó un cierre de 17.0 mm y una diferencia angular de −0.389° respecto al inicio.

![Recorrido, orientación final y velocidades](trial.png)

## Condiciones y resultado

| Elemento | Evidencia |
| --- | --- |
| Programa | STM32 `autonomous-imu`, código `9f6b0c8`; identidad de fuentes `8e1916bd…` verificada tras la carga. |
| Comunicación | Xbox por Bluetooth al ESP32 33; ESP-NOW al receptor USB 4 en COM10. Captura pasiva, sin órdenes de movimiento desde la computadora. |
| Sensores | Encoders e IMU; IMU calibrada con Menu, sin fallo. LiDAR no intervino en la navegación. |
| Ruta | Cinco puntos nuevos guardados con X; revisión 8. Las coordenadas se muestran abajo. |
| Ejecución | 68.66 s entre el primer estado activo observado y el primer COMPLETE recibido. No equivale a una medición exacta del tiempo energizado. |
| Cierre estimado | N1: X = 0.001 m, Y = 0.017 m. Orientación −0.339° frente a un inicio de +0.050°. |
| Protecciones | Sin disparos observados; los cuatro encoders conservaron máscara válida 15. Mayor duty publicado: 30.2 %, dentro del límite del 45 %. La radio no observa cada ciclo de control. |
| Final | COMPLETE; después se observaron estado desarmado, cuatro velocidades cero y cuatro salidas cero. |

La prueba mantuvo las ganancias y las tolerancias: adquisición angular de ±0.5°, reactivación al superar ±1° y las guardas existentes de tiempo, avance, sensores, permiso y drivers. La recuperación de integral negativa se habilitó únicamente en la misión autónoma Xbox.

## Puntos y evidencia de llegada

Cada llegada combina una transición permitida de la misión con la posición N1 del mismo instante y una ruta completa validada. El número de segmento por sí solo no acredita una visita.

| Llegada | Punto guardado X/Y (mm) | Pose N1 al cambiar de fase (mm) | Distancia estimada al punto |
| --- | --- | --- | --- |
| P1, traslado inicial | 0 / 0 | 1 / 15 | 15.0 mm |
| P2 | 351 / −161 | 338 / −155 | 14.3 mm |
| P3 | 836 / −184 | 822 / −185 | 14.0 mm |
| P4 | 705 / 447 | 708 / 433 | 14.3 mm |
| P5 | 72 / 436 | 87 / 433 | 15.3 mm |
| P1, cierre | 0 / 0 | 2 / 15 | 15.1 mm |

La condición interna de reposo durante 500 ms se acredita por el contrato del firmware que permite esas transiciones; no se midió de forma independiente por radio. El [testigo N1/Q1](checkpoint-witness.json) valida los seis arribos sin depender de publicaciones P1 asíncronas. Por eso el analizador base, más conservador y dependiente de P1, enumera menos llegadas; no significa que faltaran puntos en este ensayo.

## Archivos y reproducibilidad

- [Resumen del ensayo y hashes de captura](trial.json).
- [Datos CSV](analysis.csv), [análisis por época](analysis.json) y [gráfica](trial.png).
- [Testigo de seis llegadas y parada](checkpoint-witness.json), [analizador reutilizable](checkpoint_witness.mjs) y [sus tres pruebas](checkpoint_witness.test.mjs).
- La captura local completa conserva 4,381,690 bytes durante 423.34 s, incluida calibración, enseñanza y ejecución. Se validaron 1,990 envolturas JSON, 8,716 tramas internas con CRC y 1,989 snapshots de ruta con FNV, sin rechazos de integridad. Las distintas sesiones y orígenes se analizaron por separado.

Para repetir el testigo con el log local:

```powershell
node Tests/evidence/xbox_fine_turn_20261128/physical_trial_01/checkpoint_witness.mjs INPUT.log OUTPUT.json
node --test Tests/evidence/xbox_fine_turn_20261128/physical_trial_01/checkpoint_witness.test.mjs
```

Este ensayo acredita funcionamiento de la figura completa y el resultado observado por el equipo. No caracteriza repetibilidad ni precisión absoluta. El [ensayo anterior](../../xbox_closed_circuit_20261128/physical_trial_01/README.md) usó otra figura de cuatro puntos y se detuvo en el giro inicial; no es una comparación numérica bajo la misma trayectoria.

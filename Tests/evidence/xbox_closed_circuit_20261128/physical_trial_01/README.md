# Prueba física 01 — parada durante el giro inicial

**28 de noviembre de 2026. Resultado: `INITIAL_ALIGNMENT_STALLED_CIRCUIT_NOT_EXECUTED`.** Se registró el intento con LB de forma pasiva, sin enviar comandos, reiniciar ni cargar firmware. El usuario confirmó: «Sí, giró y se detuvo antes de avanzar». Después pulsó B y conservó el carrito quieto.

## Resultado observado

El STM32 aceptó el inicio y comenzó a orientarse hacia el primer checkpoint. La corrección quedó alrededor de **1.15° del objetivo**, fuera de la adquisición de ±0.5°. La misión terminó con **motivo 10, Sin avance**, durante la alineación inicial. No comenzó el traslado al punto 1 ni el recorrido ordenado de la figura; no se observó ninguna llegada a checkpoints ni `COMPLETE`.

Las cuatro mediciones de encoder permanecieron válidas y no hubo fallos publicados de motor o driver. Tras detenerse, las cuatro salidas y velocidades quedaron en cero. Los cuatro puntos y la calibración se conservaron.

| Dato | Observación |
| --- | --- |
| Firmware | STM32 fuente `753f7d36…`, ESP32 33, receptor USB 4. Sin cambios durante la prueba. |
| Marco | Boot 1470385484, frame 2, revisión de ruta 7, sesión ESP32 1849047502. |
| IMU | Calibración 2, fallo 0; origen 3. |
| Primer estado activo observado | 1 289 695 ms del STM32, fase 2, segmento 3. |
| Primer fallo observado | 1 299 185 ms, fase 6, estado de navegación 4, motivo 10. |
| Intervalo entre esas publicaciones | 9.49 s; no equivale a medir con exactitud todo el tiempo de energización. |
| Error angular mínimo publicado durante el estado activo | 1.142°. |
| Error angular al aparecer el fallo | +1.156°; orientación estimada −124.114°. |
| Progreso / distancia restante | 0 / 3033 mm nominales. |
| Estado final del supervisor | Desarmado, fallos 0, drivers 0, validez 15 y duty cero. |

## Figura guardada

Coordenadas estimadas en el marco local: X al frente inicial, Y a su izquierda. No son medidas externas del piso.

| Punto | X (m) | Y (m) |
| --- | ---: | ---: |
| 1 | 0.000 | 0.000 |
| 2 | 0.720 | −0.112 |
| 3 | 0.804 | 0.432 |
| 4 | 0.350 | 0.540 |

Orientación de casa: +0.006°. La distancia nominal total es 3.032787 m: traslado 4→1, recorrido 1→2→3→4 y cierre 4→1. El objetivo del primer giro, calculado con coordenadas redondeadas, es −122.949°; el objetivo inferido de las publicaciones N1 es aproximadamente −122.958°, consistente con la pose interna de mayor resolución.

![Figura y respuesta angular](trial.png)

## Qué provocó la parada

En las muestras de los últimos cuatro segundos, el error solo mejoró de 1.279° a 1.148°: **0.131° de mejora observada**. El controlador conserva una guarda de mejora angular de 0.5° por cuatro segundos. Esta es la condición que produjo la parada; el intento todavía no estaba siguiendo una trayectoria lineal.

Entre 1 295 655 y 1 299 035 ms las cuatro velocidades publicadas fueron cero. Las referencias y rampas seguían alrededor de ±0.83–0.89 revoluciones por minuto. Los duties evolucionaron aproximadamente así:

| Rueda | Duty inicial → final de esa ventana |
| --- | --- |
| LF | 9.9 → 10.8 % |
| RF | 8.3 → 9.2 % |
| LB | 10.8 → 11.7 % |
| RB | 12.6 → 13.5 % |

Se publicó Kp = 0.002, Ki = 0.003 y Kd = 0 en las cuatro ruedas. No se alcanzó el límite de salida del 45 %. El controlador seguía solicitando corrección; no había detenido voluntariamente la salida por haber alcanzado la tolerancia.

**Inferencia desde el código y la telemetría:** con una referencia de 0.849 y velocidad cero, P + alimentación anticipada + kS suman aproximadamente 14.42 % antes de la integral. Los duties inferiores son compatibles con una integral negativa acumulada durante la desaceleración que cancela parte de kS. Ese estado integral no se transmite directamente; no se presenta como una medición. La fricción estática y el umbral real de arranque no se midieron.

El siguiente trabajo debe revisar la corrección angular a muy baja velocidad y la interacción de la integral con la compensación de arranque, conservando tolerancias y supervisión. No se cambió ninguna ganancia ni protección durante esta captura.

## Datos e integridad

- [CSV de telemetría](telemetry.csv): pares N1/Q1 coherentes, pose y control con sus tiempos separados. `stm_ms` corresponde al N1/Q1; `pose_stm_ms` al P1 y `control_stm_ms` al muestreo de ruedas. `duty_milli` representa milésimas de duty: 100 equivale al 10 %.
- [Análisis completo](analysis.json): 625 envolturas JSON completas válidas, 3125 tramas internas verificadas por CRC16, 625 instantáneas de ruta con FNV correcto y 615 pares N1/Q1 coherentes.
- [Resumen y hashes](trial.json): captura de 135.16 s y 1 446 328 bytes. Los registros binarios originales permanecen localmente; SHA-256 `d1f886893c22ad3bbe3a6b4fae9d2a9cc47770737e7fb8a633cf2a7bab5d2495`.

Se excluyó un fragmento JSON final cortado al cerrar la captura. No se cuenta como fallo de radio. La telemetría contiene pausas de publicación: se informa lo observado y no se convierte la ausencia de una publicación en prueba de un movimiento omitido. La confirmación del usuario respalda que el carrito giró y se detuvo antes del avance.

El cierre y la precisión física del circuito siguen sin validar. La parada observada no modifica los resultados de compilación ni el arranque previamente verificados.

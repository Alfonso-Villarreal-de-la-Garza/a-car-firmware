# Xbox: traslado al inicio y seguimiento de una figura cerrada

**Estado: cargado y arranque detenido verificado; primer ensayo físico interrumpido en la alineación inicial.** El circuito completo todavía no está validado físicamente. STM32 y ESP32 33 sustituyen el comportamiento de LB que solo regresaba directamente a casa. La ruta puede tener cualquier forma definida por los checkpoints; no se genera un cuadrado ni se inventan esquinas.

## Secuencia solicitada

Con los puntos `P1, P2, ..., Pn` guardados mediante X:

1. El usuario termina de enseñar en `Pn`.
2. Una pulsación de LB solicita el **traslado directo `Pn → P1`**.
3. Al llegar a P1, comienza una vuelta: **`P1 → P2 → ... → Pn → P1`**.
4. En P1 recupera la orientación guardada con el primer X y termina con referencias y salidas cero.

El tramo `Pn → P1` se recorre dos veces: primero para posicionarse y después para cerrar la vuelta. Debe estar libre, al igual que los demás lados. El LiDAR todavía no evita obstáculos.

```mermaid
flowchart TD
    TEACH["Guardar P1 y demás checkpoints con X"] --> LAST["Detenerse en Pn"]
    LAST --> LB["Pulsar LB una vez"]
    LB --> GUARDS{"¿Ruta, pose, IMU, mando y reposo válidos?"}
    GUARDS -->|"No"| REJECT["Rechazar inicio autónomo y reportar motivo"]
    GUARDS -->|"Sí"| ENTRY["Traslado directo Pn a P1"]
    ENTRY --> FIRST["Confirmar llegada a P1"]
    FIRST --> LOOP["Seguir P1, P2 y demás puntos en orden"]
    LOOP --> CLOSE["Cerrar desde Pn hasta P1"]
    CLOSE --> ANGLE["Recuperar orientación del primer X"]
    ANGLE --> DONE["Terminar y mantener salidas cero"]
    ENTRY -.-> STOP["B, otra LB, palanca, pérdida de permiso o fallo: detener"]
    LOOP -.-> STOP
    CLOSE -.-> STOP
    ANGLE -.-> STOP
```

Si Pn ya coincide con P1, se omite únicamente el traslado inicial nulo: **se ejecuta la vuelta completa**. Estar en casa al empezar no significa que la misión ya esté completada.

## Cómo se conserva la figura

Cada pareja consecutiva se ejecuta con un seguidor Pure Pursuit de dos puntos. De ese modo, la anticipación no salta a otra rama de un cruce ni toma un atajo por un checkpoint todavía no alcanzado. El programa desacelera al llegar, comprueba reposo y alinea hacia el tramo siguiente. Los puntos densos pueden producir más paradas; para una curva se requieren suficientes puntos que representen su forma.

La aproximación usa 1.5 cm estimados; después de 500 ms quieto se comprueba una distancia de hasta 3 cm antes de avanzar a la siguiente etapa. La tolerancia angular adquiere espera dentro de ±0.5° y vuelve a corregir si supera ±1°. Estos límites pertenecen a la estimación interna: **no certifican precisión física**. Siguen pendientes la calibración geométrica y la cuantificación del error de posición observado en pruebas anteriores.

Un punto que ya está dentro de 3 cm se confirma con reposo, sin forzar otro movimiento. Por eso no conviene enseñar una figura cuyos lados sean menores que las propias tolerancias.

Con dos puntos se puede ensayar ida y vuelta, pero no definir una figura con área. Para un circuito reconocible, guardar al menos tres puntos no alineados y un punto en cada cambio de dirección importante. El último cierre se añade lógicamente, sin ocupar un punto número 33.

## Límites y supervisión

| Elemento | Candidato |
| --- | --- |
| Checkpoints | Hasta 32, almacenados en RAM del STM32. |
| Coordenadas | ±100 m por eje. |
| Polilínea enseñada | Hasta 200 m. |
| Traslado y cierre directo | Cada uno hasta 100 m, sobre el mismo segmento Pn–P1. |
| Distancia total ejecutada | `longitud_enseñada + 2 * distancia(Pn, P1)`; hasta 400 m geométricos, sujeto al tiempo admisible. |
| Velocidad solicitada | 0.25 m/s; puede reducirse por aproximación y límites. |
| Actuación Xbox | Máximo de 90 revoluciones por minuto y duty del 45 %. Ganancias y kS provisional conservados. |
| Giro | 0.6 rad/s y 1.2 rad/s²; plazo de 20 s por fase. |
| Presupuesto total | `max(180 s, ceil_ms(1.25 * distancia_total / crucero + 40 s + 8 s * numero_de_puntos))`; rechazar si supera 1800 s. |

El margen por punto contempla las nuevas alineaciones sin ampliar el plazo de cada giro ni retirar la supervisión de avance. Los 400 m son un techo observacional/geométrico, no una promesa de poder ejecutar cualquier combinación: el presupuesto puede rechazarla antes de iniciar.

Se mantienen los permisos del Xbox, el reposo inicial, los cuatro encoders válidos, IMU reciente, nFAULT, respuesta de motor y paradas por falta de avance. No hay rearranque por reconectar el mando o por recibir un paquete tardío. B sigue deteniendo sin borrar los puntos; View + X los borra; Menu calibra y crea otro origen únicamente con la ruta vacía y tras calibración válida.

## Telemetría y GUI

El conjunto cargado usa el STM32 de circuito completo y el ESP32 del carrito **v33**. El receptor USB **v4 se conserva**: reenvía las instantáneas sin interpretar N1/Q1 y sus comandos C1 no cambian. La GUI debe usar la revisión de circuito cerrado.

Se conservan las familias N1/Q1 y R1/V1, el formato y los checksums de ruta. El índice de segmento corresponde al tramo de la lista enseñada; el cierre usa el último índice. La fase distingue el traslado inicial del circuito ordenado. Durante una alineación se muestra el siguiente tramo de forma genérica.

El techo de observación de progreso y distancia restante pasa a 400 000 mm; eso no cambia los límites de los comandos C1 de banco ni los del modo manual. La GUI permanece como visor de los puntos guardados con X, con panel blanco y sin edición de ruta.

Las fases publicadas son: `TURNAROUND=2` para alinear un tramo, `RETURN=3` para el traslado inicial, `OUTBOUND=1` para la vuelta ordenada y su cierre, `FINAL_ALIGN=4` para el ángulo de casa y `COMPLETE=5` para la finalización. Se conservan `FAULT=6` y `STOPPED=7`.

## Prueba física propuesta después de cargar

1. Preparar una figura pequeña, con lados y zona de giro libres; marcar externamente el inicio y varios checkpoints.
2. Con IMU fija y vehículo quieto, vaciar la ruta si corresponde y ejecutar Menu. Confirmar calibración y origen antes de conducir.
3. Guardar P1 con X, conducir en manual con RB + A y guardar cada vértice detenido.
4. En Pn, soltar RB y centrar la palanca; pulsar LB una sola vez.
5. Observar por separado el traslado Pn→P1, la visita de todos los checkpoints en orden, el cierre y el ángulo final. B permite cancelar.
6. Medir error físico en cada checkpoint y en casa antes de mover el carrito a mano. Compararlo con la pose estimada; no sustituir una medida con la otra.

## Validación del candidato

Compilaron cuatro perfiles ARM sin advertencias y el ESP32 33. Pasaron 59 suites nativas, 313 pruebas Node de GUI y 14 comprobaciones visuales, con fuentes estables. Hay casos de triángulo, polígono irregular, cruces, ruta ya cerrada, 32 puntos, llegada, reposo y paradas por fallos. Son verificaciones de software, no precisión medida sobre el piso.

La [evidencia e identidad de los binarios](../Tests/evidence/xbox_closed_circuit_20261128/README.md) conserva la validación previa y el [recibo de carga](../Tests/evidence/xbox_closed_circuit_20261128/deployment.json). La recarga borró los checkpoints de RAM. En ese arranque se verificaron 28 instantáneas inalámbricas, cuatro salidas en cero, encoders válidos e IMU sin fallo, todavía sin calibrar.

Después se confirmó calibración y una figura de cuatro puntos. El [primer intento real con LB](../Tests/evidence/xbox_closed_circuit_20261128/physical_trial_01/README.md) solo ejecutó el giro inicial: quedó alrededor de 1.15° del objetivo y detuvo por falta de mejora angular. No comenzó el traslado ni recorrió los checkpoints. La captura terminó con motores desarmados y salidas cero; no se modificó firmware durante ese ensayo.

La [corrección del giro fino](LOW_RPM_TURN_RECOVERY.md), cargada después, permite recuperar una integral de rueda negativa tras reposo continuo a baja referencia. Conserva las tolerancias, ganancias, límites y guardas. Su validación pasó 60 suites nativas, cuatro perfiles ARM sin advertencias y las 313 pruebas GUI existentes.

El [ensayo posterior con cinco puntos](../Tests/evidence/xbox_fine_turn_20261128/physical_trial_01/README.md) sí completó traslado, todos los tramos, cierre y ángulo. El orden 1→2→3→4→5→1 se acreditó con transiciones y pose N1 coherente con Q1. Las salidas y velocidades finales fueron cero y no se reportaron fallos. El equipo observó un desplazamiento aproximado de una pulgada y confirmó la orientación; internamente se estimaron 17.0 mm y −0.389°. Son dos evidencias distintas, no una medición externa de precisión ni una prueba de repetibilidad.

# Cierre de unos 9.71 m estimados — resultado físico reportado

**Estado: misión completada en la GUI y detenida; el usuario confirmó la orientación original y reportó unos 50 cm de desplazamiento longitudinal |X|, con Y aproximadamente cero. La precisión de posición no queda aprobada.** El signo de X no está confirmado. La carpeta conserva el nombre del objetivo original de 10 m; no representa una distancia medida.

Las observaciones siguientes provienen de la GUI en COM10 y de los mensajes del usuario, transmitidos por el agente coordinador. No se obtuvo captura serie por COM8: el intento pasivo falló porque el puerto no estaba disponible. No se atribuye a este ensayo una captura de tramas ni una comprobación independiente de CRC.

| Preparación observada | Resultado disponible |
| --- | --- |
| Enlace | ESP32 31 conectado mediante receptor COM10; Xbox conectado |
| Ganancias por rueda | Kp = 0.002, Ki = 0.006, Kd = 0; ACK aceptado y lectura posterior confirmados en las cuatro ruedas |
| Antes de enseñar | Referencia, velocidad y duty en cero en las cuatro ruedas |
| Menu, con el carrito quieto | El usuario completó dos intervalos de unos 3 s; después la GUI mostró IMU válida cerca de −0.1° y X/Y en cero |
| Primer X | La GUI confirmó 1/32 puntos, punto `(0,0)` m y orientación de casa aproximada de +0.3° |
| Ángulo mostrado tras el primer X | Aproximadamente +0.4° |
| Segundo X | La GUI confirmó 2/32 puntos; segundo punto `(9.712,−0.118)` m estimados y polilínea de unos 9.71 m |
| Pose al guardar el segundo punto | `(9.712,−0.118)` m estimados, giro aproximado de +1°; orientación de casa continúa en +0.3° |
| Consejo de LB en la GUI | «Sin bloqueos visibles»; es observacional, no confirma un inicio aceptado |

Las ganancias son temporales en RAM. El boot y el marco exactos después de Menu todavía no se observaron en esta evidencia. La validez mostrada por la GUI no constituye una comprobación externa de calidad de calibración.

El objetivo original era de **10 m**, pero el usuario aclaró: **«Utilice una referencia random y ya pulse x»**. Por tanto, este caso se identifica como un **cierre de unos 9.71 m estimados**, sin una medida externa documentada del desplazamiento. No se presenta como recorrido de 10 m medidos.

## Retorno y parada observados en la GUI

Después de LB, la GUI confirmó el inicio desde el carrito. El coordinador observó estas fases y lecturas; son estimaciones de la GUI, no tramas serie capturadas:

| Hora UTC, 2026-11-28 | Fase | Progreso | Posición estimada (m) | Giro |
| --- | --- | --- | --- | --- |
| No registrada | Alineando hacia el inicio | — | `(9.712,−0.118)` | +10.7° |
| No registrada | Comienza Cerrando al inicio | — | `(9.711,−0.119)` | +178.8° |
| 10:55:06.719 | Cerrando al inicio | 5.45 m | `(4.258,−0.055)` | +176.0° |
| 10:55:32.144 | Cerrando al inicio | 7.51 m | `(2.212,−0.014)` | −178.3° |
| 10:55:55.209 | Cerrando al inicio | 9.35 m | `(0.371,−0.016)` | −177.5° |
| 10:56:03.255 | Recuperando ángulo inicial | 9.71 m | `(0.014,−0.005)` | +165.1° |
| 10:56:17.801 | Circuito completado / Desarmado | — | `(0.016,−0.007)` | +0.9° |

La pose en la primera lectura de finalización corresponde a **unos 1.75 cm de error estimado de posición**. La diferencia entre +0.9° y la orientación guardada de +0.3° es **aproximadamente 0.6°**, usando valores redondeados de la GUI. **No son errores medidos externamente y los 1.75 cm no describen el resultado físico reportado de unos 50 cm.** Una lectura posterior mostró +1.0° en la misma posición; se conserva como lectura posterior y no sustituye el valor terminal de la tabla.

A **10:56:28.215 UTC**, el panel PID mostró las cuatro ruedas válidas, Kp/Ki/Kd = 0.002/0.006/0, y referencia, rampa, velocidad, error y duty en cero en las cuatro ruedas. El encabezado mostraba Desarmado. Esto acredita una finalización funcional y una parada **observadas en la GUI**.

Durante el movimiento, el encabezado mostró ocasionalmente «sin estado autónomo reciente». Por ello no se presenta la telemetría como continua o libre de fallos de actualización. Sin COM8 ni traza cruda no se afirma una comprobación de CRC, ausencia de fallos durante toda la ejecución o duración exacta del recorrido.

## Comparación física del usuario

El usuario respondió primero: **«El angulo quedo perfecto, el unico detalle es que quedo a 50 cm del origen»**, y después aclaró: **«Quedo digamos desplzado en x 50 cm pero en Y 0 y el angulo quedo igual que originalmente»**. Se registra **|X| longitudinal ≈0.50 m, Y ≈0 y orientación original coincidente según el usuario**. El signo de X y el método de medición todavía no se conocen: no se concluye si el carrito quedó corto o se pasó, ni se asigna un error angular instrumental de cero.

La misión terminó funcionalmente y las salidas se detuvieron, pero **la llegada física al origen no fue precisa según este reporte**. La estimación pequeña de la GUI no sustituye esa comparación física. No hay una medida externa de la distancia de ida, una prueba de 10 m medidos, un ensayo de más de 50 m ni evidencia de repetibilidad.

El usuario también pidió aumentar la velocidad autónoma. La configuración cargada de este ensayo continúa en **0.08 m/s**; no se registra aquí un cambio de velocidad aplicado ni validado.

[trial.json](trial.json) conserva las observaciones y los campos abiertos. El respaldo `build/backups/xbox-long-routes-candidate-20261128_104415_315206Z` se mantiene intacto. Esta preparación no modifica firmware, GUI ni respaldos anteriores.

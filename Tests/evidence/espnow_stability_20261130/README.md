# Evidencia ESP-NOW — 30 de noviembre de 2026

CAR ESP32 35 y receptor USB 5 se cargaron y verificaron. La NUCLEO conserva su firmware autónomo r3. Se midieron dos ventanas de un minuto con el carrito inmóvil y salidas en cero.

| Condición | Publicaciones válidas | Core: p95 / máximo | Core vigente desde primera lectura | Resultado |
| --- | ---: | ---: | ---: | --- |
| Base anterior CAR34 / RX4 | 196 | 649.8 / 1464.3 ms | 82.705 % | No aprobada |
| CAR35 / RX5, Xbox apagado | 544 | 247.9 / 925.0 ms | 98.558 % | Dos pausas del host; conserva fallo por expiración |
| CAR35 / RX5, Xbox conectado e inmóvil | 544 | 246.2 / 252.5 ms | 100 % | Aprobada para esta condición |
| CAR35 / RX5, entradas Xbox durante 30 s | 271 | 247.6 / 251.0 ms | 100 % | Comprobación de entradas; mínimo genérico de 45 s no cumplido |

La base histórica cubre 58.835 s entre primera y última publicación. Los ensayos actuales incluyen la cola de captura medida: 59.773 s y 59.935 s desde el primer core. Todas las ventanas mostraron cuatro encoders válidos, control desarmado, cero fallos observados y salidas en cero.

![Comparación de entrega y vigencia](plots/core-comparison.png)

## Qué demuestra y qué falta

- Xbox apagado presentó dos pausas de entrega al host de 833.9 y 818.6 ms. Al reanudarse llegaron publicaciones consecutivas juntas, sin nuevos descartes o fallos en los contadores de radio/receptor. Esto respalda buffering en la ruta serial/USB/host; no permite atribuirlo a un componente exacto ni declarar la ventana aprobada.
- Xbox conectado pasó todos los criterios medidos durante ese minuto. Después se observaron entradas durante 30.008 s: 271 sobres válidos consecutivos, máximo de 169.8 ms entre publicaciones y ningún vencimiento desde el primer core. La actividad HID y el estado centrado/no centrado cambiaron; no hay datos de ejes analógicos individuales. El contador de rechazo del receptor subió en uno, sin sobres entregados inválidos ni descartes. El resultado genérico sigue falso por el mínimo de 45 s; no se modificó ese umbral.
- Los tiempos son finalizaciones de línea leídas por el host, no tiempos de llegada RF. La cobertura considera edad de la fuente; un máximo de separación menor de 1000 ms no garantiza vigencia.
- La disponibilidad del predicado de configuración de 600 ms fue 33.544 % y 40.028 % desde la primera publicación. Es distinta del plazo core de 1000 ms y de la retención visual PID de cinco segundos; no acredita permiso ni ejecución de comandos.
- Pose e IMU tuvieron CRC válido, pero no estaban calificadas/calibradas para navegar. Falta calibración con montaje fijo. Estas pruebas no evalúan LiDAR ni precisión de movimiento.
- NVS del carrito quedó idéntica en lecturas inmediatas antes/después de cargar. El receptor solo tenía una base del día anterior: su diferencia posterior no se atribuye a la escritura. No se incluyen contenidos de NVS ni credenciales.

La GUI por COM10 mostró las cuatro ruedas/PID y una orden de los mismos valores LF (Kp 0.002, Ki 0.003, Kd 0) obtuvo A1 de éxito y eco exacto float32. Se comprobaron 426 sobres válidos en la exportación. Esto prueba configuración en RAM; no demuestra ganancias nuevas o persistencia. La exportación no tiene tiempos de llegada por línea. El [recibo GUI/entradas](receipts/GUI-smoke-input-20261130.json) conserva el alcance y el rechazo puntual. Calibración IMU y recta larga siguen pendientes.

## Archivos

[Resumen verificable](summary.json), [métricas CSV](metrics.csv), [recibo de aceptación y recomputación independiente](receipts/off-on-acceptance-20261130.json) y recibos de carga/preflight/auditoría en `receipts/`. `manifest.json` registra SHA-256 de los archivos de esta carpeta. Los registros crudos y sus tiempos permanecen locales; sus hashes constan en los recibos. No es todavía el respaldo final ni una aceptación de recta larga al 80 %.

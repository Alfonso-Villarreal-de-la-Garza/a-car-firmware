# Recuperación de checkpoints de Xbox — 28 de noviembre de 2026

La GUI mostraba cero puntos después de que el equipo condujera y pulsara X.
El historial ESP32 conservaba ocho eventos W1: siete aceptados y uno
rechazado. Se leyeron por el receptor COM10, sin reiniciar las placas.

La primera pulsación fue rechazada por antigüedad de pose: 154 ms frente al
límite de 150 ms. Sus coordenadas son inválidas y no se reconstruyeron. Las
siete capturas aceptadas conservaron CRC, sesión, arranque, referencia y
orden válidos. La última repetía exactamente la posición anterior.

[recovered_route_partial.json](recovered_route_partial.json) contiene seis
posiciones distintas en las coordenadas originales, sin traslación ni
rotación. Solo se omitió el duplicado consecutivo exacto. Los puntos 3 y 4
están separados por 1 mm y se conservaron para revisión. El archivo mantiene
la identidad de origen, pero omite `home_heading_deg`: el inicio que se
intentó capturar primero no quedó registrado. No es una ruta completa ni
una prueba de regreso autónomo.

El editor quedó abierto con una copia de las seis coordenadas, guardada como
«PARCIAL X recuperada - inicio y angulo pendientes». Se restauró mediante
los controles de edición porque la carga de archivos de la extensión estaba
bloqueada. Esa copia visual queda sin origen vinculado ni HOME; el JSON
adjunto conserva la identidad original. No se inició movimiento.

## Corrección del panel

La captura se desarmaba cuando P1 cruzaba 500 ms entre publicaciones de
ESP-NOW. Ahora el conmutador observacional conserva su estado hasta 5 s de
antigüedad de entrega. P1 vivo sigue limitado a 500 ms y la configuración e
inicio desde GUI siguen exigiendo telemetría de menos de 600 ms. Cada W1
mantiene CRC, aceptación explícita, pose original de hasta 150 ms, identidad,
orden y barrera posterior al armado. Una desconexión, referencia inválida,
cambio de sesión, pérdida de eventos o ausencia prolongada pausa la captura
sin reanudarla automáticamente.

Los rechazos X y el último número de punto guardado permanecen visibles.
Pasaron 285 pruebas Node y la comprobación de sintaxis. Falta validar una
nueva pulsación física con la corrección; el recorrido autónomo sigue sin
aceptación física. [validation.json](validation.json) separa esos alcances.
La evidencia original está en [recovery_evidence.json](recovery_evidence.json).

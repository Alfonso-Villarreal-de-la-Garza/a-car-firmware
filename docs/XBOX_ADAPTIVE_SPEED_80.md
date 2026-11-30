# Perfil autónomo Xbox al 80 %

Estado al 29 de noviembre: el equipo confirmó que r3 completó una figura corta nueva de cuatro puntos, con desplazamiento físico final aproximado de 1–2 pulgadas (2.54–5.08 cm). La telemetría disponible es parcial; no acredita cada checkpoint, el ángulo físico final ni operación a 264 revoluciones por minuto. La prueba larga al 80 % y la captura continua fiable en la GUI siguen pendientes. El porcentaje significa referencia de velocidad: 264 revoluciones por minuto, el 80 % de 330; no es una orden fija de PWM ni una velocidad física garantizada. El respaldo aceptado de la figura anterior se conserva aparte.

## Seguimiento físico corto del 29 de noviembre

El primer intento del día fue cancelado con B antes de un obstáculo. No hubo captura GUI: el panel seguía desconectado desde la noche anterior. Ese intento no se mezcla con la figura nueva que el equipo enseñó después y confirmó terminada.

La figura nueva tiene cuatro puntos y lados cercanos a 0.6 m. Los registros pasivos del receptor contienen una ventana `RUNNING` de 10 cuadros y otra `COMPLETE` de 11, sin fallas observadas y con salidas finales cero. Hay intervalos sin publicaciones de hasta 8.937 segundos dentro de la primera ventana y 62.989 segundos entre el cierre de una grabación y el inicio de la siguiente; el salto entre muestras del STM32 alcanza 63.77 segundos. Solo un checkpoint tiene testigo telemétrico suficiente: no se reconstruye un recorrido continuo ni se demuestra el paso por los cuatro a partir del registro. La confirmación de finalización y el desfase de 1–2 pulgadas proceden del equipo; no se proporcionó una medición física del ángulo final.

El primer cuadro `COMPLETE` recibido sitúa la estimación fusionada a 16.03 mm del origen guardado y −0.212° del ángulo inicial. Son errores internos de encoder/IMU, distintos del desfase físico reportado por el equipo; no equivalen a una medición externa de precisión. Las muestras capturadas de giro alcanzaron 15.903 revoluciones por minuto y duty del 13.8 %, sin cubrir el posible crucero del resto de la misión.

La [evidencia y sus límites](../Tests/evidence/xbox_speed80_20261128/physical_short_20261129/README.md) separan el testimonio del equipo, los cuadros observados y los intervalos sin captura. Este resultado demuestra una finalización funcional corta del candidato r3, pero no valida la referencia máxima de 264 revoluciones por minuto, 0.94 m/s físicos, precisión de rutas largas ni continuidad de la GUI. No se modificaron los recibos históricos de compilación o carga para convertirlos en validación física.

## Hallazgo de la primera prueba física

Dos órdenes LB llegaron a alineación inicial y se detuvieron aproximadamente 0.82 y 0.60 segundos después. El incidente decisivo fue origen 5, `DIAGNOSTIC_LIMIT`: el despacho SysTick aplicó al propietario autónomo Xbox la política USB de diagnóstico, que rechaza esa configuración PID de cuatro ruedas con límite 0.85. Las muestras disponibles mostraron cuatro encoders válidos, velocidades y salidas cero, sin falla de motor o driver. No demuestra sobrecorriente ni una segunda pulsación LB.

La corrección reconoce al propietario autónomo autorizado y conserva las restricciones del diagnóstico USB, permisos recientes, STOP y supervisión de encoders, IMU y drivers. También aplica el límite real de 0.30 rad/s en la salida de giro; el primer candidato no lo acotaba en todo el trayecto de ejecución. Ambas fronteras tienen regresión nueva. La [evidencia del bloqueo inicial](../Tests/evidence/xbox_speed80_20261128/diagnostic_stop_01/README.md) conserva los resultados de r2; el seguimiento corto de r3 se documenta por separado. Sigue sin acreditarse operación física al 80 % ni precisión de ruta larga.

## Corrección r3 cargada

El lote corregido pasó 62 suites portables, replay de respuesta y 325 pruebas GUI con fuentes estables; los cuatro perfiles ARM compilaron sin advertencias. Se cargó únicamente `arm-guard-fix-r3/autonomous-imu`, con verificación de escritura y fuente `c4d6fb3bbaf9a41d32d6b2a10c78e850aecf07b7d2acdbd5ebfb9f02bb19df37`. ESP34 y receptor 4 se conservan.

El arranque posterior registró 29 cuadros de control: desarmado, fallas cero, cuatro encoders válidos y salidas cero. El contador acumulado UART permaneció en 1 durante esa captura, sin fallos de rearmado; no se informa como cero ni se interpreta como un error creciente. El recibo de despliegue es `build/xbox-speed80-20261128/stm32-guard-r3-deployment.json`. La descarga reinició el STM32 y exigió recalibrar y volver a enseñar los puntos; el seguimiento físico posterior no altera el alcance de ese recibo de reposo.

## Política de movimiento

| Parámetro | Candidato |
| --- | --- |
| Referencia máxima por rueda | 264 revoluciones por minuto. |
| Crucero recto máximo | Aproximadamente 0.940 m/s con diámetro nominal de 68 mm. |
| Salida máxima del controlador autónomo Xbox | 0.85; los perfiles manuales y bancos conservan sus políticas. |
| Aceleración lineal solicitada | 0.25 m/s², conservada. |
| Anticipación | Entre 0.20 y 0.80 m, según velocidad, distancia al punto y rumbo. |
| Aproximación | Como máximo 0.25 m/s dentro de los últimos 0.40 m de cada tramo. |
| Giro sobre su sitio | Hasta 0.30 rad/s y 0.60 rad/s², antes 0.60 y 1.20 respectivamente. |
| Tolerancias conservadas | Ángulo: adquisición ±0.5°, liberación ±1°; llegada y reposo sin cambios. |

El techo alto solo se solicita cuando queda distancia suficiente en el tramo actual. El límite de frenado usa una envolvente cinemática con margen geométrico de 3 cm y reserva de respuesta de 200 ms más un paso de control. Se reduce la velocidad por curvatura y error de rumbo. La aproximación final mantiene el seguidor de cada pareja de puntos y el orden del circuito; no cambia el cierre al primer punto ni su orientación.

La envolvente limita órdenes; no mide adherencia ni acredita la distancia real de frenado. Las ganancias de rueda, la compensación estática y la recuperación de integral negativa se conservan. El supervisor sigue aplicando rampa, encoders válidos, nFAULT, permiso reciente, falta de respuesta, avance y temporización. Los plazos de cada giro y de avance no se ampliaron. El presupuesto global contempla las aceleraciones y paradas de cada tramo, manteniendo el máximo de 30 minutos.

## Cambios coordinados

- `xbox_motion_policy.h` reúne los límites Xbox del MCU; la extensión adaptativa del seguidor es opcional. La configuración legacy conserva su comportamiento.
- Se amplían coherentemente las admisiones del actuador y la observación N1 a ±264000 milirrevoluciones por minuto. Este techo de observación no concede permiso de movimiento ni amplía los comandos C1 de banco.
- ESP32 del carrito versión 34; receptor USB versión 4 conservado. La aplicación se escribió sin cambiar la memoria NVS de emparejamiento.
- La GUI admite las referencias nuevas y conserva su presentación blanca y retención visual de cinco segundos.

## Verificación antes de la prueba física

El lote inicial pasó 61 suites portables, el replay de respuesta grabada y 315 pruebas Node de GUI con fuentes estables. Cuatro perfiles ARM compilaron sin advertencias. ESP34 pasó su compilación y preflight con 43 fuentes estables. La imagen inicialmente cargada procedió de `arm-final-r2`; su arranque válido no detectó el conflicto de despacho observado al armar autonomía. Los intentos intermedios se conservan como historia y el candidato corregido requiere su propio recibo de compilación y carga.

El modelo integrado de un tramo de 12 m alcanzó referencia y rampa de 264, completó frenado y orientación, y terminó con salidas cero. Un tramo de 0.30 m no solicitó velocidad alta. Se probaron STOP, pérdida de IMU, permiso vencido, fallo de driver y realimentación de signo erróneo. Un motor hipotético con menor autoridad solo llegó a 213 revoluciones por minuto a pesar de la referencia de 264: esto demuestra la distinción entre referencia y capacidad física, no una medición del carrito.

Los parámetros del modelo de motor, fricción e inercia son supuestos. La precisión y velocidad sobre el piso se medirán por separado; el resultado anterior de una pulgada en una figura corta no caracteriza recorridos largos.

## Procedimiento de prueba larga

1. Marcar externamente el primer punto y su orientación. Calibrar con Menu, quieto y con la IMU sujeta. Guardar el inicio con X.
2. Enseñar manualmente la figura con X en cada punto, dejando despejados los tramos y la zona de giro. Incluir una recta de al menos 6 m para observar la aceleración y el crucero.
3. Identificar también el último punto: LB empieza allí y la misión termina en el primer X. No comparar el final con la ubicación de LB como si ambas debieran coincidir.
4. Confirmar la recepción en la GUI por el receptor USB. El carrito debe poder circular sin USB ST-LINK; la pila y JP2 en EXT lo mantienen alimentado.
5. Pulsar LB una vez, observar referencia, velocidad medida, rumbo, salidas y fases. B cancela. Conservar el mismo origen y la ruta durante la captura.
6. Al finalizar, medir el centro del chasis respecto a la marca del primer X antes de moverlo. Guardar la telemetría y comparar error físico con la estimación interna.

El error de posición acumulado por deslizamiento y bias no queda resuelto por aumentar velocidad o suavizar el giro. La localización LiDAR seguirá siendo una integración posterior.

## Registro y respaldo histórico del primer candidato cargado

Después de añadir el registrador USB, pasaron las 325 pruebas Node completas de la GUI y la comprobación de sintaxis. Esta verificación posterior complementa el lote inicial de 61 suites portables, replay y 315 pruebas GUI; no se recompiló el receptor ni cambió el código de MCU durante este añadido.

La captura comienza al conectar USB y conserva las líneas realmente recibidas del receptor, normalizadas a LF. Se descarga en «Más opciones → Guardar captura de prueba». El máximo es 32 MiB o 250 000 líneas; al alcanzarlo se detiene el registro y la telemetría continúa. Una conexión USB nueva reemplaza la captura anterior: guardar antes de recargar o reconectar. Descargar o desconectar conserva la captura de la sesión.

El recibo inicial `Tests/evidence/xbox_speed80_20261128/loaded_verification_r2.json` relaciona los binarios cargados, las verificaciones de escritura y el arranque desarmado con cuatro encoders válidos, salidas cero y sin fallas. Los recibos originales de compilación siguen indicando «not_loaded» porque son documentos históricos anteriores a la escritura. Ese registro acredita la carga y el reposo anteriores al bloqueo; no acredita funcionamiento autónomo ni precisión física. El archivo `loaded_verification.json` apunta ahora a la carga r3 y conserva su relación con r2.

Respaldo local inmutable histórico: `build/backups/xbox-speed80-loaded-20261129_053438_371258Z`. Conserva el candidato r2 que luego se detuvo por `DIAGNOSTIC_LIMIT`, junto con ESP34, receptor 4, fuentes exactas y comprobaciones de software y carga. Se conserva sin sobrescribir como evidencia del estado probado; no es un respaldo funcional aceptado. El encabezado privado y NVS se excluyen; solo se guardan hashes. El respaldo físico anterior permanece intacto.

## Respaldo corregido r3

Respaldo creado después de verificar carga y reposo, antes del seguimiento físico: `build/backups/xbox-speed80-guard-r3-loaded-20261129_054714_789573Z`. Conserva cuatro perfiles ARM r3, ESP34 y receptor 4 sin cambios, 173 entradas exactas ARM, GUI actual y resultados del lote de 62 suites y 325 pruebas GUI. Su estado «prueba física pendiente» es histórico y permanece intacto. La evidencia corta del 29 de noviembre se respalda aparte, enlazada a ese manifiesto. El paquete r2 anterior se conserva como historia de la parada diagnóstica; no se promueve a respaldo funcional.

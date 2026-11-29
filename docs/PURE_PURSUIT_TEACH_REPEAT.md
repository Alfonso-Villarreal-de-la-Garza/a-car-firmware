# Pure Pursuit: enseñar con Xbox y cerrar la ruta automáticamente

> **Actualización cargada después de esta versión:** [circuito cerrado completo desde el Xbox](XBOX_CLOSED_CIRCUIT.md). Primero se traslada del último punto al primero y después ejecuta todos los puntos en orden y el cierre. Su arranque detenido está verificado; falta validar la figura físicamente. La descripción y la evidencia de abajo corresponden al regreso directo anterior.

La operación actual se controla desde el **Xbox**. X guarda checkpoints en el STM32; LB inicia un regreso autónomo **directo desde el último punto hasta el primero** y recupera la orientación guardada en ese primer punto. El recorrido manual y ese segmento automático forman el circuito. No se vuelven a recorrer los checkpoints ni se invierte la trayectoria enseñada.

El conjunto cargado es **STM32 `autonomous-imu` + ESP32 del carrito v30 (`espnow`) + receptor USB v4 + GUI local como visor**. La GUI no prepara rutas, modifica puntos ni concede permiso de movimiento. Las sesiones anteriores confirmaron Menu y checkpoints, pero los intentos LB terminaron por supervisión de motores y después por Sin avance. **Con la última carga, incluido el aporte estático provisional del cierre Xbox, se completó un primer regreso físico al inicio y a su orientación**, confirmado por el usuario y observado en la GUI. Todavía no hay medición externa de precisión ni una serie de repeticiones.

En v28, Menu no inició la calibración, mientras que una solicitud C1 de diagnóstico sí produjo calibración válida sin fallos. V29 retiró los registros periódicos bloqueantes y añadió diagnóstico del gesto. La captura de Menu mantenido confirmó el botón detectado, ACK y Bluetooth válidos, pero una edad del último evento HID de 7–10 s: el requisito de un reporte nuevo cada 300 ms cancelaba el gesto. V30 utiliza la conexión Bluetooth supervisada y su tarea independiente para gestos y automático; no exige cambios continuos de botones. En la prueba física v30, Menu sí completó la calibración y el cambio de referencia.

La nueva corrección del **STM32 ya está cargada y verificada por ST-LINK**, con arranque confirmado. **La recuperación R ante un fallo real sigue sin prueba física; el retorno ya tiene un ensayo completado, pendiente de repeticiones y medición externa**. Permite que una recuperación R explícita espere el siguiente muestreo de sensores válido dentro de 100 ms para recuperar el fallo de navegación. No arma motores ni reinicia pose, marco o ruta. Conserva el límite autónomo de duty del 25 %, la supervisión de respuesta de un segundo y las ganancias iniciales de velocidad **Kp = 0.002, Ki = 0.003, Kd = 0**. Para el ensayo actual, Ki se cambió temporalmente a **0.006 en RAM** desde la GUI, con ACK aceptado y lectura posterior en las cuatro ruedas; Kp y Kd permanecen iguales. El cambio también afecta al control manual y no representa ganancias finales validadas. Compilaron sin advertencias los perfiles ARM `autonomous-imu`, `heading-bench`, `pure-pursuit-bench` y `manual-imu`; también pasaron las pruebas nativas de navegación, misión y manejo manual. Estos resultados de software no sustituyen la validación física.

El [recibo histórico de recuperación](../Tests/evidence/xbox_route_v30_20261128/deployed-recovery.json) conserva el boot `3997337201`: obtuvo calibración válida, pero el marco permaneció en 1 y no demostró aplicar el cero de Menu. No describe el último arranque. El respaldo de esa carga permanece en `build/backups/xbox-nav-recovery-candidate-20261128_092213Z`; el respaldo funcional del 25 de noviembre sigue intacto.

La [carga anterior con corrección del reloj de calibración](../Tests/evidence/xbox_route_v30_20261128/clock-deployed.json), boot **98361520**, sí confirmó el cambio de marco **1→2** y de origen IMU **1→3**, con calibración 2, flags 31 y fallo 0. El log COM8 contiene 46 tramas P1 y 23 I1 válidas; X/Y finales son cero y el ángulo final es **−0.560°**, sin afirmar ausencia de deriva. La GUI mostró una ruta autoritativa con primer punto `(0,0)` y orientación guardada aproximada de **−0.2°**; después mostró un segundo punto **`(−0.762,+0.033)` m estimados**. Los puntos se documentan como observaciones de la GUI: no hay W1/R1/V1 en esos logs COM8 ni validación independiente de checksum de ruta. El usuario aclaró que el avance **no fue de 30 cm**; dispone de una referencia física, pero no se documentó un valor externo de distancia.

El [nuevo intento LB](../Tests/evidence/xbox_route_v30_20261128/clock-lb-return.json) terminó en **Sin avance, motivo 10**, con fallo motor 0, progreso 0 y aproximadamente 0.763 m restantes según la GUI. El usuario lo vio prácticamente quieto. En el segmento crudo de 590 controles hay **19 muestras activas** entre 417785 y 421475 ms del STM32: referencias de magnitud 1.962–2.037 revoluciones por minuto, velocidades publicadas en cero y duty de 1.2–5.5 %. A 421675 ms ya estaban en cero las referencias y todas las salidas. Los 3.690 s entre muestras activas extremas no son una medición exacta de la duración total de accionamiento. No hubo fallo motor/driver ni incidente D1 en esta captura; es un resultado distinto al fallo 128 de la sesión anterior. No se completó el retorno ni se midió su precisión física.

La [última carga con aporte estático](../Tests/evidence/xbox_route_v30_20261128/friction-deployed.json), boot **2064243306**, está verificada por ST-LINK y arranque. Añade **kS = min(0.14, límite de salida)** únicamente a las referencias no nulas del cierre Xbox. Se suma antes del PID y de la saturación; **no es un mínimo obligatorio del 14 %** y el PID puede reducir o cancelar ese aporte. Manual conserva kS = 0. Continúan el límite autónomo del 25 %, respuesta de motores de un segundo y parada por falta de avance de cuatro segundos. Ki = 0.006 se reaplicó temporalmente en RAM a las cuatro ruedas con ACK y lectura posterior, manteniendo Kp = 0.002 y Kd = 0. El arranque inicial mostró cero fallos/salidas, cuatro mediciones válidas, marco 1, IMU origen 1 sin calibrar y ruta vacía; después se completaron Menu, dos X y el primer cierre descrito a continuación. Los recibos de los arranques anteriores se conservan.

El [primer cierre físicamente completado](../Tests/evidence/xbox_route_v30_20261128/friction-first-return.json) tiene dos capturas X aceptadas en el raw: `(0,0)` con orientación **+0.053°**, y `(0.762,0.013)` m estimados. No se confunde ese segundo checkpoint con la pose posterior durante alineación `(0.759,0.020)` m. El raw valida 1,782 P1, 891 I1, dos W1 únicos y 356 D1, con fallo motor/driver 0 y las cuatro mediciones válidas durante sus 885 controles del segmento final. Registra manejo manual y el inicio de alineación autónoma, pero **termina antes de la aproximación final y la parada**.

La GUI observó la secuencia Alineando hacia el inicio → Recuperando ángulo inicial → Circuito completado. Antes de moverlo a mano, la pose final mostrada fue **`(0.016,−0.001)` m y −0.6°**, con orientación inicial redondeada a +0.1°. Eso corresponde a **unos 1.6 cm de error estimado de posición y 0.65–0.7° de orientación**, sin regla externa ni precisión estadística. Después, el panel mostró Desarmado y referencia, rampa, velocidad, error y duty en cero en las cuatro ruedas. La llegada y esa parada se sustentan en la GUI y en la confirmación del usuario: **«Regresó al inicio y recuperó la orientación»**; no se atribuyen al raw, que ya había terminado. El usuario confirmó moverlo a mano después: la pose posterior `(−0.036,0.022)` m / −19.4° queda excluida del error final.

Es **un solo cierre completado**, sin repeticiones adicionales. La geometría tampoco fue idéntica al intento fallido: el nuevo segundo punto está en X positivo y necesitó aproximadamente media vuelta, mientras el anterior estaba en X negativo y pedía unos 2.7° de corrección. Por ello no se atribuye el éxito a kS aisladamente ni se declaran ganancias finales para todas las rutas. La recuperación R tras fallo real sigue sin probarse. Ruta y Ki = 0.006 viven en RAM; el Ki inicial persistente continúa en 0.003 y un reinicio exige nueva preparación.

## Mandos

| Acción | Control |
| --- | --- |
| Conducir manualmente | Mantener RB y pulsar A; después usar la palanca izquierda. |
| Cambiar límite manual | Y alterna entre referencias máximas de 80 y 330 revoluciones por minuto. No modifica el límite autónomo. |
| Guardar posición actual | Pulsar y soltar X. El STM32 toma su propia pose fresca. |
| Cerrar la ruta y regresar | Centrar la palanca y pulsar LB, con A, B y X sueltos. No hace falta mantener RB. |
| Parar el modo automático | B, otra pulsación de LB, mover la palanca, desconectar el mando o perder su enlace. |
| Borrar los checkpoints | Con el carrito detenido y desarmado, mantener View + X durante un segundo. No cambia el origen. |
| Calibrar y fijar un origen nuevo | Con la ruta vacía y el carrito quieto/desarmado, mantener Menu durante dos segundos. |

View es el botón de los dos rectángulos y Menu es el de las tres líneas. View + X no guarda simultáneamente un punto. Soltar los botones entre pulsaciones; una entrada mantenida desde una reconexión no se considera una solicitud nueva. B normal detiene, pero **no borra** la ruta.

En manual, soltar RB detiene y restablece el modo normal. En la misión autónoma de cierre, RB ya no actúa como permiso mantenido: el permiso viene del inicio explícito con LB y de las actualizaciones recientes del Xbox. Los fallos y las paradas no reanudan la marcha automáticamente.

## Procedimiento completo

1. Encender el carrito con la configuración de PCB1 existente, IMU sujeta al chasis y ruedas/encoders conectados. Con alimentación de la pila, la NUCLEO conserva JP2 en EXT. No hace falta computadora para enseñar o ejecutar la ruta.
2. Al comenzar una sesión nueva, dejar la ruta vacía y el conjunto inmóvil y aproximadamente horizontal. Mantener **Menu dos segundos** y esperar la calibración. Este gesto solicita unas 200 muestras; solo después de completarlas correctamente fija X, Y y giro en cero. No se declara éxito al recibir la solicitud.
3. Para repetir esa preparación cuando ya hay checkpoints, primero detener y desarmar, borrar con **View + X un segundo** y después usar Menu. La calibración se rechaza si todavía hay puntos.
4. Pulsar **X en el inicio**. Ese primer checkpoint guarda posición y orientación de casa. Conducir manualmente con RB + A y usar X en los siguientes puntos que se quieran registrar.
5. Llegar al último checkpoint, guardarlo con X, centrar la palanca y esperar aproximadamente un segundo para que el ESP32 reciba la instantánea completa de ruta. Dejar libre de obstáculos el **segmento recto entre ese último punto y el inicio**: el LiDAR todavía no evita obstáculos.
6. Pulsar **LB desde el último punto**, con A/B/X sueltos. No se requiere B previo ni preparación desde la GUI. El STM32 revoca el manejo manual, detiene las salidas y espera 500 ms de reposo observado; dispone de hasta 2.5 s para iniciar. Si no reúne las condiciones, se queda detenido.
7. Observar el giro inicial, el avance directo hacia casa y el ajuste final de orientación. B u otra pulsación de LB permiten cancelar. Al terminar, la misión permanece detenida.

La solicitud LB exige estar a no más de **0.15 m del último checkpoint** y tener pose, IMU y realimentación válidas. No exige volver manualmente al primer punto. Si después de terminar se pulsa LB estando en casa y el último checkpoint queda a más de 0.15 m, se rechaza: no se inventa otro recorrido completo. Si el último ya está dentro de 3 cm de casa, se realiza solamente la alineación final.

Una nueva pulsación de LB puede recuperar exclusivamente una parada por vencimiento del permiso después de reconectar el mando. El STM32 vuelve a exigir reposo, sensores recientes, drivers sin fallos, ruta del mismo marco y proximidad al último punto. Esa recuperación conserva pose y checkpoints; reconectar por sí solo no inicia movimiento. Los demás fallos no se limpian mediante LB.

En particular, `STALLED` (razón 10: no hubo suficiente avance o corrección angular) no se recupera con LB en esta revisión. Para otra prueba hay que detener, vaciar la ruta con View + X y realizar la preparación explícita con Menu antes de volver a enseñar. No hay reintento automático ni ampliación de los tiempos de protección.

Si se detuvo por un fallo del supervisor de motores, soltar los controles y mantener B durante un segundo solicita la recuperación explícita R existente. Solo se acepta con los motores deshabilitados, realimentación válida y 500 ms de reposo y drivers sin fallo. Después de una R aceptada, la navegación intenta limpiar exclusivamente su fallo `SUPERVISOR` en el siguiente muestreo, comprobando también pose, IMU y encoders recientes. Conserva pose, marco y checkpoints y queda detenida: otra LB será necesaria para moverse. Si falla esa comprobación, el fallo de navegación permanece; no hay reintento automático. Si el motor ya se recuperó pero la navegación sigue en fallo, esta revisión requiere reiniciar y volver a preparar/calibrar y enseñar la ruta. La recuperación no cambia ganancias ni reduce la protección de respuesta.

X y LB **nunca ponen la pose en cero**. El gesto Menu es la acción de preparación desde el mando que cambia explícitamente el origen, y solo se admite con ruta vacía. B durante esa calibración cancela la aplicación del nuevo cero; el inicio manual continúa bloqueado hasta que termine o falle la adquisición de calibración, cuyo límite es de unos diez segundos. Un fallo no se presenta como calibración completada.

## Dónde viven los puntos y qué muestra la GUI

Los checkpoints viven en **RAM del STM32**, hasta 32 puntos. Continúan disponibles después de B, conducción manual y reconexión del ESP32 o de la GUI. Reiniciar o apagar el STM32 los pierde. No se escribe una ruta automáticamente en memoria no volátil y abrir un JSON antiguo no la instala en el carrito.

El primer X fija la posición y orientación de casa. Cada captura aceptada y cada borrado incrementan la revisión de ruta. La captura usa la pose del propio STM32 de hasta **30 ms**, sin depender de que el ESP32 o la GUI hayan recibido a tiempo una trama de posición. Se rechazan puntos repetidos consecutivos, coordenadas fuera de rango, una ruta llena o capturas durante la misión/calibración. Un rechazo no añade un checkpoint ni sustituye el anterior.

La GUI funciona sin internet mediante:

```text
Carrito STM32 ↔ UART ↔ ESP32 del carrito ↔ ESP-NOW ↔ receptor USB ↔ GUI localhost
```

El receptor extra se conecta solo por USB, con todos sus pines libres. El puerto COM puede cambiar. En la GUI debe seleccionarse el receptor ESP-NOW, no el ST-LINK de la NUCLEO. La GUI muestra mapa, puntos, posición, orientación y estado; el cierre último→primero es un enlace visual, sin consumir un checkpoint número 33.

El STM32 publica una instantánea íntegra de ruta: R1 contiene identidad, marco, revisión, cantidad, orientación inicial y checksum; V1 transporta fragmentos de hasta ocho puntos. El ESP32 reúne todos los fragmentos y verifica el checksum antes de publicar la lista completa. Así, reconectar el visor recupera los puntos aunque no haya visto las pulsaciones X originales. W1 informa el resultado de una captura, pero no es la memoria autoritativa de la ruta.

## Pose, control y fases

Las coordenadas están en metros respecto al origen de navegación de la sesión: **X hacia el frente inicial, Y hacia su izquierda y giro positivo antihorario**. Los encoders aportan desplazamiento y el giroscopio BMI088 aporta velocidad angular compensada por calibración. La fusión usa una constante de 2 s. La geometría actual es de ruedas de 68 mm, separación entre lados de 200 mm y conversión provisional de 1132.1 cuentas por vuelta.

Esto es posición y rumbo relativos: no hay rumbo magnético ni corrección absoluta de posición. El deslizamiento y la deriva necesitan validación física. El LiDAR no alimenta todavía este controlador.

| Fase de la misión Xbox | Acción |
| --- | --- |
| Espera de inicio | Revoca manual, mantiene salidas detenidas y observa reposo antes de arrancar. |
| `TURNAROUND` (2) | Gira hacia el segmento directo que lleva a casa. |
| `RETURN` (3) | Pure Pursuit sigue el tramo último→primero hacia delante. |
| `FINAL_ALIGN` (4) | Se detiene junto a casa y recupera la orientación del primer X. |
| `COMPLETE` (5) | Mantiene referencias y salidas en cero. |
| `FAULT` / `STOPPED` | Movimiento cancelado; requiere una nueva solicitud explícita válida. |

Pure Pursuit toma un objetivo adelantado y calcula la curvatura para alcanzarlo: `curvatura = 2·y/d²`, donde `y` es el desplazamiento lateral del objetivo en el marco del carrito y `d` es su distancia real. Combina velocidad y curvatura para calcular las referencias izquierda/derecha. Cada motor conserva su PID de velocidad. El seguidor reduce velocidad cerca del final y respeta los límites de giro, ruedas y aceleración.

Los giros detenidos usan las ganancias angulares **Kp = 1.5, Ki = 0 y Kd = 0.15**. El controlador adquiere la condición de espera al entrar en ±0.5° y corrige otra vez si supera ±1°. No cambia esas ganancias al cumplir la tolerancia. Después de adquirir ±0.5°, puede estabilizarse dentro de la banda de liberación de 1°; se reporta el error final real. Antes de cambiar de giro a avance y antes de finalizar se exigen 500 ms de reposo observado.

El tramo se aproxima con tolerancia de 1.5 cm para dejar margen al giro final. Completar exige estar dentro de **3 cm estimados de casa**, haber adquirido la banda angular y permanecer dentro de ±1° durante el reposo. Si la posición final queda fuera del límite, no se declara éxito. Estas tolerancias son condiciones internas del programa, no precisión física acreditada.

## Límites y supervisión

La ampliación de alcance descrita en esta tabla corresponde al **candidato de software para rutas largas**; no acredita precisión física a esas distancias ni sustituye el respaldo ya ensayado. Conserva el recorrido automático directo del último punto a casa. Las pruebas antiguas C1 y los bancos USB mantienen por defecto sus límites de coordenadas ±3 m, ruta de 5 m y duración de 180 s.

| Parámetro | Valor del candidato de alcance largo |
| --- | --- |
| Muestreo/control | 10 ms; rechaza ejecución inválida o huecos superiores a 30 ms. |
| Ruta enseñada | Hasta 32 puntos; coordenadas entre −100 y +100 m por eje; separación mínima de 1 mm entre consecutivos; longitud enseñada máxima de 200 m. |
| Cierre directo | Distancia máxima de 100 m del último punto a casa; no equivale a volver por toda la polilínea enseñada. |
| Pose durante la misión | Cada coordenada debe permanecer dentro de ±100.5 m del origen de la sesión. |
| Velocidad autónoma | 0.08 m/s de crucero. |
| Anticipación | 0.20 m. |
| Referencia de cada rueda | Magnitud máxima de 45 revoluciones por minuto. |
| Giro solicitado | Magnitud máxima de 0.6 rad/s. |
| Aceleración de traslación / giro | 0.25 m/s² y 1.2 rad/s². |
| Duty autónomo | Máximo del 25 %, o el límite configurado si es menor. |
| Aporte estático del cierre Xbox | kS = min(0.14, límite); para referencia no nula, antes del PID/saturación, sin mínimo obligatorio. Manual: kS = 0. Provisional: un cierre físico completado con el conjunto, sin aislar su efecto. |
| Error lateral del tramo | Parada al superar 0.15 m. |
| IMU | Calibrada y válida; muestra de hasta 30 ms. |
| Ruedas | Las cuatro mediciones deben ser válidas; el supervisor vigila vigencia, respuesta y drivers. |
| Permiso del Xbox | G reciente, con separación menor de 150 ms; un token de tarea Bluetooth congelado durante 300 ms deja de autorizar. |
| Conexión Bluetooth | Propietario y generación actuales, supervisión BLE de 100–500 ms, tarea BT actualizada cada 50 ms y antigüedad máxima de 200 ms. |
| Heartbeat del STM32 | Vencimiento de 300 ms; no puede renovarse con una trama tardía después de detenerse. |
| Falta de avance | 4 s sin al menos 3 mm de progreso. |
| Giro detenido | Máximo 20 s por fase y vigilancia de mejora angular de 0.5° en 4 s. |
| Cierre completo | Presupuesto `max(180 s, 1.25 × distancia_directa / crucero + 40 s)`, redondeado hacia arriba al milisegundo; se rechaza antes de arrancar si supera 1800 s. |

Por ejemplo, un cierre de 50 m a 0.08 m/s recibe aproximadamente 821.251 s, y uno de 100 m recibe 1602.501 s. El presupuesto adicional no relaja las paradas por falta de avance de cuatro segundos, respuesta de motor de un segundo ni pérdida del enlace. X distingue ahora entre una coordenada fuera de rango (motivo 8) y exceso de longitud enseñada (motivo 9); el rechazo no cambia los puntos guardados ni la orientación de casa.

P solicita el inicio desde LB y G mantiene exclusivamente esta misión Xbox. En P/G, el campo `input` transporta el tiempo de la última ejecución de la tarea Bluetooth, actualizado por esa tarea independiente; A/D y los comandos de botones conservan el contador real de reportes HID. La edad del último evento HID es diagnóstica para los gestos y el automático: una entrada estable no equivale a pérdida del enlace. Se exige haber recibido datos reales de la conexión actual y se mantienen los botones y la palanca supervisados.

El permiso no depende de heartbeat de la GUI. G no autoriza el manejo manual ni cambia los permisos de las pruebas antiguas desde GUI. B, segunda LB, palanca movida, desconexión, tarea Bluetooth detenida, fin de permiso, sensor inválido o fallo del supervisor detienen la misión. Cualquier invalidación de Bluetooth revoca el modo automático, aunque el enlace se recupere antes de la siguiente lectura. Una reconexión o recuperación no reanuda la marcha: hace falta una nueva solicitud LB válida.

El modo manual alto de 330 revoluciones por minuto y 100 % de salida no se aplica al cierre autónomo. El duty no es una medición de corriente; la integración y calibración de corriente y las pruebas de carga siguen siendo tareas separadas.

El cierre Xbox añade una **compensación provisional de fricción `kS = 0.14` de duty**, recortada si el límite configurado es menor. Solo se añade cuando la referencia de rueda es distinta de cero y forma parte de la suma antes de la saturación y el antiwindup: no es un piso de salida, y el PID puede reducirla o cancelarla. El campo vale cero en manual y en los bancos anteriores. Se conservan las ganancias configuradas, el límite autónomo del 25 % y los watchdogs; no se fuerza una Ki nueva. Este valor todavía necesita calibración física. La motivación fue una prueba de corrección pequeña con referencias de unas 2 revoluciones por minuto, duty entre 1.2 % y 5.5 % y sin movimiento apreciable antes de la parada de cuatro segundos. Las ganancias modificadas en RAM no sobreviven una recarga del STM32.

## Compilación, respaldo y perfiles anteriores

Con las herramientas instaladas, desde la raíz del repositorio:

```powershell
python tools/build_firmware.py --target autonomous-imu
powershell -ExecutionPolicy Bypass -File esp32/manual_drive/build.ps1 -Transport espnow
powershell -ExecutionPolicy Bypass -File esp32/espnow_receiver/build.ps1
```

Compilar no carga los procesadores. La versión anterior del conjunto se conserva en [el respaldo funcional del 25 de noviembre](RESPALDO_FUNCIONAL_2026-11-25.md). Las instrucciones de conexión del receptor y del puente temporal están en [ESP-NOW y USB](ESP_NOW_USB.md). Después de programar el ESP32 del carrito usando el extra como puente, hay que retirar los cables hacia PCB1 y EN→GND para devolver el extra a su funcionamiento de receptor.

Se conservan los perfiles de banco `heading-bench` y `pure-pursuit-bench` por ST-LINK como herramientas separadas; sus órdenes `ANGLE`/`PATH` y el script [pure_pursuit_bench.py](../tools/pure_pursuit_bench.py) no son el procedimiento operativo Xbox descrito aquí. La misión antigua de repetir todos los checkpoints y regresar en orden inverso permanece cubierta por pruebas de compatibilidad, pero **no describe lo que LB ejecuta ahora**. [Control angular de banco](CONTROL_ANGULAR_PID.md).

## Evidencia y pruebas pendientes

La [prueba física de Menu v30](../Tests/evidence/xbox_menu_v30_20261128/README.md) confirmó IMU origen 2/calibrada → origen 3/calibrando → origen 4/calibrada, con flags 31 y fallo 0; la referencia de navegación pasó del marco 2 al 3. No hubo C1 de diagnóstico ni reinicio concurrente en esas capturas. La pose final reportó X/Y = 0 mm y ángulo entre +0.032° y +0.065°, sin afirmar cero angular exacto.

La [evidencia de checkpoints e intento LB](../Tests/evidence/xbox_route_v30_20261128/README.md) confirma dos puntos almacenados: `(0,0)` y `(−749,−16)` mm, revisión 6 y orientación de casa **179.544°**, tomada del primer X. LB inició la alineación, pero el supervisor detuvo el intento con fallo **128 (`0x80`)**, máscara de respuesta 4 correspondiente a LB: referencia 16.851 revoluciones por minuto, medición 0 y duty 14.2 %, sin fallo de driver. Tras la recuperación R solicitada con B durante unos dos segundos, los registros posteriores muestran fallo motor 0 y salidas en cero, mientras N1 conserva **FAULT/motivo 6, supervisión de motores**. El usuario confirmó por separado giro manual de las cuatro ruedas elevadas durante unos tres segundos y parada; esos registros no capturaron salidas no nulas. No se midió físicamente la distancia ni se completó el retorno.

La GUI corrigió la etiqueta del motivo 6 de N1 a «Supervisión de motores»; el motivo 7 continúa «Heartbeat vencido». Pasaron las 28 pruebas focales de comunicación/control remoto y la verificación de sintaxis; esto no valida físicamente la recuperación del STM32.

Las pruebas nativas verifican geometría y límites, memoria de ruta, referencias, captura fresca, contador de entrada congelado, secuencias y reloj desbordado, fases de misión, parada por fallos y comandos en cero después de completar. Las fuentes principales son [xbox_route_test.c](../acar_control/tests/xbox_route_test.c), [path_mission_test.c](../acar_control/tests/path_mission_test.c) y [fused_path_test.c](../acar_control/tests/fused_path_test.c).

La simulación del cierre directo desde el último punto hasta casa, con respuesta de motor de 120 ms y un lado 5 % más débil, terminó en **27.77 s**, con **0.014 m de error estimado de posición y 0.416° de error angular**. Se ejecutó sin hardware: verifica la implementación y no demuestra la precisión del vehículo sobre el piso.

El candidato largo pasó además las pruebas nativas de captura a 10, 50 y 100 m, rechazo de coordenadas de 100.001 m, límite enseñado de 200 m, conservación de las protecciones y cálculo del presupuesto. El ensayo integrado sintético de **retorno directo de 50 m** completó en **653.46 s**, con **0.014 m y 0.416°** de error del modelo, dentro de su presupuesto de 821.251 s. La intersección de anticipación se calcula con precisión doble para evitar cancelación numérica en segmentos largos. Estas cifras son resultados de software; la deriva de encoders y giroscopio, el deslizamiento y la precisión física a larga distancia siguen pendientes.

Para aceptar esta versión físicamente: enseñar dos o tres puntos en un área pequeña, dejar libre el cierre recto, pulsar LB desde el último punto y medir externamente la posición y orientación finales. Repetir al menos tres veces y conservar datos, revisión de ruta y video de la misma ejecución. Probar también B, segunda LB, movimiento de palanca, pérdida del mando, reconexión del visor y rechazo de LB estando lejos del último punto. El montaje rígido, la calibración final, el deslizamiento, la batería y la carga todavía requieren evaluación.

La implementación principal está en [xbox_route.c](../acar_control/xbox_route.c), [main.c](../acar_control/main.c), [path_mission.c](../acar_control/path_mission.c) y [fused_navigation.c](../acar_control/fused_navigation.c). La geometría del seguidor en [pure_pursuit.c](../acar_control/pure_pursuit.c) sigue el informe primario de [R. Craig Coulter, CMU-RI-TR-92-01](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf), con los ejes locales indicados arriba.

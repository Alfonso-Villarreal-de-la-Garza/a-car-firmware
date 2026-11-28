# Regulación de velocidad

Esta base conecta los cuatro encoders con el regulador y TIM1 en la
NUCLEO-H753ZI. La telemetría y los comandos usan USART3 PD8/PD9,
USB ST-LINK a 230400 baudios, 8N1.

La misión nueva de **enseñar con Xbox y cerrar la ruta con Pure Pursuit** usa
`autonomous-imu`, ESP32 del carrito v28 y receptor USB v4 compatible. X guarda
los puntos en el STM32 y LB desde el último inicia el regreso directo al
primero, sin mantener RB, con orientación final del primer X. La GUI solo
observa. Las simulaciones están aprobadas y la aceptación física sigue
pendiente. [Procedimiento y límites](../docs/PURE_PURSUIT_TEACH_REPEAT.md).

El perfil `manual-imu` corresponde al respaldo funcional. Sus versiones exactas,
conexiones y recuperación se fijaron en
[el respaldo funcional del 25 de noviembre](../docs/RESPALDO_FUNCIONAL_2026-11-25.md).
Los bancos DRV8871 y ensayos de diagnóstico descritos aquí son perfiles
separados; la PCB actual tiene cuatro DRV8874 y cuatro lazos independientes.

## Funcionamiento

- Muestreo y control cada 10 ms en SysTick con tiempo real de DWT.
- PWM de 20 kHz, cuatro duty independientes y PE0 común.
- Arranque en sleep, duty cero y ganancias cero.
- Consigna limitada a ±330 RPM y duty de banco limitado a 50 % como máximo.
- Rampa de consigna de 200 RPM/s.
- Armado explícito después de 500 ms con las cuatro ruedas bajo 10 RPM.
- Timeout de comando a 500 ms. Una falla exige STOP y ARM nuevos.
- En marcha, cambiar el signo de una consigna detiene y enclava una falla.
- La derivada usa velocidad medida filtrada y la integral tiene antiwindup.

Los umbrales de reposo, rampa, timeout y límites son valores iniciales de
banco. Deben verificarse con la mecánica y la alimentación reales.
La adquisición de corriente IPROPI queda pendiente. Para invertir,
usar STOP, esperar reposo y caída de corriente comprobada en banco y
configurar la nueva consigna antes de ARM.

La lectura de encoder comprueba ahora el reloj, la habilitación y la
configuración del periférico antes de aceptar el contador. Si fallan,
la muestra queda inválida; la ruta existente impide el armado o detiene
el supervisor. Un contador cero válido sigue permitido. Esto no demuestra
que ambos cables del encoder estén conectados ni detecta por sí solo un
canal físico atascado.

En la revisión del 22 de noviembre de 2026, RB recuperó el conteo tras
reiniciar manualmente la NUCLEO y leer solo por USB. El acceso con
CubeProgrammer parece interferir con su reloj, aunque no se confirmó
en qué fase. En esas capturas LB no tenía señal útil en B, incluso después
de reinsertar el conector. La evidencia y los límites de ese diagnóstico están en
[summary.json](../Tests/evidence/encoder_feedback_20261122/summary.json).

Posteriormente se cargó y verificó `manual-imu` de `ecc7a3b`, seguido de
RESET físico y captura únicamente por serie, con el mando apagado. LB
acumuló 1857 cuentas en un sentido y un cambio neto de −3202 al invertirlo;
se observaron los cuatro estados A/B y cero errores de lectura de encoder.
Las salidas siguieron en cero. El usuario también había movido o reinsertado
el conector: el fallo no se reprodujo y no se aisló cuál cambio lo eliminó.
La prueba cruzada LF/LB queda como diagnóstico si reaparece. No se verificó
todavía el PID con potencia ni se cargó la corrección del ESP32 en esta sesión.
[Evidencia de la nueva prueba](../Tests/evidence/lb_encoder_20261122/summary.json).

## Compilar

Ejecuta `python tools/build_firmware.py --target motor-control --toolchain-bin '<tools/bin>'`
desde la raíz. Los resultados están en `build/motor-control`.
El firmware de encoders conserva su compilación con `--target encoder-bench`.

### Manejo manual con Xbox

`--target manual-control` añade el enlace de PCB1 por USART2 a 115200 baudios:
PD5/TX (CN9-6) llega a GPIO16/RX del ESP32 y GPIO17/TX llega a PD6/RX
(CN9-4). USART3 y el USB ST-LINK conservan el diagnóstico a 230400 baudios.
El firmware del mando y las instrucciones están en
[esp32/manual_drive](../esp32/manual_drive/README.md).

La palanca izquierda mezcla avance y giro. Mantener RB y pulsar A autoriza
la marcha, incluso con la palanca inclinada; soltar RB o pulsar B la cancela. La pérdida
del mando o del enlace no conserva el permiso. Para invertir se detienen
las salidas y se esperan 500 ms de realimentación en reposo antes del rearme.
STOP por USB prevalece sobre el mando.

La configuración provisional está en `manual_config.h`: Kp 0.001, Ki y Kd
cero, feedforward 0.003, salida normal máxima 0.25 y referencias de hasta
±80 RPM. Con el mando autorizado y RB mantenido, Y alterna entre ese modo
y referencias de hasta ±330 RPM con salida máxima 1.0 (100 %). El PID, la rampa,
la supervisión y las paradas siguen activos. Cada pulsación cambia una vez;
B, soltar RB o perder la comunicación restablecen el modo normal. Actualizar
ambos procesadores para aplicar el límite nuevo de Y. El modo anterior del
80 % pasó dos avances con parada al soltar RB tras corregir el arranque del
driver. La revisión al 100 % pasó la prueba de banco con las cuatro ruedas
levantadas, sin fallos registrados; [resultados y alcance](../docs/MANUAL_HIGH_MODE_100.md).
Se confirmó físicamente la máscara de dirección `0x05`: LF y LB usan
PH=1 y signo de encoder -1 para avanzar; RF y RB usan PH=0 y signo +1.
Las 1132.1 cuentas/vuelta se conservan como calibración de banco heredada.
El ajuste bajo carga y la navegación automática quedan pendientes.

El perfil `--target drv8871-three` usa tres módulos DRV8871 externos para
LF, RF y LB. Cada rueda tiene su estado PID, referencia y PWM independientes.
RB permanece sin salida y su encoder no participa en el armado ni en el lazo.
Las tramas conservan cuatro posiciones para ser compatibles con el hub;
RB aparece sin medición válida en la línea `control`.
Este banco acepta referencias de 0 a 330 RPM y `phase = 0`: IN2 permanece
bajo. El perfil de la PCB `motor-control` conserva su funcionamiento.
El cableado está en [DRV8871_THREE_WIRING.md](DRV8871_THREE_WIRING.md).

Los términos proporcional, integral y derivativo se ejecutan en cada lazo
cada 10 ms. Kp, Ki y Kd se configuran mediante `CFG`; no se cargan ganancias
supuestamente ajustadas. El arranque mantiene ganancias y salidas en cero
hasta configurar y armar explícitamente. Ki o Kd pueden ser cero para
comparar P, PI y PD. La derivada usa la medición filtrada para evitar el
golpe derivativo ante un cambio de referencia. La integral se congela si
agravaría la saturación de la salida y se reinicia con STOP o referencia cero.

El script `tools/three_motor_test.ps1` configura los tres PID, mantiene
el comando SET periódico y termina con STOP. Recibe arreglos de tres
ganancias y tres referencias en orden LF, RF, LB. Las ganancias se pasan
explícitamente y se registran junto con la telemetría de la sesión.

El perfil `--target drv8871-rear-pair` adapta ese banco a cuatro motores:
LF y RF independientes y los dos traseros en un tercer driver. Conserva
los cuatro encoders y utiliza el promedio de sus dos velocidades traseras
para un solo PID. El canal físico RB permanece apagado. Rechaza referencias
LB/RB distintas y requiere calibrar ambos encoders. CFG de RB debe repetir
los seis parámetros de regulación de LB, aunque CPR y signo sean propios.
Cambiar CFG de LB requiere volver a configurar RB. El script usa
`-RearPair`, tres referencias/ganancias y cuatro CPR/signos. El cableado
y las condiciones pendientes están en [DRV8871_REAR_PAIR.md](DRV8871_REAR_PAIR.md).

## Protocolo de banco

Los comandos ASCII terminan en salto de línea. Las respuestas son
`ack OK` o `ack ERROR`. Orden de ruedas LF, RF, LB, RB.

| Comando | Efecto |
|---|---|
| `STOP` | Duty cero, sleep común y reinicio del supervisor |
| `CFG rueda cpr signo phase kp ki kd kff limite filtro_s` | Configura una rueda estando desarmado |
| `SET rpm_lf rpm_rf rpm_lb rpm_rb` | Cambia consignas y renueva el timeout |
| `ARM` | Habilita los drivers si el supervisor acepta el estado |

`signo` es +1 o -1 para alinear el encoder con avance del carro.
`phase` es 0 o 1 para el nivel PH que mueve esa rueda hacia delante.
`cpr` son las cuentas en cuadratura por vuelta del eje de salida.
El límite de duty debe ser mayor que cero y como máximo 0.5.
El filtro de derivada se expresa en segundos.
Las ganancias necesitan caracterización del motor.

El perfil PCB admite una excepción de diagnóstico hasta 1.0: P/I/D deben
ser cero y el feedforward positivo. Una sola configuración puede superar
0.5; esa rueda queda reservada como único destino no cero en SET y ARM.
El STM32 corta el diagnóstico a los tres segundos desde ARM, incluso con
heartbeats o tras SET cero/reanudar. Después de STOP, configurar su límite
a 0.5 o menos para volver al control ordinario de varias ruedas. El script
requiere `-DiagnosticPulse`, duración máxima tres segundos y ganancias
PID cero; las restricciones particulares de los perfiles DRV8871 siguen vigentes.

Las ruedas que reciban una consigna distinta de cero requieren CFG.
Las demás permanecen a duty cero. El CPR inicial compartido de 1132.1
solo conserva la referencia del banco mientras se configuran las ruedas.

Una secuencia de prueba es STOP, CFG de las ruedas seleccionadas,
esperar reposo, SET, ARM, SET periódico y STOP. El script
`tools/motor_test.ps1` realiza esa secuencia para una rueda durante un
intervalo acotado. Sus parámetros obligatorios son puerto si cambia,
rueda, RPM, CPR, signo, PH de avance y Kp. Ki y Kd empiezan en cero.
El script usa la API serial de Windows y guarda la sesión en `captures/`.
La terminal y el panel deben liberar el mismo puerto antes de ejecutar el script.

Para probar PD usar Ki cero. Para probar PI usar Kd cero. El repositorio
incluye pruebas con una planta simulada para comprobar la implementación,
y el ajuste del vehículo se determina con mediciones.

## Telemetría

Cada 200 ms se transmiten la trama de cuentas compatible con el panel, una
línea `control` con estado, fallas, máscara de validez, RPM, duty, CPR y signo
por rueda y una línea `pid` con las consignas y ganancias. Las tres líneas
comparten una instantánea de muestreo. RPM, duty y CPR usan milésimas para
evitar printf de flotantes.

El formato de la tercera línea es

```text
pid t=<ms> ref_milli=<LF,RF,LB,RB> ramp_milli=<LF,RF,LB,RB> kp_bits=<LF,RF,LB,RB> ki_bits=<LF,RF,LB,RB> kd_bits=<LF,RF,LB,RB>
```

`t` lleva el mismo instante que la trama de cuentas. `ref_milli` contiene
las consignas firmadas en milésimas de RPM. `ramp_milli` contiene las
consignas después de la rampa, con el signo de la dirección de cada rueda.
Los campos de ganancias son los patrones IEEE 754 de 32 bits de los
`float` correspondientes, enviados como enteros decimales sin signo. Así
se conserva exactamente el valor almacenado, incluidas ganancias pequeñas.
Con los motores habilitados se informan las ganancias activas del
supervisor. Estando desarmado se informa la configuración editable.

Para decodificar una ganancia en JavaScript, usa un `DataView` de cuatro
bytes y la misma selección de orden de bytes en ambas operaciones.

```javascript
const view = new DataView(new ArrayBuffer(4));
view.setUint32(0, Number(bits), true);
const gain = view.getFloat32(0, true);
```

El entero transmitido representa el patrón de bits completo. La
decodificación anterior funciona independientemente del orden de bytes
nativo del equipo.

En `drv8871-rear-pair` se agrega al final de la misma línea PID
`groups=0,1,2,2 feedback_milli=<LF,RF,promedio,promedio> feedback_valid=<máscara>`.
Las referencias, ganancias y duty traseros reflejan un único actuador.
La línea `control` conserva las RPM físicas de cada rueda. El hub usa el
feedback explícito para el PID compartido y muestra tres lazos. Ambos
encoders traseros deben ser válidos para aceptar su promedio. La validez
de la adquisición no demuestra que un encoder esté conectado ni que los
dos motores tengan el mismo sentido mecánico.

Los estados son 0 desarmado, 1 despertando, 2 activo y 3 falla.
Los bits de falla son comando 1, realimentación 2, driver 4, timeout 8,
inversión 16, tiempo 32 y regulador 64. La máscara de drivers usa
bits LF=1, RF=2, LB=4 y RB=8.

La línea de control informa la velocidad calibrada que usa el lazo.
El panel la utiliza cuando está disponible. La adquisición del LiDAR y del
ultrasónico queda pendiente. La IMU usa el perfil descrito a continuación.

## IMU de PCB1: perfil manual-imu

`manual-imu` conserva el control manual y añade la BMI088 de PCB1.
Desde la raíz, compilar con
`python tools/build_firmware.py --target manual-imu --toolchain-bin '<tools/bin>'`.
Los resultados quedan en `build/manual-imu`; `manual-control` conserva
la versión sin IMU.

El 25 de noviembre se cargó y verificó `manual-imu`, fuente
`ae554a12a5f8ee7eb1d8b75e49f0617f2a52712054a06ffd4723457d0612fd02`,
HEX `004e0e6312b339ea302075bc5d7fed5d6d73ef522d147155310e675413bfe0a5`.
ESP32 v16 se cargó y verificó con la GUI I1. v17 añade el cero de vista
local y ya está cargada, con hashes verificados en sus cuatro regiones
y NVS conservada. Se identificó el ESP32 clásico ESP32-D0WD-V3 rev. 3.1,
MAC `8c:8c:29:b2:a0:e8`, en COM9 (antes COM10). SHA-256 de aplicación:
`bba028b0946f6f517d2c9ca37c32418ddd977b5cc10e5daee7ea5725971370a8`.
[Registro de carga v17](../Tests/evidence/imu_20261125/esp32_v17_flash.log).
La captura posterior de 45 s confirmó `identity` versión 17, AP listo
en `192.168.4.1`, estado desarmado y ausencia de errores.
La prueba física de giro/cero por Wi-Fi sigue pendiente. Pasaron 33 suites portables,
91 pruebas Node, 16 Python y 13 comprobaciones visuales sin scroll en
tres resoluciones; la CI de los siete perfiles STM32 pasó en `99427f4`.
La GUI `2244d93` está publicada en [hub.kimi3d.com](https://hub.kimi3d.com),
con sus diez assets verificados.

El STM32 en COM8 conserva la fuente `ae554a12…d0612fd02`, está desarmado
y tiene las cuatro salidas en cero. La IMU está presente, configurada
y con muestras válidas. El ciclo de alimentación borró la calibración
en RAM; la repetición provisional de las 18:45, con reposo confirmado por
el usuario, completó 200 muestras sin rechazos (`cal=2`), sesgos X/Y/Z
de 118/127/93 miligrados/s, banderas 31 y ángulo próximo a −0.062°, sin
errores ni huecos de muestreo. Se pierde de nuevo al cortar alimentación.
Montaje rígido y calibración final pendientes.
[Recalibración provisional](../Tests/evidence/imu_20261125/imu_calibrate_20261125_184535_402.log).

| Señal de la BMI088 | Conexión de PCB1 a la NUCLEO-H753ZI |
|---|---|
| SCL | PB8, I2C1, CN7 pin 2 |
| SDA | PB9, I2C1, CN7 pin 4 |
| VDD y VDDIO | 3.3 V de la NUCLEO, CN8 pin 7 |
| GND | GND común de PCB1 |

R21 y R22 son los pull-ups de SDA y SCL. Las direcciones I2C de siete
bits son `0x18` (acelerómetro) y `0x68` (giróscopo), con identificadores
`0x1E` y `0x0F`. El bus opera como máximo a 100 kHz, sin interrupciones
del sensor. Se configuran ±6 g y ±500 grados/s, ambos a 100 Hz.
Las lecturas se ejecutan en primer plano cada 10 ms; los encoders y
motores conservan su interrupción de muestreo y control.

El giro planar es un ángulo relativo, obtenido integrando el giróscopo Z.
La BMI088 no tiene magnetómetro: no proporciona rumbo absoluto y acumula
deriva. El signo inicial positivo horario requiere comprobar el montaje
físico. La calibración estima el sesgo con el carrito inmóvil durante al
menos 200 muestras y dos segundos; una rotación lenta y constante puede
confundirse con sesgo. Mantener el mando sin autorización durante ella.

Los comandos USB ST-LINK usan 230400 baudios, 8N1 y salto de línea:

| Comando | Acción |
|---|---|
| `IMU STATUS` | Consulta aceptada en cualquier estado; datos en la telemetría periódica |
| `IMU CAL` | Inicia calibración; al completarla correctamente fija el ángulo en cero |
| `IMU ZERO` | Fija el cero actual conservando el sesgo válido |
| `IMU RETRY` | Reinicia I2C1 y vuelve a identificar y configurar la BMI088 |

CAL, ZERO y RETRY requieren motores desarmados y ninguna autorización
del mando. CAL y ZERO exigen además lecturas recientes y las cuatro
ruedas por debajo de 2 RPM. Errores de lectura, saturación o huecos de
muestreo invalidan el ángulo hasta restablecer explícitamente su referencia.

La línea `imu` publica validez, calibración, aceleración, velocidad angular,
sesgo, ángulo y diagnósticos. Los campos `*_milli` se dividen entre 1000;
las unidades son m/s², grados/s y grados. La línea de GUI es
`sensor t=<ms> yaw=<grados|na> front=na`; `na` significa dato no válido.
La adquisición es de 100 Hz y la publicación USB nominal de 5 Hz.
Estas líneas USB anteriores se conservan. La integración nueva añade
I1 al enlace STM32–ESP32 y al USB, para transportar el ángulo a la GUI;
todavía falta verificar ese recorrido físico en la GUI del celular.

### I1: ángulo y vigencia independientes

La trama es
`@I1,boot_id,origin_seq,seq,time_ms,age_ms,flags,calibration,fault,yaw_mdeg,rate_mdps*CRC16`.
CRC-16/CCITT usa semilla `0xFFFF` y polinomio `0x1021`, sobre el contenido
entre `@` y `*`. Ángulo y velocidad angular se expresan en miligrados y
miligrados/s. Las banderas son presencia=1, configuración=2, muestra
válida=4, sesgo válido=8 y ángulo válido=16. Un ángulo válido exige las
cinco banderas, calibración completada, fallo cero y edad de fuente
máxima de 30 ms. Calibración informa 0 sin calibrar, 1 en proceso,
2 completada o 3 fallida. Una trama sin ángulo válido comunica el estado;
no representa una orientación de cero grados.

El identificador de arranque procede del comando H/HELLO aceptado por
el STM32, compartido con el diagnóstico y P1. Antes de ese intercambio,
I1 no declara el ángulo válido aunque la telemetría USB anterior ya
muestre una calibración. `origin_seq` identifica los cambios de referencia
por calibración/cero; `seq` y tiempo impiden refrescar datos repetidos.
Esto no fusiona el giróscopo con la pose de las ruedas ni habilita motores.

Las ranuras UART de 50 ms priorizan ACK/S1, una trama de rueda T1 o
diagnóstico D1 y una sola trama auxiliar: P1 e I1 se alternan a 10 Hz
por flujo. El peor caso probado ocupa como máximo 394 bytes frente al
presupuesto de 480; no se envían P1 e I1 juntos en la misma ranura.
El ESP32 solo acepta un reloj STM32 asociado a un ACK de comando conocido,
con ida y vuelta máxima de 300 ms. Añade ese margen y 42 ms de UART al
acotar la edad, más la residencia posterior en el ESP32; HTTP añade la
duración completa de su petición. La GUI vence I1 a los 500 ms desde la
fuente, con plazo independiente del segundo de las ruedas. Duplicados,
colas antiguas y reinicios no renuevan el ángulo.

### Calibración provisional del 25 de noviembre

El usuario indicó que la IMU no estaba sobre una base estable y que no
se estaba realizando la calibración final. En el firmware anterior un
intento falló con 90 rechazos y la repetición aceptó 200 muestras. El giro
manual alcanzó +93.932°; esa captura terminó cerca de +85° antes del
retorno. Una captura posterior de cinco segundos leyó −2.089° al regresar.
Son observaciones separadas: no demuestran un error de precisión de dos
grados ni constituyen un ensayo formal de deriva.

Tras cargar el STM32 nuevo, `IMU CAL` aceptó 200 muestras y cero rechazos,
con sesgos X/Y/Z de 117/140/94 miligrados/s y último ángulo de −0.162°.
Solo se consultó el sensor y se calibró, sin órdenes de movimiento.
Ese resultado es histórico: la calibración en RAM se perdió con el ciclo
de alimentación posterior y se repitió provisionalmente a las 18:45,
como se indica arriba.
La aceptación requiere una base estable, repetir la calibración y medir
giros conocidos en ambos sentidos con retorno a cero. La prueba de I1,
la flecha y su caducidad por Wi-Fi sigue pendiente de aceptación en el celular.
[Evidencia y límites del ensayo](../Tests/evidence/imu_20261125/summary.json).

La escritura aplica
[ST ES0392, sección 2.19.4](https://www.st.com/resource/en/errata_sheet/es0392-stm32h742xig-and-stm32h743xig-device-limitations-stmicroelectronics.pdf):
limpia y cuenta BERR mientras continúa la transferencia del controlador,
con espera acotada, dos bytes transmitidos, STOP y bus libre obligatorios.
NACK, pérdida de arbitraje, desbordamiento y timeout siguen siendo errores.
La configuración se verifica por lectura de registros. `berr_cleared`
conserva estos eventos; `bus_errors`, `errors` y `write_errors` conservan
los fallos de transferencia. Una escritura abortada nunca se acepta.

La captura histórica inicial del 22 de noviembre
[`imu_none_20261122_014229_325.log`](../Tests/evidence/imu_20261122/imu_none_20261122_014229_325.log)
confirmó ambas identificaciones, `configured=1`, `valid=1`, `fault=0`,
lecturas a 100 Hz y cero errores de lectura, escritura y bus, con un BERR
limpiado. La calibración posterior aceptó 200 muestras sin rechazos y
activó `bias_valid=1` y `yaw_valid=1`. Durante los siguientes 5.717 s en
reposo, el ángulo permaneció entre −0.064° y −0.004°, sin errores ni huecos
de muestreo; los detalles están en
[`summary.json`](../Tests/evidence/imu_20261122/summary.json).
Es una observación corta en reposo, no una especificación de precisión.
La comprobación con giros conocidos y la validación del signo siguen pendientes.

## Odometría y captura de waypoints

Los perfiles PCB calculan posición relativa cada 10 ms a partir de los
incrementos de los cuatro encoders, con signos físicos LF/LB negativos y
RF/RB positivos. Se promedian las dos ruedas por lado y se integra el arco
diferencial. `vehicle_geometry.h` define 68 mm de diámetro, 200 mm entre
ruedas y la calibración provisional de 1132.1 cuentas/vuelta por rueda.
No se aplica todavía fusión con la IMU ni corrección de deslizamiento.

`ODOM STATUS` solicita el estado; `ODOM ZERO` fija la pose actual como
origen y `ODOM CFG 68 200` configura la geometría y crea un origen nuevo.
ZERO/CFG requieren motores desarmados, permiso manual revocado, cuatro
lecturas válidas y al menos 500 ms de reposo. No arman ni reclaman control
USB. Un fallo de realimentación, respuesta o temporización invalida la
posición hasta un ZERO explícito en reposo. El perfil PCB rechaza un CFG
de CPR distinto del calibrado en navegación para impedir escalas divergentes;
la recalibración se incorpora en `vehicle_geometry.h` antes de recompilar.

La trama CRC `P1` publica pose, geometría, tiempo, validez e identificadores
de arranque/origen a 10 Hz; en `manual-imu` alterna con I1, también a
10 Hz, dentro del presupuesto UART descrito arriba. El ESP32 devuelve `W1` al pulsar X, con una
posición congelada y su antigüedad. El STM32 solo valida y retransmite ese
metadato al USB; no modifica armado, consignas ni lease manual. Cambiar de
origen requiere volver a alinear las rutas guardadas. Las pruebas de host
verifican rectas, reversa, arcos, giro, reinicios y datos inválidos; no
constituyen una validación física de precisión de navegación.

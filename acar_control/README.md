# Regulación de velocidad

Esta base conecta los cuatro encoders con el regulador y TIM1 en la
NUCLEO-H753ZI. La telemetría y los comandos usan USART3 PD8/PD9,
USB ST-LINK a 230400 baudios, 8N1.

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

La palanca izquierda mezcla avance y giro. Con la palanca centrada, mantener
RB y pulsar A autoriza la marcha; soltar RB o pulsar B la cancela. La pérdida
del mando o del enlace no conserva el permiso. Para invertir se detienen
las salidas y se esperan 500 ms de realimentación en reposo antes del rearme.
STOP por USB prevalece sobre el mando.

La configuración provisional está en `manual_config.h`: Kp 0.001, Ki y Kd
cero, feedforward 0.003, salida máxima 0.25 y referencias de hasta ±80 RPM.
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
El panel la utiliza cuando está disponible. La adquisición del LiDAR,
la IMU y el ultrasónico requiere sus módulos respectivos.

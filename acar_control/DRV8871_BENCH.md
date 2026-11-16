# Banco LF con DRV8871

El módulo de la fotografía expone GND, VM, IN1 e IN2.
Esta variante usa LF con IN2 permanentemente bajo y PWM de 20 kHz en IN1.
El giro inicial es de un solo sentido y se detiene dejando ambas entradas bajas.

## Cableado

Conectar con la salida de 12 V apagada y el USB desconectado.

| Señal | NUCLEO / conexión |
|---|---|
| DRV8871 IN1 | PE9, CN10 pin físico 4 |
| DRV8871 IN2 | PG14, CN10 pin físico 12 |
| DRV8871 GND | GND común con fuente y NUCLEO |
| Encoder A | PC6, CN7 pin físico 1 |
| Encoder B | PC7, CN7 pin físico 11 |
| Encoder VCC | 3V3, CN8 pin físico 7 |
| Encoder GND | GND, CN8 pin físico 11 o 13 |
| Dos cables de potencia del motor | Bornera MOTOR |
| Fuente de motor | Bornera POWER +/−, 12 V respetando la serigrafía |

El header VM pertenece a la alimentación de potencia del módulo.
Déjalo libre cuando se alimente el módulo por la bornera POWER;
VM no se conecta a la NUCLEO. El driver no necesita una conexión a 3V3.
La alimentación del encoder sigue siendo 3.3 V.

Los otros tres drivers quedan desconectados para esta práctica. Sus
señales de potencia no se utilizan. El firmware solo arma LF y no requiere
conectar los otros encoders. CN7/CN10 indican pines físicos de los
conectores, no números D de Arduino.

Por el incidente de alimentación inversa, antes de reconectar el USB debe
comprobarse que los 12 V no alimentan las líneas 3V3/5V de la NUCLEO.
La prueba física sigue pendiente de esa comprobación. Conectar y cargar
el firmware no es una prueba de que el puente o la tarjeta estén sanos.

## Perfil de firmware

Compilar con `--target drv8871-bench` en `tools/build_firmware.py`.
Comparte el regulador, supervisor, encoders y protocolo con el control PCB1.
La salida seleccionada es `motor_output_drv8871.c`.

Solo se acepta configurar LF con `phase = 0`, consigna LF positiva o cero y
consignas de las otras ruedas en cero. La configuración comienza sin
ganancias. STOP pone IN1/IN2 en cero, independientemente del preload del PWM.

El programa ejecuta un PID cada 10 ms nominales, usando el intervalo real
medido por DWT en la integral y derivada. Los tres términos están
implementados: Kp, Ki y Kd se cambian por CFG. La integral se detiene si
agravaría la saturación; la derivada usa la velocidad medida filtrada.
Las ganancias son provisionales. El arranque permanece desarmado y no
activa el motor hasta recibir CFG, SET y ARM explícitos. La ausencia de
comandos durante 500 ms apaga la salida. STOP y referencia cero reinician
el estado del controlador.

El HEX y ELF se generan en `build/drv8871-bench/`. La configuración usada
por el script LF comienza con Kp=0.001, Ki=0.0005, Kd=0.00001, salida máxima de 25 %
y cinco segundos de duración. Son valores iniciales para comprobar la
ruta de señal, no un ajuste validado ni una garantía de alcanzar la referencia.
El límite configurable llega al 100 % solo en este banco LF. Cuando el
límite supera 50 %, la tarjeta corta el ensayo a los diez segundos desde
ARM si hay algún término PID activo, o al segundo si las tres ganancias
PID son cero. Los comandos periódicos no prolongan esos límites.

## Lazo seleccionado para Practice 4.2

| Elemento | Definición del equipo |
|---|---|
| Variable controlada y unidades | Velocidad del motor delantero izquierdo, RPM |
| Referencia y actualización | RPM solicitadas por USB mediante SET; 0 a 330 RPM |
| Salida medida y unidades | RPM del encoder delantero izquierdo |
| Sensor y conversión | Encoder en cuadratura TIM8; RPM = delta_cuentas × 60 / (cuentas_por_vuelta × tiempo_s), con signo calibrado |
| Actuador y driver | Motor GM25-370 y módulo DRV8871 |
| Tarjeta STM32 | NUCLEO-H753ZI, STM32H753ZIT6 |
| Salida del controlador | Duty normalizado, 0 a límite configurable; 25 % inicial y 100 % máximo en LF, con ensayos por encima de 50 % acotados a diez segundos para PID o un segundo para solo feedforward |
| Periodo propuesto Ts | 0.01 s nominal, equivalente a 100 Hz |

El factor de 1132.1 cuentas por vuelta procede de 11321 cuentas en diez
vueltas del eje de salida del conjunto del banco anterior. Debe verificarse
si se utiliza otra unidad de motor/encoder.

```mermaid
flowchart LR
  R["Referencia solicitada · RPM · SET"] --> A["Rampa · 200 RPM/s"]
  A -->|"Referencia activa (+)"| S(("Σ"))
  S -->|"Error · RPM"| P["PID · Ts 10 ms · ganancias provisionales"]
  P --> L["Límite de duty y antiwindup"]
  L --> D["PWM 20 kHz · PE9 · DRV8871"]
  D --> M["Motor delantero izquierdo"]
  M --> E["Encoder PC6/PC7 · cuentas a RPM"]
  E -->|"Medición (−)"| S
```

Este mismo lazo puede extenderse a RF con su propio encoder y driver.
Los perfiles de tres canales y de la pareja trasera quedan como trabajo
de integración posterior y no son necesarios para la prueba inicial LF.

## Preparar y ejecutar la prueba

Para revisar la secuencia sin abrir el puerto serial ni mover el motor:

```powershell
./tools/lf_pid_test.ps1 -Preview
```

La configuración provisional activa los tres términos: Kp=0.001, Ki=0.0005,
Kd=0.00001, filtro de derivada de 0.03 s y feedforward cero. Las unidades
son duty/RPM, duty/(RPM·s) y duty·s/RPM, respectivamente. Para configurar
las ganancias sin enviar ARM ni referencia de movimiento:

```powershell
./tools/lf_pid_test.ps1 -Port COM8 -ConfigureOnly
```

Este modo envía STOP, CFG y STOP, comprueba las respuestas y guarda la
telemetría con el motor desarmado. La configuración es volátil y se debe
reenviar después de reiniciar o desconectar el USB de la NUCLEO.

Antes del primer ensayo PID con potencia se verifica el driver aislado:
VM a tensión de fuente y las entradas IN1/IN2 cerca de cero, sin NUCLEO ni
motor conectados. Después, con cableado y corriente verificados y la
rueda levantada, se comprueba el signo mediante un pulso de feedforward
con Kp=Ki=Kd=0. Así la realimentación no modifica la salida antes de
confirmar el signo. Una secuencia preparada de tres segundos es:

```powershell
./tools/motor_test.ps1 -Port COM8 -Wheel LF -Rpm 60 -CountsPerRev 1132.1 -EncoderSign 1 -ForwardPhase 0 -Kp 0 -Ki 0 -Kd 0 -Feedforward 0.0025 -DutyLimit 0.15 -Seconds 3
```

Este pulso usa como máximo 15 % de salida y permite observar el signo
del encoder. Si no hay movimiento no queda validado el signo. La prueba
de PID se realiza después con el signo confirmado; un signo incorrecto
puede aumentar la salida hasta su límite sin producir una falla de dirección.

### Resultado del pulso de diagnóstico, 15 de noviembre de 2026

Con autorización del usuario se ejecutó un pulso LF de un segundo al 100 %,
después de no observar giro en pulsos al 15, 25 y 40 %. Se registraron
aproximadamente 339 RPM y signo positivo con 1132.1 cuentas/vuelta. Todas
las respuestas fueron OK, sin errores de UART ni lectura del encoder;
STOP fue confirmado. No se determinó por qué no giró con los duty menores.
La corriente y las tensiones del driver no fueron medidas en esta sesión.

Solo `drv8871-bench` admite un límite de duty mayor al 50 %. Para solo
feedforward, con Kp=Ki=Kd=0, mantiene el corte automático a los 1000 ms
desde ARM. Para PID, con alguna de esas ganancias distinta de cero, el
corte se produce a los 10000 ms desde ARM. Ambos límites se mantienen
aunque sigan llegando comandos SET. El timeout de comunicación de 500 ms
y STOP continúan activos. Los otros perfiles conservan el límite del
50 %. El diagnóstico de feedforward del script exige LF, `-Seconds 1` y
`-DiagnosticPulse`; el límite habitual sigue siendo 25 %.
El pulso fue de salida fija por feedforward y no demuestra seguimiento PID.
Después se restauraron las ganancias provisionales con ConfigureOnly y
se comprobó estado desarmado, referencia cero y salida cero. La siguiente
prueba pendiente es el seguimiento de una referencia con el PID activo.

Después de verificar alimentación, encoder, signo y corriente, con la rueda
levantada y el firmware cargado, la prueba acotada se ejecuta con:

```powershell
./tools/lf_pid_test.ps1 -Port COM8 -Rpm 60 -CountsPerRev 1132.1 -EncoderSign 1
```

COM8 corresponde a la NUCLEO de reemplazo y puede cambiar. El signo +1 y el factor de
cuentas deben confirmarse antes de la prueba con potencia. Los parámetros
Kp, Ki, Kd, DutyLimit y Seconds se pueden cambiar sin recompilar. El script
configura LF, espera reposo, arma, renueva SET cada 100 ms y envía STOP al
finalizar. Captura la sesión en `captures/motor_LF_*.log`. El hub y el script
deben turnarse el puerto serial.

## Telemetría de la actividad

Además de las líneas compatibles con el hub, este perfil transmite:

```text
loop t=<ms> wheel=LF ref_milli=<RPM×1000> ramp_milli=<RPM×1000> measured_milli=<RPM×1000> error_milli=<RPM×1000> duty_milli=<duty×1000> valid=<0|1>
```

`ref_milli` es la consigna solicitada. `ramp_milli` es la referencia activa
del PID. `error_milli` es rampa menos medición, el error utilizado por el
regulador. Por ejemplo, `duty_milli=250` significa 25 %. Si `valid=0`, el
error no es una medición válida y no debe interpretarse como cero real.
Los mensajes salen cada 200 ms (5 Hz); el control se ejecuta cada 10 ms
(100 Hz). Esta captura evidencia la estructura y la operación general,
no todos los pasos ni transitorios rápidos del controlador.

El panel existente muestra también el error respecto a la consigna
solicitada. Durante la rampa puede diferir del error interno del PID.

## Evidencia de la prueba manual del 15 de noviembre de 2026

El firmware LF se cargó y verificó en la NUCLEO-H753ZI de reemplazo,
ST-LINK `002400233335510635383531`, puerto COM8. La tarjeta anterior
quedó apartada para diagnóstico. En esta prueba se conectó únicamente
el encoder, con el driver desconectado y los 12 V apagados.

En reposo se registraron 20 muestras sin cambios de cuentas ni errores.
Al girar el motor a mano en ambos sentidos se capturaron 100 muestras de
cuentas y velocidad durante aproximadamente 20 segundos. Las cuentas
abarcaron de -5623 a 1220, con cambios positivos y negativos. Se observaron
los estados A/B 00, 01, 10 y 11 y cero errores de lectura. Los 100 mensajes
de control mantuvieron estado desarmado, sin fallas y con todos los duty
en cero.

Las RPM calculadas estuvieron entre -63.599 y 74.198, usando el factor de
banco de 1132.1 cuentas/vuelta. Esta evidencia comprueba la adquisición y
el signo del movimiento. El ensayo de seguimiento con alimentación de
motor y el ajuste de ganancias siguen pendientes.

- [Registro serial manual](../Tests/evidence/lf_encoder_manual_20261115.log)
- [Resumen de la captura](../Tests/evidence/lf_encoder_manual_20261115.json)
- [Carga y verificación del firmware](../Tests/evidence/lf_firmware_flash_20261115.log)

El DRV8871 tiene protecciones internas, pero este módulo carece de salida
nFAULT y de IPROPI. Por eso `drivers=0` en este perfil indica ausencia de
entradas de falla externas disponibles. La corriente se comprueba con la
fuente o medición externa. El valor del resistor ILIM montado está pendiente
de identificación y no se deduce de la fotografía.

## Secuencia de validación

La comprobación manual, con 12 V apagados y encoder conectado, usa
`./tools/capture_lf_encoder.ps1 -Port COM6 -Seconds 20`. Envía únicamente
STOP, exige su confirmación y guarda texto serial y resumen JSON en
`captures/ensayosmanuales/`. El resumen informa cambios positivos y
negativos de cuentas, A/B, errores de lectura y RPM. Una captura sin
cambios no demuestra que el encoder esté conectado. El modo `-Preview`
permite revisar los parámetros sin abrir el puerto USB.

1. Capturar el encoder girando el eje a mano, con 12 V apagados.
2. Probar un duty bajo y acotado usando solo feedforward, con Kp, Ki y Kd
   en cero. Comprobar el giro, el signo del encoder y la corriente.
3. Configurar el signo de LF para que las RPM en el sentido de prueba
   resulten positivas.
4. Medir duty y RPM para obtener el feedforward de este módulo.
5. Comparar P y PD con Ki cero. Si queda error constante bajo carga,
   comparar con PI. Guardar cada prueba con ganancias, tensión y carga.

La etapa de solo feedforward evita que un signo de encoder todavía sin
calibrar convierta la primera prueba en realimentación positiva.
Las ganancias y el feedforward requieren validación con este puente y
su modo de recirculación.

[Hoja de datos TI DRV8871](https://www.ti.com/lit/ds/symlink/drv8871.pdf)

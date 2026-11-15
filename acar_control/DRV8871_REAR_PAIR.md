# Dos motores delanteros y una pareja trasera con tres DRV8871

El perfil `drv8871-rear-pair` controla tres actuadores: LF, RF y REAR.
LF y RF tienen un driver y un PID independientes. Los dos motores
traseros compartirían el tercer driver y un único PID, con realimentación
de sus dos encoders. Se conservan los GPIO de la PCB1.

**La conexión de potencia de la pareja trasera todavía no está validada.**
No se ha medido su corriente conjunta y sigue pendiente resolver el
incidente de alimentación inversa de la NUCLEO. Mantener los 12 V apagados
y el USB desconectado hasta comprobar el cableado y la alimentación.
La prueba con potencia queda pendiente de esas comprobaciones eléctricas.

## Señales de control y encoders

CN7 y CN10 indican el conector y su pin físico, no el número Arduino D.

| Actuador | Driver IN1, PWM de 20 kHz | Driver IN2, fijo bajo |
|---|---|---|
| LF | PE9 · CN10-4 · D6 | PG14 · CN10-12 · D2 |
| RF | PE11 · CN10-6 · D5 | PG12 · CN10-2 · D7 |
| REAR | PE13 · CN10-10 · D3 | PF3 · CN7-20 · D8 |

| Encoder | Canal A | Canal B |
|---|---|---|
| LF | PC6 · CN7-1 · D16 | PC7 · CN7-11 · D21 |
| RF | PB4 · CN7-19 · D25 | PB5 · CN7-13 · D22 |
| LB | PD12 · CN10-21 · D29 | PD13 · CN10-19 · D28 |
| RB | PB10 · CN10-32 · D36 | PD11 · CN10-23 · D30 |

Los cuatro encoders conservan alimentación de 3.3 V desde CN8-7 y tierra
común desde CN8-11 o CN8-13. El motor RB no utiliza su antiguo canal de
potencia PE14/PD14. Esos pines y PE0 permanecen inactivos en este perfil.
Las consignas negativas se rechazan: este banco admite un solo sentido.

## Potencia, corriente y orientación

Después de verificar que el módulo puede soportar la corriente conjunta,
ambos motores traseros se conectarían en paralelo a la misma bornera
MOTOR del tercer driver. LF y RF conservan sus propias bornas MOTOR.
No unir salidas MOTOR de drivers distintos ni utilizar una salida como
tierra. El negativo de la fuente, los GND de los drivers y el GND de la
NUCLEO comparten referencia, con el retorno de corriente de los motores
directamente hacia la fuente por el cableado de potencia.

Cada bornera POWER recibe +12 V y negativo de la fuente externa,
respetando su serigrafía. El pin VM del header queda libre al alimentar
por POWER y nunca se conecta al STM32. El DRV8871 no requiere 3.3 V desde
la NUCLEO; esa alimentación se destina a los encoders.

La ficha comercial compartida indica hasta 1.7 A nominales y hasta 5.6 A
de bloqueo por motor. Son datos orientativos de esa ficha, pendientes de
confirmar para estos motores. No demuestran que dos motores sean una
carga admisible para el módulo. El DRV8871 especifica 3.6 A de pico y
requiere respetar límites térmicos; no son 3.6 A continuos garantizados
para cualquier módulo. También debe comprobarse el ajuste de su límite
de corriente. El consumo de arranque y bajo carga de la pareja sigue
pendiente de medición. No provocar un bloqueo prolongado para obtenerlo.

Los motores montados en espejo pueden necesitar polaridades de potencia
opuestas para que las dos ruedas impulsen el carrito hacia delante.
Después se calibra por separado el signo de cada encoder para que ambos
informen RPM positivas en ese avance. Cambiar el signo del encoder no
cambia el sentido físico del motor. Toda modificación de cableado se
realiza con ambas alimentaciones desconectadas.

## Tres PID y cuatro mediciones

Cada 10 ms, LF y RF usan su propia RPM calibrada. El PID REAR usa

```text
rpm_rear = (rpm_LB + rpm_RB) / 2
error_rear = referencia_rear - rpm_rear
```

Las dos mediciones traseras deben ser válidas. Cada encoder conserva su
propio factor de cuentas por vuelta y signo. Las 1132.1 cuentas/vuelta del
banco anterior son un punto de partida y deben verificarse para cada
conjunto motor–encoder.

La salida del PID REAR modifica un solo PWM, en PE13. Ambos motores
reciben la misma señal eléctrica y pueden girar a distintas velocidades
por carga, fricción o diferencias entre motores. Regular su promedio no
garantiza que sus RPM individuales coincidan. Las cuatro RPM siguen
disponibles en la telemetría para observar esa diferencia.

El PID incluye integral con antiwindup y derivada de la medición filtrada.
Las ganancias empiezan en cero y se configuran sin recompilar; no se han
ajustado ni validado físicamente. Se conservan el armado explícito, el
arranque con salida cero, la rampa de referencia y el apagado por timeout
de comandos. El módulo no expone nFAULT y este banco no mide corriente:
un campo `drivers=0` no demuestra ausencia de una protección interna.

## Configuración y compilación

Compilar desde la raíz del repositorio:

```text
python tools/build_firmware.py --target drv8871-rear-pair --toolchain-bin <tools/bin>
```

El perfil reutiliza `motor_output_drv8871_three.c` y genera
`build/drv8871-rear-pair/drv8871-rear-pair.elf` y `.hex`. No sustituye los
perfiles anteriores de tres motores independientes o de la PCB1.

El protocolo conserva cuatro posiciones, en orden LF, RF, LB, RB.
Se configuran cuatro encoders con CFG, pero únicamente tres reguladores.
Los valores de Kp, Ki, Kd, feedforward, límite de duty y filtro de RB deben
coincidir con los de LB. Configurar LB antes de RB; modificar LB obliga a
volver a configurar RB. Los factores de cuentas/vuelta y signos traseros
pueden ser distintos.

La consigna trasera se repite en ambas posiciones:

```text
SET <rpm_LF> <rpm_RF> <rpm_REAR> <rpm_REAR>
```

El firmware rechaza consignas traseras distintas. Tras CFG y la comprobación
de reposo, ARM habilita el control y SET periódico mantiene vigente la
consigna. STOP detiene los tres actuadores. Antes de cualquier ensayo
físico también debe comprobarse cada encoder girando su rueda a mano:
una señal desconectada puede parecer una rueda en reposo.

`tools/three_motor_test.ps1 -RearPair` recibe tres referencias y tres
juegos de ganancias, junto con cuatro factores de cuentas/vuelta y
cuatro signos. Repite la configuración del regulador trasero para el CFG
de RB. Usar `-Preview` para revisar los comandos sin abrir el USB; el modo
de captura física sigue pendiente de la validación eléctrica indicada.

## Fuentes de la correspondencia

Los GPIO coinciden con la auditoría local de las redes de la PCB1 en
`hardware/pcb1_2026-11-11/pinout_audit.md`. Los números físicos y etiquetas
D se cotejaron con las tablas 18, 19 y 21 de ST UM2407, revisión 6.
En particular, RB utiliza CN10-32 y CN10-23. PE9 necesita
la ruta de puentes de soldadura hacia CN10-4 descrita en ese manual.

- [ST UM2407, NUCLEO-H753ZI / MB1364](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-boards-mb1364-stmicroelectronics.pdf)
- [TI DRV8871, alimentación, corriente y control del puente](https://www.ti.com/lit/ds/symlink/drv8871.pdf)

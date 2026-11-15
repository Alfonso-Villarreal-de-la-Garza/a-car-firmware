# Banco de tres motores con DRV8871

Se usan LF (delantera izquierda), RF (delantera derecha) y LB (trasera
izquierda), conservando los GPIO y conectores de la PCB1. Cada motor
necesita su propio DRV8871 y su propio encoder. RB queda sin driver.

## Señales

Los números CN7/CN10 son pines físicos del conector de dos hileras,
no números D de Arduino. La tabla incluye la etiqueta D para ubicarlos.

| Motor | DRV8871 IN1 (PWM) | DRV8871 IN2 (fijo bajo) | Encoder A | Encoder B |
|---|---|---|---|---|
| LF | PE9 · CN10-4 · D6 | PG14 · CN10-12 · D2 | PC6 · CN7-1 · D16 | PC7 · CN7-11 · D21 |
| RF | PE11 · CN10-6 · D5 | PG12 · CN10-2 · D7 | PB4 · CN7-19 · D25 | PB5 · CN7-13 · D22 |
| LB | PE13 · CN10-10 · D3 | PF3 · CN7-20 · D8 | PD12 · CN10-21 · D29 | PD13 · CN10-19 · D28 |

IN1 usa TIM1 CH1/CH2/CH3, respectivamente. El firmware mantiene IN2
en cero y regula la potencia con PWM de 20 kHz en IN1. Este perfil
admite un solo sentido de giro; las consignas negativas se rechazan.
Si el encoder informa velocidad negativa en ese sentido, su signo de
calibración debe invertirse antes de cerrar el lazo.

## Alimentación

| Conexión | Destino |
|---|---|
| VCC de cada encoder | 3V3 · CN8-7, distribuido a los tres encoders |
| GND de encoders y drivers | GND común · CN8-11 o CN8-13 |
| Negativo de la fuente de motores | GND común con drivers y NUCLEO |
| POWER + de cada DRV8871 | +12 V de la fuente externa |
| POWER − de cada DRV8871 | Negativo de esa fuente |
| Bornera MOTOR de cada DRV8871 | Los dos cables de potencia de su motor |
| VM del header del DRV8871 | Libre al alimentar mediante POWER; nunca al STM32 |

El DRV8871 no requiere una conexión de 3.3 V desde la NUCLEO. Los
3.3 V se usan para los encoders. La corriente de los motores debe
volver a la fuente por el cableado de potencia, sin pasar por la NUCLEO.
Este perfil no utiliza PE0, nFAULT ni IPROPI de la PCB1.

Realizar el cableado con los 12 V apagados y el USB desconectado.
El incidente anterior de alimentación inversa sigue pendiente de
comprobación: antes de volver a conectar el USB debe verificarse que
los 12 V no elevan las líneas 3V3/5V de la NUCLEO. Esta tabla no demuestra
que un driver o una placa que recibió tensión incorrecta siga funcionando.

## Firmware y PID

Compilar desde la raíz del repositorio con
`python tools/build_firmware.py --target drv8871-three --toolchain-bin '<tools/bin>'`.
Se generan `build/drv8871-three/drv8871-three.elf` y `.hex`.

Cada motor ejecuta su propio PID cada 10 ms, con PWM de 20 kHz,
derivada de la medición filtrada e integral con antiwindup. Las ganancias
empiezan en cero, las salidas apagadas y el armado es explícito. Las
ganancias Kp/Ki/Kd se suministran por CFG, sin modificarlas al compilar.
No hay ganancias ajustadas ni una prueba física validada para este banco.

El protocolo y el hub conservan el orden LF, RF, LB, RB. RB debe recibir
referencia cero y queda marcado sin medición válida. La referencia se
limita a 330 RPM, la rampa es de 200 RPM/s y el límite de salida es 50 %
como máximo; el script comienza con un límite de 25 %. Si faltan comandos
durante 500 ms, las tres salidas se apagan y requieren STOP y ARM nuevos.
El DRV8871 no expone nFAULT: `drivers=0` no demuestra ausencia de una falla
interna del módulo. No hay lectura de corriente en este perfil.

Con los 12 V apagados, comprobar cada encoder por separado girando su
rueda a mano. Un encoder desconectado puede parecer una rueda en reposo:
la validez de una muestra no comprueba que el cable esté conectado.
Confirmar el signo en el sentido de prueba antes de cerrar el lazo.
Las 1132.1 cuentas/vuelta son la calibración del conjunto usado en el
banco anterior; deben comprobarse para cada conjunto nuevo.

`tools/three_motor_test.ps1` recibe tres referencias y tres juegos de
ganancias en orden LF, RF, LB. Esta vista previa no abre el puerto USB:

```powershell
./tools/three_motor_test.ps1 -Rpm 60,70,80 -CountsPerRev 1132.1,1132.1,1132.1 -EncoderSign 1,1,1 -Kp 0.001,0.001,0.001 -Ki 0.0005,0.0005,0.0005 -Kd 0.00001,0.00001,0.00001 -Preview
```

Los valores del ejemplo solo ilustran la configuración; no son un ajuste
validado. El signo y las cuentas/vuelta también deben verificarse.
Para una captura física se quita `-Preview` después de comprobar
alimentación, corriente, sentido del encoder y ruedas levantadas.
El script configura, arma, renueva SET cada 100 ms, registra tramas en
`captures/` y envía STOP al finalizar. El hub y el script deben turnarse
el puerto serial: solo una aplicación puede abrirlo a la vez.

## Correspondencia verificada

La tabla coincide con las redes de LF/RF/LB en la auditoría local
`hardware/pcb1_2026-11-11/pinout_audit.md`. Los GPIO y números físicos
se cotejaron con las tablas 18, 19 y 21 del manual oficial ST UM2407,
revisión 6 (abril de 2026), para NUCLEO-H753ZI / MB1364.

No hay GPIO repetidos entre estas doce señales. PE9 requiere la ruta
CN10-4 seleccionada mediante SB28 cerrado y SB70 abierto, según la
tabla 14 del manual. PB5 debe tomarse de CN7-13/D22; no se debe confundir
con CN7-14/D11. El firmware de banco no debe habilitar QSPI sobre
PD12/PD13 ni SPI3 sobre PB4/PB5 mientras use esos encoders.

- [Manual ST UM2407, tablas 18/19/21 y configuración de puentes](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-board-stmicroelectronics.pdf)
- [Esquema oficial MB1364-H753ZI-C01, hoja 5 de conectores](https://www.st.com/resource/en/schematic_pack/mb1364-h753zi-c01-schematic.pdf)
- [TI DRV8871, entradas IN1/IN2 y alimentación VM](https://www.ti.com/lit/ds/symlink/drv8871.pdf)

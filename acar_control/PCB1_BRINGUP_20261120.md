# PCB1: diagnóstico y puesta en marcha, 20 de noviembre de 2026

## Actualización: encoder LB y giro por potencia

LB pasó una captura manual de veinte segundos: 99 reportes, cuentas en
ambos sentidos, cuatro estados A/B observados y errores reportados cero.
LF, RF y RB no cambiaron durante esa prueba. Las otras tres ruedas todavía
requieren prueba manual; estos resultados no son una calibración de CPR.

Después se ejecutaron pulsos autorizados de tres segundos en LB: al 15%
hubo giro con muestras cercanas a 48 RPM; al 100% hubo muestras activas
entre 333.892 y 339.200 RPM, usando todavía la conversión heredada de
1132.1 cuentas/vuelta. P/I/D estuvieron en cero: fueron pruebas de salida
fija por feedforward, no regulación PID. Las otras ruedas permanecieron
sin cuentas ni salida y no se reportaron fallos. STOP fue confirmado;
el registro posterior mostró salida cero y velocidad cero.

La revisión cargada para el segundo pulso es
`7c456560bfe2f8965272027c794ebc886f3e8b63`.
La [CI 44703547440](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/actions/runs/44703547440)
aprobó las pruebas y las cinco compilaciones. La nueva excepción PCB
admite límite mayor a 50% solo con P/I/D cero y feedforward positivo,
reserva una sola rueda tanto en SET como en ARM y corta a los 3000 ms
desde ARM. Los heartbeats ni SET cero/reanudar prolongan el plazo.
El PID ordinario conserva un máximo de 50%. Tras el ensayo se dejó LB
desarmada, con referencia y ganancias cero, feedforward cero y límite 25%.

## Resultado inicial, antes de las pruebas de LB

Se programó y verificó la NUCLEO-H753ZI con el perfil `motor-control` para
los cuatro DRV8874. El programa permanece desarmado. No se envió ARM ni
una consigna de movimiento durante esta sesión. LED1 quedó encendida y
el usuario confirmó que es visible. La prueba manual de encoders está
pendiente porque el usuario todavía no está listo para girar las ruedas.

## Interpretación del estado anterior

| Campo | Significado en este código |
|---|---|
| `state=3` | `MOTOR_FAULT`, estado de fallo enclavado |
| `faults=1` | `MOTOR_FAULT_COMMAND`, bit 0; no es timeout ni nFAULT |
| Timeout | `MOTOR_FAULT_TIMEOUT = 8` |
| Fallo del driver | `MOTOR_FAULT_DRIVER = 4` |
| `isr_bits=2` | `USART_ISR_FE`, bandera cruda de error de trama UART |
| `drivers=0` | Máscara acumulada de fallos de driver, no habilitación |
| `valid=1` | Solo bit LF válido; no significa cuatro encoders comprobados |
| `kp_bits=ki_bits=kd_bits=0` | Representaciones IEEE-754 de ganancias +0.0 |

Las definiciones están en `motor_supervisor.h`; `USART3_IRQHandler` guarda
bits de `USART3->ISR` antes de llamar a HAL. El valor 2 de esta máscara
significa framing. El valor 2 de `HAL_UART_ERROR_*` significaría noise, pero
esa segunda máscara no es la que imprime `isr_bits`.

Un error UART activa `rx_fault` y solicita recuperación del receptor.
La recuperación llama a `Stop()` y reinicia la recepción, conservando el
enclavamiento. SysTick traduce `rx_fault` a COMMAND incluso desarmado.
Un STOP explícito limpia el supervisor y `rx_fault`; no borra los
contadores históricos. También producen COMMAND una recepción inválida,
cola llena, fallo de rearme o un comando rechazado mientras está habilitado.
La captura antigua es compatible con esta ruta, pero no fecha el error
original ni demuestra su causa eléctrica.

La línea `loop ... wheel=LF` se compila únicamente con
`ACAR_DRV8871_BENCH`. El formato anterior identifica fuertemente ese
perfil dentro de este árbol; no permite establecer su commit exacto.
Ese backend mantiene PE0 bajo y devuelve siempre cero al consultar fallos,
porque el módulo DRV8871 carece de nFAULT. No era el perfil de esta PCB.

## Cambios y versión cargada

- Seleccionado `motor-control`, backend `motor_output_stm32.c`, cuatro
  motores y cuatro encoders. Pinout contrastado con el archivo de prueba
  incluido en el Gerber conservado y con el handoff de la revisión 925.
- Añadida identidad periódica con perfil, target, máscaras, habilitación
  de software, fallos de driver, revisión Git y huella de fuentes.
  Los formatos anteriores y la prioridad de los ACK se conservan.
- `LatchFault` ahora borra también las cuatro consignas solicitadas,
  además de duty, rampa y estados PID. Antes quedaban guardadas, aunque
  el enclavamiento ya impedía rearmar sin STOP. No se desactivó protección.
- Añadido encendido HIGH de LED1 en PG2, CN8-14/D49, a través de R27.
  LED2 pertenece al ESP32; no está conectado a un GPIO del STM32.

Revisión del firmware: `af06c350ade6010107ced62559898fdef2dfce7d`.

Huella de fuentes emitida por la tarjeta y coincidente con `build_info.json`:
`473f329d815c696ad7c0e27e2b532bc8f0a338e039fbd1296bd3182a9ecbeffb`.

SHA-256 del HEX programado:
`d473f6ae35a483c29cc4c7edef078d8fd6f13dd8cd84a9a55b4e5568f9e9b465`.

La identidad indica `git_dirty=1`: el workspace contiene archivos locales
adicionales. La revisión y la huella anteriores registran la compilación
real; no se afirma que sea una copia byte a byte del binario Linux de CI.

## Comprobaciones realizadas

| Prueba | Resultado y alcance |
|---|---|
| Lectura anterior sin transmisión | Reprodujo state 3/faults 1 y UART error 1/ISR 2; cuatro duty cero |
| Compilación GNU Arm local | `motor-control` compilado y enlazado |
| Programación ST-LINK | Escritura, verificación de lectura y reset confirmados por CubeProgrammer |
| Identidad por UART | `profile=4DRV8874`, `target=motor-control`, máscaras motor/encoder 15 |
| Lectura posterior a STOP | Tramo final: 15 reportes, state 0, faults 0, drivers 0, valid 15, cuatro duty cero, contadores UART cero |
| STOP | ACK recibido; sigue desarmado con consignas y duty cero |
| PE0 por SWD hot-plug | IDR y ODR bit 0 en cero; no se solicitó reset en esas lecturas |
| TIM1 por SWD | CCR1, CCR2, CCR3 y CCR4 iguales a cero, también después de STOP |
| nFAULT por SWD | PD7/PD3 y PE4/PE5 leídos HIGH en reposo; máscara de fallo cero |
| LED1 | PG2 IDR/ODR bit 2 HIGH y confirmación visual del usuario |
| PWM configurado | PSC 0, ARR 3199; reloj aceptado de 64 MHz: frecuencia nominal calculada de 20 kHz; falta medición de forma de onda |
| Regresiones y compilaciones CI | Pruebas portables y cinco perfiles ARM aprobados para af06c35 |

CI: [ejecución 44697601699](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/actions/runs/44697601699).
Las nuevas pruebas simulan cuatro estados PID activos y verifican su limpieza
ante timeout y comando inválido, conservación de fallos y rearme sin referencias
antiguas. El nuevo test de salida PCB verifica PE0, CCR, nFAULT, direcciones y
apagado ante duty inválido. Son pruebas de software; no sustituyen carga física.

Registros después de STOP:

```text
GPIOE IDR = 0x00000030, ODR = 0x00000000
GPIOG IDR = 0x00000004, ODR = 0x00000004
TIM1 PSC = 0, ARR = 3199, CCR1 = CCR2 = CCR3 = CCR4 = 0
```

Se conservaron las capturas completas, incluidos prefijos de datos recibidos
con timestamps antiguos. Abrir el puerto después de programar puede entregar
datos retenidos del programa anterior. El capturador ahora resume el último
tramo temporal contiguo y conserva todos los bytes originales, evitando
mezclar `valid=1` antiguo con `valid=15` actual.

## LEDs

El archivo `FlyingProbeTesting.json` enlaza LED1 con GND y R27; la otra
terminal de R27 llega a CN8-14/PG2. LED2 enlaza GND y R28, y R28 llega
a U1 pad 12 y P2-12. En ESP32-WROOM-32 ese pad corresponde a GPIO27;
hay que confirmar el módulo real antes de programarlo.
El primer barrido enumeró solo COM8 ST-LINK y dos puertos Bluetooth.
Después el usuario conectó otra placa ESP32, reconocida como CH340/COM9.
La consulta de chip no escribió flash y respondió modo de arranque 0x13,
sin entrar al cargador. Esa placa se utilizará como puente USB-UART con
su propio procesador deshabilitado mediante EN a GND. Todavía falta
confirmar el cableado al ESP32 de la PCB y consultar su identidad.

El sketch temporal `esp32/pcb_led_bringup` está compilado para ESP32 clásico
con Arduino ESP32 3.3.8: mantiene GPIO27 HIGH y transmite identidad a
115200 baudios. No se ha cargado en el ESP32 de la PCB ni en el extra.
No incorpora aún comunicaciones del vehículo ni sensores.

Fuentes de pinout y modo de operación:
[ST UM2407, tabla 19](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-boards-mb1364-stmicroelectronics.pdf),
[TI DRV8874, tabla 3](https://www.ti.com/lit/ds/symlink/drv8874.pdf),
[Espressif ESP32-WROOM-32](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf).

## Banco siguiente: una etapa cada vez

1. **Encoders, accionamiento deshabilitado.** Cuando el usuario esté listo,
   capturar cada rueda por separado, diez segundos en cada sentido. Deben
   cambiar sus cuentas y signo, sin movimiento significativo en otros canales.
   Detener la etapa si cambian otras ruedas o no hay conteo. `valid=15` en
   reposo solo indica cálculos numéricamente válidos, no sensores funcionales.
2. **Conversión por rueda.** Medir cuentas finales menos iniciales en un
   número conocido de vueltas. Los 1132.1 actuales son una referencia heredada
   para las cuatro ruedas; no se aprobaron cuatro calibraciones. No volver
   a multiplicar por cuatro una medida que ya incluye la decodificación.
3. **Primer pulso por motor.** Con todas las ruedas levantadas y zona libre,
   probar una salida de amplitud y duración limitadas, con P/I/D cero,
   para establecer sentido de motor y encoder. No usar feedback de signo
   desconocido. Los otros tres PWM permanecen en cero, aunque PE0 despierte
   los cuatro drivers. Interrumpir ante nFAULT o falta de respuesta coherente.
4. **Control.** Configurar ganancias provisionales después del signo y la
   conversión; comprobar saturación, STOP, timeout e inversión por etapas.
   El perfil PCB limita CFG a duty 0.5. Las ganancias y el pulso al 100%
   del banco DRV8871 no son una validación de los cuatro motores de esta PCB.
5. **Corriente y sensores.** IPROPI/ADC, enlace ESP32, RPLIDAR C1, BMI088
   y ultrasónico todavía requieren implementación/integración y pruebas
   específicas. Sus voltajes nominales no establecen comunicación ni medida.

Con DRV8874 en PH/EN, PE0 bajo selecciona sleep/alta impedancia; PE0 alto
con EN bajo selecciona freno por lado bajo. No son el mismo estado eléctrico.
El registro de PE0 bajo no demuestra una detención mecánica instantánea.

La batería, rizado, corriente, temperatura y operación bajo carga siguen
sin validación en esta sesión. Los 5 V y 3.3 V aportados en el handoff son
mediciones de reposo comunicadas por el usuario; no se volvió a identificar
la selección física de JP2. La carga y comunicación actuales sí funcionaron.

Evidencia: `Tests/evidence/bringup_20261120/`.

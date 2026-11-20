# A-CAR: cierre de sesión del 20 de noviembre de 2026

El usuario terminó las pruebas por hoy e indicó que desconectaría la STM32.
Se indicó desconectar también la batería de la PCB. No ejecutar más pruebas
de hardware hasta que el usuario retome y confirme el banco preparado.

## Estado al terminar

- NUCLEO-H753ZI, ST-LINK `002400233335510635383531`, COM8 durante la sesión.
- Firmware grabado y verificado: `motor-control`, perfil `4DRV8874`, revisión
  **7c456560bfe2f8965272027c794ebc886f3e8b63**. No confundir con el perfil
  antiguo LF/DRV8871 ni con commits posteriores que solo guardan evidencia.
- Huella de fuentes emitida:
  `ae6d9030c291a06af819357cbfe57644d714f1850139ee435bed2060f52c7e84`.
- Última operación: STOP y configuración sin ARM para LB, con referencia
  cero, Kp/Ki/Kd cero, feedforward cero y límite ordinario 25%. STOP
  confirmado y telemetría posterior desarmada con cuatro duty y RPM cero.
- El arranque sigue desarmado, sin ganancias y sin movimiento automático.
- El puerto serie quedó cerrado después de los scripts.

## Pruebas realizadas

| Elemento | Resultado |
|---|---|
| Carga de firmware PCB | Escritura y verificación ST-LINK correctas |
| Reposo inicial | PE0 bajo y cuatro CCR cero leídos por SWD; nFAULT altos |
| UART | Sin errores nuevos reportados después de la carga |
| LED1 | PG2/CN8-14 HIGH, encendido confirmado visualmente |
| Encoder LB manual | 99 reportes, cambios positivos y negativos, cuatro estados A/B, errores cero; otras ruedas sin cambios |
| LB, pulso 15%, tres segundos | Giro observado por encoder, aproximadamente 48 RPM; otras salidas y cuentas sin movimiento; STOP correcto |
| LB, pulso 100%, tres segundos | 14 snapshots activos de duty 1000; velocidad instantánea indicada 333.892 a 339.200 RPM; 21 comandos y 21 ACK OK, sin errores; STOP y detención registrados |
| Regresiones | CI 44703547440 aprobada, incluidas protecciones del pulso y las cinco compilaciones ARM |

Los pulsos tuvieron P/I/D cero; fueron pruebas de salida fija por
feedforward, **no un ensayo PID cerrado de esta PCB**. La conversión
1132.1 cuentas/vuelta sigue siendo heredada del banco anterior y no se
recalibró físicamente para cada rueda. El signo positivo de LB quedó
observado en la dirección eléctrica usada con PH=0; no se estableció
todavía qué sentido corresponde al avance mecánico del vehículo.

La primera captura etiquetada para LB, a las 02:24, fue realmente reposo:
el usuario confirmó que todavía preparaba la rueda. No fue un fallo del
encoder. La captura de giro real es `passive_20261120_022650_188`.

## Protecciones incorporadas y comprobadas en software

- Un fallo o timeout limpia ahora las cuatro consignas, duty, rampas y
  estados PID, manteniendo el enclavamiento hasta STOP.
- El PID ordinario de PCB conserva límite máximo 50%.
- La excepción de diagnóstico permite hasta 100% solo con P/I/D cero y
  feedforward positivo. Una única configuración alta reserva su rueda
  tanto en SET como en ARM; no se puede agregar ni cambiar otra rueda.
- El STM32 corta esa excepción a los 3000 ms desde ARM. Los heartbeats
  y SET cero/reanudar no reinician el plazo. El watchdog de 500 ms y
  nFAULT siguen activos.
- La configuración alta se conserva tras STOP; para uso ordinario debe
  bajarse a 50% o menos. Se hizo al cerrar la sesión: LB quedó a 25% y
  sin ganancias ni feedforward.

CI: https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/actions/runs/44703547440

## Pendientes al retomar

1. Confirmar alimentación y puerto; leer identidad y salidas sin movimiento.
2. Probar manualmente RF, RB y LF, una rueda a la vez, y revisar que las
   otras no cambien. RB usa LPTIM2 y todavía no se ha probado girando.
3. Calibrar cuentas/vuelta y signos por rueda antes de cerrar sus lazos.
4. Probar sus motores con pulsos limitados y con ruedas levantadas,
   únicamente cuando el usuario confirme que está listo.
5. Ajustar y probar control PID de la PCB. No copiar como ajuste validado
   los resultados del reporte Practice 4.2 del banco LF con DRV8871.
6. Implementar y verificar IPROPI/ADC, sensores y enlace ESP32 por etapas.

## ESP32 y LED2: aplazados por petición del usuario

LED2 pertenece al ESP32 de la PCB, por R28 hacia U1 pad 12 (GPIO27 en
ESP32-WROOM-32). El usuario conectó una placa ESP32 extra con CH340/COM9
para usar su puente USB-UART. La consulta sin escritura obtuvo modo de
arranque 0x13; no se programó ninguna de las dos placas ESP32.

Se proporcionó cableado propuesto con las placas apagadas: EN del extra
a su GND; GND a U17-1; TX/TX0 extra a U17-2/TXD0; RX/RX0 extra a
U17-3/RXD0, sin unir 5V ni 3V3 entre placas. **El usuario no confirmó
que este cableado esté terminado**, y pidió probar encoders antes.
No suponerlo conectado cuando se retome.

El sketch `esp32/pcb_led_bringup` está compilado, no cargado. Mantiene
GPIO27 HIGH y publica identidad a 115200 baudios. Antes de escribir hay
que identificar el ESP32 objetivo, comprobar su flash y conservar un
respaldo. Los detalles están en el README de ese directorio.

## Referencias de sesión

- Diagnóstico y procedimiento: `acar_control/PCB1_BRINGUP_20261120.md`.
- Evidencia: `Tests/evidence/bringup_20261120/`, incluidos subdirectorio
  `encoders/`, logs de los pulsos y configuración final.
- Captura sin transmisión: `tools/capture_telemetry_passive.ps1`.
- Análisis de cuatro ruedas: `tools/analyze_encoder_bank.py`.
- Ejecución de pulsos: `tools/motor_test.ps1`; no ejecutar una nueva prueba
  por una respuesta antigua de los formularios pendientes.

El problema inicial `state=3 faults=1` era MOTOR_FAULT/COMMAND y venía
acompañado de ISR crudo 2 (framing UART). No era timeout=8 ni driver=4.
No se estableció la causa física de ese evento histórico. La identidad
actual diferencia el firmware de cuatro DRV8874 del antiguo banco LF.

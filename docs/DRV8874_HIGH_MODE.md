# DRV8874: paro del modo alto y secuencia de despertar

## Evidencia del 27 de noviembre de 2026

En la prueba anterior, el modo alto solicitaba hasta 264 RPM y permitia
hasta 80 % de duty. La revision siguiente se describe en
[Modo manual al 100 %](MANUAL_HIGH_MODE_100.md). El PID
mantiene la rampa de referencia; el porcentaje es un limite, no PWM fijo.
Las capturas anteriores registraron MOTOR_FAULT_DRIVER (4), con mascara
de driver 3 (LF/RF). El fallo se conservaba aunque desapareciera el nivel
activo de nFAULT. Ki estaba en cero. No se midieron corriente, temperatura
ni transitorios de alimentacion, por lo que no se atribuye el evento a
sobrecorriente, calentamiento o subtension.

La primera captura tenia un hueco entre el ultimo movimiento normal y el
fallo. El registro D1 guardo referencias de 264 RPM con RPM/duty en cero
antes de la parada por fallo. Ese registro no acredita PWM real al 80 %
ni permite reconstruir la transicion que faltaba.

## Configuracion declarada en BOM y Gerber

El BOM declara IMODE a GND mediante R6/R8/R9/R10 de 0 ohm. En ese modo
el chopping normal no se indica por nFAULT. R4 = 16 kohm y R5 = 50 kohm
forman el divisor de +3.3 V a VREF: nominalmente 2.5 V. RIPROPI = 1.8 kohm
da un ITRIP nominal de 3.09 A por driver, distinto del umbral OCP y de una
corriente continua garantizada. Los valores y tensiones montados no se han
medido. Fuente y celdas: [BOM auditado](../hardware/pcb1_2026-11-11/bom_driver_values.json).

## Correccion de firmware

La figura 28 de [TI DRV8874](https://www.ti.com/lit/ds/symlink/drv8874.pdf)
muestra un pulso bajo de nFAULT al subir nSLEEP. La ruta anterior podia
despertar los drivers en SysTick y leer nFAULT en esa misma iteracion.
Ese pulso de despertar podia enclavar una falla sin aplicar PWM de marcha.

La nueva secuencia comienza un intervalo fijo de dos ticks de milisegundo
despues del despertar real. Durante la espera los cuatro compares PWM
permanecen en cero. Solo una muestra de nFAULT libre de fallos al finalizar
permite PWM. Los comandos repetidos no renuevan el intervalo. Una falla
persistente al vencerlo, o una falla durante el funcionamiento activo,
se enclava y apaga la salida. No se aplica debounce a las fallas activas.

Tambien se corrigieron las paradas general y autonoma para que no borren
una falla enclavada. La recuperacion explicita sigue requiriendo reposo,
realimentacion reciente y drivers libres de falla.

## Verificacion

- 46 suites portables y replay registrado: aprobados, fuentes estables.
- Nueve casos de integracion ejecutan las funciones de salida reales con
  supervisor/backend reales y HAL simulado. Se vigila cada escritura PWM:
  pulso al despertar, falla persistente, falla activa, cancelacion,
  desbordamiento de reloj y conservacion de falla tras STOP.
- Compilaron los perfiles autonomous-imu, manual-imu y lidar-diagnostic,
  en directorios separados del respaldo funcional.
- La imagen autonomous-imu se cargo y verifico por ST-LINK. El ESP32 v25
  y el receptor v3 no se reprogramaron.
- El usuario completo dos avances en modo alto, separados por una pausa,
  y paro al soltar RB. La captura continua termino con salidas, referencias
  y RPM en cero, sin fallos del supervisor ni de drivers.
- En el tramo vivo se analizaron 441 registros: los cuatro motores llegaron
  a 80 % de PWM y hubo 42 registros con referencia de 264 RPM en las cuatro
  ruedas. Los maximos observados fueron 254.967, 259.702, 254.623 y 255.363
  RPM (LF, RF, LB, RB). No son velocidades estabilizadas certificadas.
- Se excluyo un prefijo antiguo del buffer USB. Hubo un cambio de sesion
  ESP32 antes de iniciar el movimiento; la sesion fue estable durante los
  avances. El contador UART previo de 1 no aumento.

Evidencia resumida y hashes de los registros privados:
[validation.json](../Tests/evidence/high_mode_startup_fix_20261127/validation.json).

Esta prueba de banco con ruedas levantadas no mide corriente ni acredita
fiabilidad bajo carga. La correccion y el resultado se documentan sin afirmar
que se midio directamente el pulso de nFAULT en esta PCB.

# Plan de control y automatización de A-CAR

## Objetivo inmediato

Controlar las RPM de LF, RF, LB y RB con cuatro lazos independientes
en el STM32. El ESP32 y el navegador serán supervisores de comandos y
telemetría. El tiempo del lazo pertenece al STM32.

## Referencia de hardware

La revisión de fabricación es `Gerber_PCB1_2026-11-11.zip`.
Su tabla `FlyingProbeTesting.json` permite contrastar las redes de los pads.
La auditoría guardada en `hardware/pcb1_2026-11-11` distingue las conexiones
verificables de los supuestos del banco.

La continuidad, componentes montados, niveles y sentido físico se validan
en la placa ensamblada. Se conserva el orden LF, RF, LB, RB en todos los comandos.

## P, PD, PI y PID

El error es la consigna menos la velocidad medida. La salida normalizada
del regulador es el duty, entre 0 y el límite configurado para una rueda
en el sentido ya seleccionado.

`u = saturate(kff * referencia + kp * error + integral - kd * derivada_filtrada_de_rpm)`

- P corrige el error actual.
- PD se obtiene con `ki = 0`. D amortigua cambios de la velocidad medida.
- PI se obtiene con `kd = 0`. I corrige el error persistente bajo carga.
- PID habilita ambas acciones cuando los datos de prueba justifican su uso.

Cuando la velocidad se estabiliza, D vale cero. Por eso PD puede conservar
una diferencia constante entre consigna y medición. Un feedforward obtenido
de pruebas reduce el esfuerzo de realimentación, pero cambia con carga y alimentación.
El ajuste inicial propuesto es P, seguido de una comparación PD/PI con la
misma consigna y carga. La elección final depende del error estacionario,
sobreimpulso, ruido y recuperación ante carga medidos.

Las unidades son duty/RPM para `kp` y `kff`, duty/(RPM·s) para `ki`
y duty·s/RPM para `kd`. Las ganancias publicadas de ejemplo para otros motores
requieren ajuste propio.

La derivada actúa sobre la medición para evitar un salto por cambiar la consigna.
Un filtro de primer orden limita el ruido. La integral incluye antiwindup
cuando el duty está saturado y se reinicia al desarmar o invertir.

## Secuencia del firmware

1. Inicializar PE0 bajo y las cuatro salidas de PWM a cero.
2. Arrancar los contadores y establecer su referencia real.
3. Muestrear cada 10 ms desde una interrupción periódica, con tiempo medido.
4. Validar delta modular y tiempo. Aplicar el signo de encoder por rueda.
5. Convertir a RPM con su calibración y filtrar lo necesario para el control.
6. Comprobar armado, nFAULT, vigencia del comando y validez de la muestra.
7. Ejecutar el regulador por rueda y aplicar duty limitado y rampa de consigna.
8. Encolar telemetría y transmitirla en primer plano sin bloquear el muestreo.

El firmware de encoders de banco sondea a 10 ms y transmite de forma bloqueante.
La base de regulación de `acar_control` ya ejecuta el lazo periódico desde
SysTick y transmite en segundo plano por interrupción UART. El protocolo,
el cliente de ensayo y los límites de esta base están en su README.

## Etapas y criterios de cierre

| Etapa | Trabajo | Criterio para avanzar |
|---|---|---|
| 1. Congelar conexiones | Auditar tabla final y medir continuidad | Correspondencia de PWM, PH, nFAULT y encoders por rueda |
| 2. Encoders | Diez vueltas por rueda, ambos sentidos y rollover | CPR y signo propios, cuentas coherentes y canales independientes |
| 3. Driver abierto | Una rueda levantada, fuente limitada, PWM de 20 kHz | PH correcto, duty independiente, nFAULT leído y parada comprobada |
| 4. Identificar | Barrido de duty, ambas direcciones y carga representativa | Curva duty–RPM, zona muerta y respuesta temporal por rueda |
| 5. Cerrar velocidad | P primero y comparación PD/PI | Error, tiempo de establecimiento y sobreimpulso registrados |
| 6. Cuatro ruedas | Consignas individuales y conjuntas | Sin interferencia entre canales ni fallas de tiempo |
| 7. Movimiento del carro | Velocidad lineal y giro a consignas de rueda | Dimensiones y cinemática medidas, control de rumbo validado |
| 8. Editor de rutas | Marcar, editar, ordenar y guardar waypoints en coordenadas métricas | Guardar/cargar conserva puntos, orden, unidades y referencia del mapa |
| 9. Pure Pursuit | Seguir la ruta usando posición, rumbo y referencias de rueda | Seguimiento medido a baja velocidad, límites y parada final comprobados |
| 10. Autonomía y percepción | IMU, LiDAR y ultrasónico con tiempos y estados | Percepción y localización comprobadas antes de navegación |

El CPR de 1132.1 viene de 11321 cuentas en diez vueltas del motor de banco.
Su uso compartido actual permite comparar pines con ese mismo motor.
Cada motor del vehículo necesita su calibración. Con ese CPR, una cuenta
en 10 ms equivale aproximadamente a 5.3 RPM. La derivada puede amplificar
esa cuantización, por lo que se evaluará su filtro con datos reales.

El modelo del ensayo anterior sirve como punto de partida para simulación.
Su prueba con tensión continua y rueda suspendida no determina las ganancias
de los cuatro lazos con PWM y carga del vehículo.

## Waypoints y seguimiento de rutas

Editor de GUI implementado el 23 de noviembre de 2026. Permite crear y guardar
rutas sobre una cuadrícula local en metros. El seguimiento Pure Pursuit y
su transferencia al controlador siguen pendientes. Al integrarlos, el mapa,
la ruta y la posición estimada del carrito deben compartir referencia.

- Añadir puntos con clic o toque, numerarlos y unirlos según su orden.
- Mover, borrar, reordenar puntos y deshacer cambios; la edición solo modifica
  el borrador, sin activar movimiento.
- Guardar y cargar rutas en el navegador, y exportar/importar archivos JSON.
- Conservar versión, identificador de referencia, unidades, origen y puntos
  `(x, y)`. La conversión entre pantalla y metros debe funcionar con zoom y
  desplazamiento. Un reinicio de odometría exige confirmar de nuevo la
  alineación con el origen de una ruta guardada.
- Validar al menos dos puntos distintos, coordenadas finitas y segmentos de
  longitud positiva. El editor admite 256 puntos, coordenadas entre ±1000 m
  y archivos de hasta 256 KiB; informa si el navegador no puede guardar.

Se añadió odometría relativa calculada a 10 ms con los cuatro encoders:
diámetro de 68 mm y separación de 200 mm medidos por el equipo. Las 1132.1
cuentas/vuelta siguen siendo una calibración heredada del banco; falta
verificarla por rueda y comprobar distancia y rumbo en el piso. El rumbo
de este mapa se obtiene de las ruedas; aún no fusiona la IMU.

X captura una posición congelada en el ESP32, con origen y secuencia,
CRC y antigüedad máxima de 150 ms. La GUI exige posición vigente, grabación
explícita y origen compatible; elimina duplicados de USB/Wi-Fi y pausa
ante reinicio, datos vencidos, pérdida de eventos o edición. Guardar con
X no concede permiso de movimiento ni cambia las consignas.

Queda por integrar trayectoria recorrida, progreso y punto de seguimiento adelantado con distancia
configurable. También faltan velocidad, tolerancia de llegada y parada en
el último punto; repetir una ruta cerrada requerirá seleccionarlo explícitamente.

Pure Pursuit utilizará posición y rumbo válidos para generar consignas de
avance y giro, que se convertirán a referencias de velocidad de las ruedas.
El seguimiento requiere odometría calibrada y lazos de velocidad comprobados.
Se probará primero con rutas simples y baja velocidad, registrando el error
respecto a la trayectoria y la llegada al objetivo.

La transferencia de una ruta al controlador debe confirmar su recepción
completa, identificación y versión. Guardar, cargar o transferir una ruta no
autoriza movimiento. La activación será explícita, con límites de velocidad,
curvatura y RPM. Mientras se ejecuta, los cambios del editor afectan solo al
borrador; la versión activa se mantiene fija hasta su cancelación.
La pérdida de posición/rumbo vigentes, un fallo o una cancelación del mando
debe detener el seguimiento sin rearme automático. El protocolo de carga y
la selección de modo manual/automático todavía están por definir; las rutas
HTTP/WebSocket actuales siguen siendo exclusivamente de telemetría.

## Fallas y cambio de sentido

Una falla de driver, tiempo de muestra inválido o comando vencido lleva a
duty cero y PE0 bajo, con rearme explícito. La desconexión del navegador
se cubre con el timeout del STM32. Valor inicial de banco propuesto de 500 ms,
que debe verificarse antes del movimiento del vehículo.

Para invertir una rueda, bajar la consigna, llevar el duty a cero y comprobar
que la velocidad y la corriente hayan bajado. Cambiar PH, reiniciar el estado
del regulador y aplicar la rampa nueva. El umbral de velocidad, el tiempo de
espera y el criterio de corriente se determinan en la etapa de driver abierto.
PE0 es común a los cuatro drivers y una falla deshabilita el conjunto.

## Registro y control de versiones

Cada ensayo guarda fecha, revisión de placa, commit, rueda, CPR, signos,
tensión real, carga, consigna, RPM, duty y fallas. Se comparan consigna y
velocidad sobre el mismo eje temporal. Las ganancias se guardan por rueda.

Los commits conservan código, pinout y parámetros. La integración continua
compila el banco y ejecuta pruebas del regulador. La energización de la placa
y el ajuste de ganancias se realizan con pruebas de banco documentadas.

## Fuentes técnicas

- [TI DRV8874](https://www.ti.com/lit/ds/symlink/drv8874.pdf)
- [MathWorks, control de velocidad de motor](https://www.mathworks.com/help/simscape-electrical/ug/design-dc-motor-pid-control-using-classical-control-theory.html)

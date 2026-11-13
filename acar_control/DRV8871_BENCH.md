# Banco LF con DRV8871

El módulo de la fotografía expone GND, VM, IN1 e IN2.
Esta variante usa LF con IN2 permanentemente bajo y PWM de 20 kHz en IN1.
El giro inicial es de un solo sentido y se detiene dejando ambas entradas bajas.

## Cableado

Conectar con la salida de 12 V apagada.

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
La alimentación del encoder sigue siendo 3.3 V.

## Perfil de firmware

Compilar con `--target drv8871-bench` en `tools/build_firmware.py`.
Comparte el regulador, supervisor, encoders y protocolo con el control PCB1.
La salida seleccionada es `motor_output_drv8871.c`.

Solo se acepta configurar LF con `phase = 0`, consigna LF positiva o cero y
consignas de las otras ruedas en cero. La configuración comienza sin
ganancias. STOP pone IN1/IN2 en cero, independientemente del preload del PWM.

El DRV8871 tiene protecciones internas, pero este módulo carece de salida
nFAULT y de IPROPI. Por eso `drivers=0` en este perfil indica ausencia de
entradas de falla externas disponibles. La corriente se comprueba con la
fuente o medición externa. El valor del resistor ILIM montado está pendiente
de identificación y no se deduce de la fotografía.

## Secuencia de validación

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

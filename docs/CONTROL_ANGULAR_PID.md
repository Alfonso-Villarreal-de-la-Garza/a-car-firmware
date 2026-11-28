# Prueba angular independiente por ST-LINK

**Decisión del equipo, 27 de noviembre de 2026:** probar el control angular
aparte, exclusivamente con comandos USB ST-LINK. No integrarlo todavía al
mando Xbox, al ESP32 ni a la GUI. El panel y transporte angular añadidos en
la revisión anterior fueron retirados; el arreglo del parpadeo PID permanece.
Las imágenes anteriores no se cargaron al carrito.

El perfil de prueba es `heading-bench` (`4DRV8874_HEADING_BENCH`). Mientras
está cargado, el manejo Xbox queda deshabilitado: no inicializa el UART del
ESP32 ni procesa sus comandos. Para volver al manejo, cargar el firmware
anterior. La imagen de respaldo al 100 % permanece en
`build/backups/working_100pct_pair_20261127.json`.

## Comandos

Puerto virtual del USB ST-LINK, 230400 baudios, 8N1. Cada comando termina en
salto de línea y recibe `ack OK` o `ack ERROR`.

| Comando | Efecto |
| --- | --- |
| `ANGLE STATUS` | Reporta estado y mediciones; no mueve motores. |
| `IMU CAL` | Solicita calibración con el conjunto inmóvil y horizontal. |
| `IMU STATUS` | Permite comprobar calibración y fallos. |
| `ANGLE ZERO` | Fija explícitamente el origen angular/posición, solo detenido. |
| `ANGLE PID 1.5 0 0.15` | Ajusta ganancias angulares provisionales, solo detenido. |
| `ANGLE START 15` | Corrige y mantiene el objetivo de +15° del marco existente. |
| `ANGLE HB` | Renueva la supervisión USB; enviar cada 100 ms durante la prueba. |
| `ANGLE STOP` o `STOP` | Detiene y borra el estado acumulado del controlador. |

El objetivo permitido es de −180° a 180°. **Solicitar 0° no pone el ángulo
actual en cero:** regresa al origen ya fijado. Positivo es antihorario, hacia
la izquierda. La referencia se calcula con encoders y giroscopio BMI088;
no es un rumbo magnético. El botón Reset de vista de la GUI no define este
origen de prueba.

## Herramienta de prueba

`tools/heading_bench.py` comprueba la identidad del firmware antes de habilitar
movimiento, mantiene el heartbeat y envía STOP al terminar o ante un error.
Requiere Python y PySerial. Elegir el COM real del ST-LINK; COM8 es un ejemplo.

```
python tools/heading_bench.py --port COM8 --status --duration 3
python tools/heading_bench.py --port COM8 --target 15 --duration 8
python tools/heading_bench.py --port COM8 --target 0 --duration 8
```

Calibrar primero y ejecutar `ANGLE ZERO` en la orientación inicial elegida.
La herramienta no calibra ni pone en cero automáticamente. La opción
`--zero` solo se usa cuando se desea fijar explícitamente otro origen.
`--kp`, `--ki` y `--kd` permiten configurar ganancias antes de iniciar.
Se guardan registro serial, CSV y resumen en `captures/heading_bench/`.
Antes de cada ejecución con movimiento, la herramienta envía STOP y espera
al menos 650 ms de reposo con telemetría. Esto limpia un error transitorio del
puerto virtual sin recuperar fallos latentes de motor ni redefinir el cero.
El modo `--status` sigue siendo exclusivamente de lectura.

Comenzar con un objetivo pequeño y medir el giro con una referencia física
sobre el piso. Girar solo las ruedas con el chasis levantado sirve para
comprobar sentidos, pero no valida orientación. El montaje IMU debe ser firme;
con la placa suelta, la calibración y los resultados siguen siendo provisionales.

## Control y protecciones

El PID angular se ejecuta cada 10 ms. Su error es la diferencia de ángulos
envuelta a ±π. La integral incluye el periodo de muestreo y la derivada usa la
velocidad del giroscopio. La salida es velocidad angular; los PID existentes
de cada rueda reciben referencias opuestas para girar sobre el centro.

Valores iniciales: Kp 1.5, Ki 0, Kd 0.15. Rangos: Kp 0.001–10, Ki/Kd 0–3,
con radianes y segundos. Se limita el giro a 0.6 rad/s y la aceleración a
1.2 rad/s². Entra en mantenimiento dentro de ±0.5° y vuelve a corregir al
superar 1°. Las ganancias permanecen en Kp 1.5, Ki 0 y Kd 0.15.
La integral tiene anti-windup y se pausa con el actuador deshabilitado.

Se conservan geometría de 68 mm de llanta, 200 mm de vía y 1132.1 cuentas por
vuelta provisionales. Solo este banco comienza los PID de rueda con Kp 0.002,
Ki 0.003 y Kd 0; los valores del manejo manual no se modifican. PWM máximo de
prueba: 25 %, referencia máxima: 45 revoluciones por minuto.

Sin heartbeat durante 300 ms, sensores válidos, progreso o alimentación
correcta de drivers, el movimiento se detiene. Cada ejecución está además
limitada a 20 s aunque el host siga enviando heartbeat. Una inversión requiere
salidas apagadas y 500 ms de reposo válido antes de cambiar fases. Los fallos
latentes del supervisor no se borran por STOP; la recuperación es explícita.

Se reportan tiempo, objetivo, giro, error, velocidad angular, integral,
ganancias, estado y fallos mediante líneas `angle ...`. Este perfil es una
prueba del lazo angular; todavía no ejecuta Pure Pursuit ni usa LiDAR para dirigir.

## Construcción

```
python tools/build_firmware.py --target heading-bench --toolchain-bin RUTA_GNU_ARM --output-dir build/heading-usb/stm32
```

El código compila y cuenta con pruebas de cálculo, comandos, heartbeat,
cambio de sentido y herramienta USB simulada.

## Prueba real del 27 de noviembre

ST-LINK conectó bajo reset a 1000 kHz, con 3.28 V de target. La carga HEX
se verificó y la IMU aceptó 200 muestras sin rechazos ni errores. Se fijó
el cero una vez; las seis ejecuciones siguientes lo conservaron.

| Objetivo | Lectura al finalizar control | Error |
| --- | --- | --- |
| +15° (primera prueba) | 13.071° | +1.929° |
| 0° (primer regreso) | 2.001° | −2.001° |
| +15° (repetición) | 13.001° | +1.999° |
| 0° (repetición) | 2.035° | −2.035° |
| +45° | 42.997° | +2.003° |
| +90° acumulados | 88.003° | +1.997° |

Las seis pruebas entraron en mantenimiento y terminaron sin fallos; el
equipo confirmó visualmente el giro y regreso de la repetición. La lectura
es el ángulo fusionado, sin una medición angular externa independiente.
El error cercano a 2° correspondía a la banda inicial de parada; en esas
pruebas, una vez adquirida, la histéresis permitía mantenerse hasta 3°.

STOP y una captura posterior confirmaron las cuatro velocidades y duty en
cero, con actuadores deshabilitados. Solo se usó ST-LINK.
Las 13 pruebas de la herramienta USB pasaron tras añadir la preparación STOP.
[Resumen y CSV](../Tests/evidence/heading_bench_live_20261127/summary.json).

## Actualización a 0.5°/1° y nueva prueba de 90°

Se cambiaron únicamente las bandas de adquisición y reactivación. El
firmware se compiló, cargó y verificó por ST-LINK. Se conservan las ganancias,
límites, heartbeat y paradas. La imagen anterior de 2° está respaldada en
`build/backups/heading-bench-2deg-20261127/`.

Tras la recarga, un integrante alineó el carrito con el cero físico anterior.
La IMU aceptó 200 muestras sin rechazos ni errores y se fijó el nuevo cero
de sesión. La orden de +90°, limitada a 15 s, terminó con lectura fusionada
de **89.506°**, error **0.494°**, salida angular cero y ningún fallo.
Entró una vez en mantenimiento y no volvió a activarse antes de STOP.
Una captura posterior confirmó salidas deshabilitadas y las cuatro RPM/duty
en cero. El umbral de reactivación a más de 1° se verificó con pruebas de
límites; no se aplicó una perturbación física en esta prueba.

Pasaron las suites enfocadas del PID angular y navegación fusionada, incluidas
adquisición a 0.49°, corrección a 0.51°, mantenimiento a 0.8°/1° y reactivación
a 1.01°. La simulación angular terminó en 0.41° y la regresión de un metro
conservó 0.995 m en 13.15 s. Estas simulaciones y la lectura fusionada no
sustituyen la medición angular externa.
[Evidencia de la banda nueva](../Tests/evidence/heading_half_degree_20261127/summary.json).

El regreso posterior de +90° a 0° conservó el mismo arranque, marco de
navegación, bandas y ganancias; no se envió ZERO ni se recalibró la IMU.
Indicó objetivo adquirido y terminó con lectura de **0.538°**, sin fallos.
Esa lectura final sigue dentro de la histéresis de 1° y por ello
no reactiva la corrección. STOP y la captura posterior confirmaron las
cuatro RPM/duty en cero y los actuadores deshabilitados.
[Datos del regreso](../Tests/evidence/heading_half_degree_return0_20261127/summary.json).

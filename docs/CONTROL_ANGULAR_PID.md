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
1.2 rad/s². Entra en mantenimiento a 2° y vuelve a corregir al superar 3°.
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
El error cercano a 2° corresponde a la banda de parada configurada; una
vez adquirida, la histéresis permite mantenerse hasta 3°.

STOP y una captura posterior confirmaron las cuatro velocidades y duty en
cero, con actuadores deshabilitados. Solo se usó ST-LINK. La posible reducción
de tolerancias a 0.5°/1° se comentó, pero todavía no se aplicó.
Las 13 pruebas de la herramienta USB pasaron tras añadir la preparación STOP.
[Resumen y CSV](../Tests/evidence/heading_bench_live_20261127/summary.json).

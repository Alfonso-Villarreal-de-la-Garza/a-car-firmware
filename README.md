# A-CAR firmware

Firmware de la NUCLEO-H753ZI para cuatro motores GM25-370 con drivers
DRV8874. El objetivo inmediato es regular la velocidad de cada rueda y
conservar una adquisición reproducible por USB.

## Estado

- La práctica inicial usa un solo motor delantero izquierdo con el perfil
  `drv8871-bench`. Su PID, conexiones y prueba están en
  [DRV8871_BENCH.md](acar_control/DRV8871_BENCH.md).
- El usuario comprobó los cuatro pares de encoder con el mismo motor.
- La base de banco muestra cuentas, vueltas y velocidad por USB ST-LINK.
- El panel blanco incluye los cuatro encoders, rumbo, ultrasónico y dos vistas LiDAR.
- Las mediciones reales disponibles en esta base son las de los encoders.
- El archivo de fabricación de referencia es PCB1 del 11 de noviembre de 2026.
- La regulación de velocidad requiere caracterizar y ajustar cada conjunto en banco.
- La base `acar_control` integra los cuatro lazos, PWM, armado y timeout por USB.

## Archivos

| Ruta | Contenido |
|---|---|
| `acar_encoder_bench/` | Firmware de banco de cuatro encoders y compilación PowerShell |
| `acar_encoder_bench/dashboard/` | Panel local y protocolo de telemetría |
| `acar_control/` | Firmware de regulación, protocolo USB y pruebas |
| `hardware/pcb1_2026-11-11/` | Referencia de fabricación y auditoría de conexiones |
| `docs/CONTROL_PLAN.md` | Etapas de puesta en marcha, ajuste y automatización del carro |
| `Core/`, `Drivers/` | Soporte STM32 y proyecto original de adquisición de un motor |

El proyecto CubeIDE original en la raíz corresponde al banco anterior de un
motor. La base A-CAR usa su propio `main.c` y el script de compilación de
`acar_encoder_bench`. Para revisar el mapa final consulta la auditoría de hardware.

## Panel

Desde `acar_encoder_bench/dashboard`, ejecuta
`py -3 -m http.server 8765 --bind 127.0.0.1`.
Abre `http://localhost:8765` en Chrome o Edge y selecciona ST-LINK a
230400 baudios. El modo Demostración permite revisar las vistas con datos
simulados.

## Compilación STM32

En PowerShell ejecuta
`./acar_encoder_bench/build.ps1 -ToolchainBin '<directorio tools/bin de GNU Tools for STM32>'`.
El script produce el ELF y el HEX en `acar_encoder_bench`.
Los binarios se generan localmente. El código y los resultados de validación
se conservan mediante commits.

Las licencias de ST y Arm se incluyen en sus directorios de dependencias.

El firmware de regulación se compila con
`python tools/build_firmware.py --target motor-control --toolchain-bin '<tools/bin>'`.
Su protocolo y secuencia de prueba están en [acar_control/README.md](acar_control/README.md).

La prueba de un solo motor con módulo DRV8871 usa el perfil separado
`drv8871-bench`. Su cableado y puesta en marcha están en
[DRV8871_BENCH.md](acar_control/DRV8871_BENCH.md).

El banco de tres DRV8871 usa `--target drv8871-three`, con PID independiente
para LF, RF y LB y RB deshabilitado. El cableado conserva los pines de PCB1:
[DRV8871_THREE_WIRING.md](acar_control/DRV8871_THREE_WIRING.md).

La distribución de dos delanteros independientes y dos traseros en un
driver compartido usa `--target drv8871-rear-pair`: tres lazos y cuatro
encoders. Consulta [DRV8871_REAR_PAIR.md](acar_control/DRV8871_REAR_PAIR.md).
La prueba con potencia depende de validar el consumo conjunto y la alimentación.

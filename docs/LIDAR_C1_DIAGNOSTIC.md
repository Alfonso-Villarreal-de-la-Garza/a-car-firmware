# Diagnóstico del RPLIDAR C1 en PCB1

El escaneo y la transmisión en vivo se comprobaron después de la consulta
de conexión descrita abajo. La vista física Chrome/COM8 ya mostró puntos
en actualización y completó su sesión de 60 s tras corregir la recepción
UART. Ver [LIDAR_LIVE_USB.md](LIDAR_LIVE_USB.md). El STM32 quedó en diagnóstico,
motores bloqueados y escaneo detenido.

## Estado actual — 26 de noviembre de 2026

**La conexión UART ya respondió correctamente.** `LIDAR CHECK` obtuvo
modelo 65, firmware 1.2, hardware 18 y salud `status=0 error_code=0`.
La transacción recibió 37 bytes, sin errores UART ni desbordamientos;
terminó con `check_ok=1 reason=check_complete stop_sent=1 quiet=1`.
Se ejecutó desde el perfil diagnóstico que bloquea los cuatro motores.
No se transmitió SCAN ni se inició una prueba de giro del rotor.

Después se restauró y verificó el firmware funcional `manual-imu`, HEX
`361109c0e930ff3e4ed657439db5637f90b85b0d64993374a7efd7c5d6bdb8e3`.
Las identidades USB completas confirmaron la fuente `44cc40fe…1a68f`,
estado desarmado, cuatro encoders válidos y cuatro salidas cero. La IMU
sigue presente y adquiriendo, pero su calibración en RAM se borró al recargar.
Repetirla antes de usar el ángulo.

La respuesta acredita comunicación bidireccional y el estado reportado por
el sensor. Siguen pendientes la medida de alimentación, el escaneo,
la distancia/orientación y la integración del flujo en el firmware normal
y la GUI. La etiqueta del respaldo funcional del 25 permanece intacta.
[Evidencia completa](../Tests/evidence/lidar_20261126/summary.json).

## Antecedente — 25 de noviembre de 2026

El perfil `lidar-diagnostic` prepara una prueba local por USB del RPLIDAR C1
conectado al conector `LIDAR` de PCB1. La primera revisión cargada el
25 de noviembre de 2026 permitió consultar el estado de UART4. La revisión
posterior incorpora `LIDAR CHECK` y fue cargada y verificada: la consulta
física terminó con `query_timeout` sin recibir bytes del sensor. En aquella
sesión no quedaron validados comunicación ni escaneo. Estaba pendiente
medir su alimentación entre los pines 1 y 4; la prueba con giro requiere
además confirmar que el rotor esté libre.

## Conexiones y alimentación

La igualdad de redes en `hardware/pcb1_2026-11-11/FlyingProbeTesting.json`
confirma el siguiente mapa del exportado de fabricación:

| Pin de `LIDAR` | Red de PCB1 | Destino | Función respecto al C1 |
|---|---|---|---|
| 1 | `+5V` | Alimentación | VCC |
| 2 | `LIDAR_TX` | CN8-8 / PC11 / UART4_RX, AF8 | TX del sensor hacia RX del STM32 |
| 3 | `LIDAR_RX` | CN8-6 / PC10 / UART4_TX, AF8 | RX del sensor desde TX del STM32 |
| 4 | `GND` | Tierra común | GND |
| 5 | `NET_67` | Sin otro miembro en el exportado | Sin señal de control implementada |

El archivo local de prueba coincide por SHA-256 con el archivo dentro del
ZIP original. Esta evidencia comprueba la conectividad declarada por el
CAD; la continuidad de la placa ensamblada y la orientación del cable se
verifican físicamente. Los nombres TX/RX de estas redes están escritos
desde la perspectiva del sensor.

El manual de la NUCLEO confirma CN8-6 = PC10 y CN8-8 = PC11. La hoja de
datos del STM32H753 confirma UART4 TX/RX en AF8. USART3 PD8/PD9 continúa
atendiendo el USB ST-LINK y USART2 PD5/PD6 el enlace manual.
Fuentes: [ST UM2407, tabla 19](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-board-stmicroelectronics.pdf)
y [ST DS12117, funciones alternativas de PC10/PC11](https://www.st.com/resource/en/datasheet/stm32h753zi.pdf).

El C1 emplea UART TTL de 3.3 V a **460800 baudios, 8N1**, y alimentación
de **4.8–5.2 V**. Su hoja de datos v1.0 indica 230 mA típicos y 260 mA
máximos durante el escaneo a 10 Hz, 800 mA típicos al arrancar y rizado
máximo de 150 mV. Identifica VCC rojo, TX amarillo, RX verde y GND negro.
El motor interno sigue el estado de escaneo; `LIDAR TEST` puede iniciar su
giro. `LIDAR CHECK` consulta identidad y salud y termina con STOP. Estos
valores no son una medición de la alimentación de
esta PCB. Fuente: [hoja de datos oficial del C1, páginas 12–14](https://wiki.slamtec.com/download/attachments/83066883/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf?api=v2&modificationDate=1700531479533&version=1).

## Perfil y secuencia implementados

Se compila con `python tools/build_firmware.py --target lidar-diagnostic`.
Los artefactos se escriben en `build/lidar-diagnostic/`, incluido
`build_info.json`. Este perfil mantiene las salidas de motores del carro
en sueño, rechaza ARM por USB e impide autorización de armado manual. El
arranque envía STOP al LiDAR. Los demás perfiles conservan su selección
normal de compilación.

UART4 recibe por interrupción en un anillo de 8192 bytes atendido por CPU,
sin DMA. La revisión de recepción del 26 drena la FIFO en lotes de hasta
32 bytes por IRQ; conserva errores acumulados y parada por pérdida.
Su prioridad 8 permite que SysTick de control, prioridad 7, y los
enlaces USB/manual, prioridad 6, lo interrumpan. Se cuentan bytes,
desbordamientos del anillo, errores HAL y fallos de rearme.

`LIDAR TEST` ejecuta la siguiente máquina de estados:

1. Comprueba que el carro esté desarmado, sin salidas habilitadas ni
   autorización manual, con muestra de encoders reciente y RPM de cada
   rueda dentro de ±2. Envía STOP y espera 100 ms.
2. Solicita INFO y exige respuesta de 20 bytes cuyo modelo tenga nibble
   superior 4, correspondiente al C1. Solicita HEALTH de tres bytes. Un
   estado 2 termina la prueba; un estado 1 se registra y permite continuar.
3. Solicita SCAN estándar. El plazo de cinco segundos empieza al transmitir
   ese comando e incluye el tiempo de estabilización del rotor.
4. Al finalizar, ante timeout, error UART, descriptor inesperado o STOP del
   usuario, intenta enviar STOP. Espera al menos 100 ms y comprueba 30 ms
   sin recepción; si persisten bytes, limita esta espera a 300 ms.

`LIDAR CHECK` comparte la secuencia STOP → espera de 100 ms → INFO → HEALTH
→ STOP y asentamiento final. Termina con `reason=check_complete` después
de una respuesta de salud admisible, sin transmitir SCAN ni guardar
puntos. Emite `event=test_begin scan_ms=0` porque comparte la máquina de
estados. Una consulta correcta debe registrar INFO, HEALTH y un resultado
con `check_ok=1 reason=check_complete stop_sent=1 quiet=1`; `scan_ok=0` y
cero nodos son esperados para CHECK. Si HEALTH devuelve estado 2, la razón
es `health_error` y `check_ok=0`.

Las consultas INFO/HEALTH y el descriptor de SCAN tienen timeout de un
segundo. Un cambio en contadores UART durante la transacción invalida el
resultado. STOP carece de confirmación del sensor: `stop_sent=1` indica
transmisión local correcta y `quiet=1` indica silencio recibido posterior.

| Operación | Petición UART4 | Descriptor esperado |
|---|---|---|
| INFO | `A5 50` | `A5 5A 14 00 00 00 04` |
| HEALTH | `A5 52` | `A5 5A 03 00 00 00 06` |
| SCAN estándar | `A5 20` | `A5 5A 05 00 00 40 81` |
| STOP | `A5 25` | Sin respuesta |

El C1 admite SCAN estándar con registros de cinco bytes. El parser exige
bits de inicio complementarios, bit constante de ángulo igual a uno y
ángulo menor de 360°. Usa `angle_q6 / 64` grados y `distance_q2 / 4` mm.
Un registro con distancia cero conserva el encuadre pero no aporta un
rango utilizable; calidad cero también es un formato válido. Este formato
no contiene CRC. Fuente: [protocolo oficial S&C v2.8, páginas 12–26](https://wiki.slamtec.com/download/attachments/83066883/LR001_SLAMTEC_rplidar_S%26C%20series_protocol_v2.8_en.pdf?api=v2&modificationDate=1700623760126&version=1).

## Captura por USB

El puerto usado en esta sesión es **COM8 a 230400 baudios**. Debe estar
libre de otras sesiones serie; el panel de Chrome ocupaba el puerto antes
de la consulta registrada. El script conserva DTR y RTS desactivados y no
solicita reset.

Desde la raíz del repositorio, leer el SHA de la compilación correspondiente
a la imagen cargada y consultar el estado local:

```powershell
$expectedSource = (Get-Content -Raw .\build\lidar-diagnostic\build_info.json | ConvertFrom-Json).source_sha256
.\tools\capture_lidar.ps1 -Port COM8 -Command Status -Seconds 3 -ExpectedSource $expectedSource
```

Con la revisión que incorpora CHECK cargada y su identidad USB comprobada,
la siguiente consulta obtiene identidad y salud sin iniciar el rotor:

```powershell
.\tools\capture_lidar.ps1 -Port COM8 -Command Check -Seconds 5 -ExpectedSource $expectedSource
```

Después de confirmar que el rotor pueda girar y que el banco esté listo:

```powershell
.\tools\capture_lidar.ps1 -Port COM8 -Command Test -Seconds 10 -ExpectedSource $expectedSource
.\tools\capture_lidar.ps1 -Port COM8 -Command Dump -Seconds 15 -ExpectedSource $expectedSource
```

La orden `LIDAR STOP` se acepta durante la prueba para cancelarla. Con el
puerto disponible también puede solicitarse mediante:

```powershell
.\tools\capture_lidar.ps1 -Port COM8 -Command Stop -Seconds 2 -ExpectedSource $expectedSource
```

Cada ejecución verifica una identidad reciente de target
`lidar-diagnostic` y el SHA esperado antes de transmitir. `Test` exige
además telemetría desarmada y salidas deshabilitadas. Tanto `Check` como
`Test` envían STOP adicional durante la limpieza si no recibieron un
resultado con `stop_sent=1 quiet=1`.
Guarda `.log`, `.bin` y `.json` bajo `captures/lidar_20261125/`; el `.bin`
contiene bytes del enlace USB, no una captura íntegra del UART del C1.
Después de recompilar/cargar otra revisión hay que usar el SHA de esa
imagen, obtenido de `build_info.json` y comprobado en la identidad USB.

La memoria conserva hasta 720 registros de la primera revolución iniciada
por S=1. El siguiente S=1 cierra esa revolución. DUMP se admite cuando la
prueba termina y existen registros; no inicia otro escaneo. Revisar
`first_complete_revolution=1`, `truncated=0` y las líneas `dump_begin` y
`dump_end` antes de considerar la vuelta completa. Una captura parcial o
truncada se identifica como tal. Los puntos están en el marco del LiDAR;
no incluyen pose del carro ni tiempo individual de adquisición.

`scan_ok=1` exige fin normal, STOP transmitido, silencio posterior, ningún
error UART nuevo, al menos 100 nodos, 100 distancias distintas de cero,
dos inicios de revolución y cero bytes de resincronización. Se informa
también cobertura en 36 sectores de 10°, mínimos/máximos y registros
guardados. Este criterio comprueba recepción básica; la precisión de
distancia, orientación y cobertura útil necesitan comparación física.

## Evidencia y pendientes del 25 de noviembre de 2026

Primera imagen cargada y verificada por ST-LINK, **anterior a CHECK**:

- Target: `lidar-diagnostic`; perfil: `LIDAR_C1_DIAGNOSTIC`.
- SHA-256 de fuentes: `388eced3dd74a0a16d8622d0996dc42b356bc2b415207301f376f75bc9c71adc`.
- SHA-256 de HEX: `70c85a28e4638a0ce27c2c480be32b05530dc1cce53675f83ceb1ec72fce24b8`.
- Parsers y secuencia probados en host; conjunto de 35 pruebas y replay
  aprobado antes de esa carga. Esto no equivale a una prueba del sensor.

Revisión con CHECK cargada y verificada posteriormente, utilizada en la
última consulta física:

- SHA-256 de fuentes: `592c9f5f3e7d59e1fa757b7bec093e005a879194a7ed62e9e121019c3f2ddafe`.
- SHA-256 de HEX: `7ea90bb9eee4a0287dd54805e6bf27b28936485aff5b3bc78009fa2a7935a6a8`.
- Evidencia de carga: `build/lidar_integration_20261125/stm32_check_flash.log`,
  con `Download verified successfully` y reset posterior del MCU.

Los hashes de la primera imagen identifican exclusivamente la evidencia
histórica de STATUS mostrada a continuación.

La captura local `captures/lidar_20261125/lidar_status_20261125_193939_699.log`
contiene `ack OK` y:

```text
lidar event=status ready=1 busy=0 state=0 probe=0 info=0 health=0 rx_bytes=1 overruns=0 errors=1 hal_error_bits=4 rearm_failures=0 rx_level=0 saved=0 report_dropped=0
```

`ready=1` confirma inicialización del UART local. El error acumulado
`hal_error_bits=4` corresponde a framing error según el HAL del proyecto;
su origen todavía no se determinó. El único byte recibido no demuestra
una respuesta válida del C1. `rx_level=0` indica cero bytes pendientes en
el anillo de recepción (`head - tail`); no se midió el nivel eléctrico del
pin RX. La misma captura muestra `control state=0`,
`drivers=0`, y duty/RPM cero en las cuatro ruedas.

### Consulta CHECK física

El 25 de noviembre de 2026 a las 19:46 (UTC−06), la captura
`captures/lidar_20261125/lidar_check_20261125_194649_631.log` y su `.json`
registraron únicamente `LIDAR CHECK`, con la identidad de fuentes `592c…`:

```text
ack OK
lidar event=test_begin probe=1 scan_ms=0 initial_stop_sent=1
lidar event=result probe=1 scan_ok=0 check_ok=0 reason=query_timeout nodes=0 ranges=0 starts=0 complete_revolutions=0 coverage_bins=0 min_q2=0 max_q2=0 sync_bytes=0 rx_bytes=0 overruns=0 errors=0 stop_sent=1 quiet=1 saved=0 truncated=0
```

La consulta agotó la espera de INFO sin recibir bytes durante la
transacción. No llegó respuesta de identidad y la secuencia no avanzó a
HEALTH. CHECK no transmitió SCAN. Los ceros de `errors` y `overruns` son
deltas de esta transacción; no acreditan la recepción de una respuesta
correcta. STOP se transmitió localmente y el receptor permaneció en
silencio; no hubo confirmación del sensor. La identidad mantuvo
`output_enabled=0` y la telemetría final mostró `control state=0`,
`drivers=0`, cuatro duty cero y cuatro RPM cero.

La causa del silencio no está identificada. Se solicitó medir VCC del C1
entre `LIDAR_1` (+5 V) y `LIDAR_4` (GND); el valor medido está pendiente.
La tensión de 3.27 V que informa ST-LINK en la carga corresponde al
objetivo STM32 y no sustituye esa medición de alimentación del LiDAR.

### Revisión independiente de configuración

La inspección de fuentes confirma PC10/PC11 en AF8 para UART4, reloj de
GPIOC y UART4 habilitados, RX con pull-up y formato 460800/8N1. El enlace
manual selecciona D2PCLK1 para el grupo USART234578 antes de inicializar el
LiDAR. No se encontró otra inicialización de PC10/PC11 en este target;
encoders e IMU usan otros pines. El vector UART4, su manejador y el
despacho de callbacks RX/error hacia el driver LiDAR están presentes.

No se identificó una incompatibilidad nominal de pines o niveles: la
interfaz del sensor es TTL de 3.3 V y su VCC es de 5 V. Esta revisión de
código y exportado no mide baud real, señales eléctricas, orientación del
cable, continuidad ni alimentación del sensor, y no establece una causa
para el timeout.

Las lecturas posteriores por ST-LINK, en Hot Plug y sin escribir registros,
confirmaron MODER=2 y AF=8 para ambos pines. UART4 tenía BRR=139 y reloj
nominal de 64 MHz, equivalente a unos 460432 baudios; esto no mide la
frecuencia física del oscilador. Una muestra digital de GPIOC registró
PC10=1 y PC11=0. Es una observación puntual, no una medición analógica ni
una prueba de continuidad. Los registros y la consulta se conservan en
[`Tests/evidence/lidar_20261125`](../Tests/evidence/lidar_20261125/summary.json).

| Comprobación física | Resultado registrado |
|---|---|
| Sensor declarado y conector | Usuario confirmó RPLIDAR C1 en `LIDAR` de PCB1 |
| Identidad de firmware por USB | Revisión CHECK `592c…` confirmada, salidas deshabilitadas |
| Estado de UART4 local | Primera revisión consultada; un error de trama acumulado, sin desbordamientos |
| Alimentación del C1, pines 1–4 | Medición solicitada; pendiente |
| Respuesta INFO del sensor | CHECK terminó en timeout, cero bytes recibidos durante la consulta |
| HEALTH y código del sensor | No ejecutado: falta respuesta INFO |
| Escaneo de cinco segundos | Pendiente de banco con rotor libre |
| Revolución completa y DUMP | Pendiente |
| STOP y silencio tras CHECK | `stop_sent=1 quiet=1`; no acredita recepción ni giro del sensor |
| Distancia/orientación frente a objeto conocido | Pendiente |

Al completar la prueba, añadir fecha, número `probe`, identidad del sensor,
salud, línea `result`, integridad de DUMP, contadores UART antes/después y
telemetría final desarmada, junto con las rutas de evidencia conservadas.
La transferencia de nubes por Wi-Fi y su uso en navegación siguen fuera de
este diagnóstico USB.

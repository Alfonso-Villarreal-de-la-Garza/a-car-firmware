# A-CAR · Respaldo funcional del 25 de noviembre de 2026

Este es el respaldo funcional de referencia elegido por el equipo. Reúne el
firmware instalado, la GUI local que se probó en el carrito, la evidencia y
los pasos para recuperar el conjunto. Los ensayos anteriores se conservan
como antecedentes y no se confunden con la aceptación de esta combinación.

**Etiqueta en los dos repositorios:** `backup-functional-2026-11-25`.
**Rama de trabajo:** `codex/offline-control-wireless`.
Las mejoras siguientes deben partir de este punto sin mover ni sobrescribir
la etiqueta. El inventario verificable está en
[el manifiesto del respaldo](baselines/functional-2026-11-25.json).

## 1. Qué tenemos funcionando

| Componente | Resultado documentado |
|---|---|
| Cuatro motores y encoders | Accionamiento individual y lectura de los cuatro canales comprobados en banco con ruedas levantadas. Sentido de avance por lado identificado. |
| Control de velocidad | PID completo implementado en el STM32, ejecutado nominalmente cada 10 ms. Ganancias manuales actuales provisionales; integral y derivada desactivadas. |
| Xbox | Manejo diferencial, permiso con RB/A, parada B, parada al soltar RB y al perder el mando, y reconexión sin rearme comprobados con versiones anteriores. La convivencia con ESP-NOW v23 queda como siguiente ensayo. |
| Telemetría inalámbrica | ESP32 del carrito v23 → ESP-NOW → receptor ESP32 v2 → USB; 215 mensajes válidos en 45 s, sin saltos de secuencia observados. |
| GUI local | Panel blanco sin scroll, apartados Odometría, Navegación y PID; funciona desde archivos locales sin internet. |
| Lecturas estables | Última posición, giro IMU y velocidad del vehículo visibles hasta cinco segundos, con edad indicada. No se renueva su vencimiento con duplicados. |
| Reset | Probado en la GUI real por COM9: X/Y, los dos indicadores de giro y cuentas/vueltas de las cuatro ruedas quedaron en cero. RPM conservadas. |
| Rutas | Editor para añadir, mover, borrar, ordenar, importar/exportar y guardar/cargar waypoints. X del Xbox está implementada para capturar la posición real; su aceptación física con esta combinación queda pendiente. |
| IMU | BMI088 detectada, adquisición e integración de giro relativo disponibles; calibración provisional de 200 muestras aceptadas. Falta el montaje definitivo y validar la precisión. |

El código funcional de firmware previo a documentar este respaldo es
[`6d9d2de`](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/commit/6d9d2de).
La GUI probada corresponde a
[`cd843dd`](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/commit/cd843dd7354b8fb1af648961f5d59b93363f12cf).
La etiqueta añade la documentación de recuperación; sus fuentes de control
y de presentación conservan ese comportamiento probado.

## 2. Arquitectura del conjunto

```mermaid
flowchart LR
    Xbox["Xbox Series X/S"] -->|Bluetooth| CarESP["ESP32 del carrito · v23"]
    CarESP -->|"UART2 · órdenes supervisadas"| STM["NUCLEO-H753ZI · manual-imu"]
    STM -->|"UART2 · estado y mediciones"| CarESP
    Enc["4 encoders"] --> STM
    IMU["Bosch BMI088"] --> STM
    STM -->|"PWM y dirección"| Drivers["4 DRV8874 · PCB1"]
    Drivers --> Motors["4 motores GM25-370"]
    CarESP -->|"ESP-NOW · canal 6"| Receiver["ESP32 extra · receptor v2"]
    Receiver -->|"USB · 230400 baudios"| GUI["Chrome/Edge · localhost:8766"]
```

El STM32 calcula el control y adquiere sensores. El ESP32 del carrito
atiende el Xbox y publica observaciones. El extra reconstruye los mensajes
y los entrega por USB. Node sirve la página en la computadora; el navegador
lee el puerto mediante Web Serial. No intervienen un router, el dominio
ni un servidor en internet. En este perfil el ESP32 del carrito no crea
el punto de acceso A-CAR ni sirve HTTP.

La GUI y el receptor no envían comandos de movimiento. Los límites,
permisos y tiempos de parada pertenecen a los microcontroladores.

## 3. Versiones que deben recuperarse juntas

| Destino | Perfil/versión | Identificación |
|---|---|---|
| NUCLEO-H753ZI / STM32H753ZIT6 | `manual-imu`, identidad `4DRV8874_MANUAL_IMU` | Fuente `44cc40fe…1a68f`; HEX `361109c0…db8e3` |
| ESP32 de PCB1 | Emisor Xbox + ESP-NOW v23, flash 8 MB | MAC `8c:8c:29:b2:a0:e8`; aplicación `7207cfff…bc3ff` |
| ESP32 extra | Receptor ESP-NOW USB v2, flash 4 MB | MAC `08:d1:f9:a3:95:98`; aplicación `507e9678…c3d4e1` |
| GUI local | Código `cd843dd` más documentación | 144 pruebas Node y 15 comprobaciones headless aprobadas |

El manifiesto contiene hashes SHA-256 completos de imágenes y regiones.
Los puertos COM son asignaciones de Windows: COM9 identificó al receptor
durante la prueba; el número puede cambiar al reconectar. COM8 fue el
ST-LINK de la NUCLEO en sesiones anteriores.

Herramientas usadas: Bluepad32 4.1.0 / ESP-IDF 4.4.7 para el emisor;
Arduino-ESP32 3.3.8 / ESP-IDF 5.5.4 para el receptor; esptool 5.6.0 y
STM32CubeProgrammer 2.23.0 para las cargas registradas. La GUI se verificó
con Node 24. Los scripts de compilación conservan sus opciones de placa.

## 4. Hardware y cableado de referencia

PCB1 es el diseño de fabricación del 11 de noviembre de 2026. Se verificó
la igualdad de redes del archivo `FlyingProbeTesting.json` del Gerber.
La tabla completa y el ZIP original están en
[la auditoría de PCB1](../hardware/pcb1_2026-11-11/pinout_audit.md).

| Rueda | PWM TIM1 | Dirección PH | nFAULT | Encoder A | Encoder B | Contador |
|---|---|---|---|---|---|---|
| LF, delantera izquierda | PE9 / CN10-4 | PG14 / CN10-12 | PD7 / CN9-2 | PC6 / CN7-1 | PC7 / CN7-11 | TIM8 |
| RF, delantera derecha | PE11 / CN10-6 | PG12 / CN10-2 | PD3 / CN9-10 | PB4 / CN7-19 | PB5 / CN7-13 | TIM3 |
| LB, trasera izquierda | PE13 / CN10-10 | PF3 / CN7-20 | PE4 / CN9-16 | PD12 / CN10-21 | PD13 / CN10-19 | TIM4 |
| RB, trasera derecha | PE14 / CN10-8 | PD14 / CN7-16 | PE5 / CN9-18 | PB10 / CN10-32 | PD11 / CN10-23 | LPTIM2 |

- `nSLEEP` común: PE0 / CN10-33. LED1: PG2 / CN8-14. LED2: ESP32 GPIO27.
- Conector de cada motor: 1 OUT1, 2 GND, 3 encoder A, 4 encoder B,
  5 +3.3 V, 6 OUT2.
- USART2: STM32 PD5/TX (CN9-6) → ESP32 GPIO16/RX; ESP32 GPIO17/TX →
  STM32 PD6/RX (CN9-4), 115200 baudios, 8N1.
- Diagnóstico ST-LINK: USART3 PD8/PD9 a 230400 baudios, 8N1.
- BMI088: I2C1 PB8/PB9. Integra acelerómetro y giroscopio de tres ejes;
  no incorpora magnetómetro.
- LiDAR previsto: RPLIDAR C1. Conector: 1 +5 V, 2 TX del sensor →
  PC11/RX UART4, 3 RX del sensor ← PC10/TX UART4, 4 GND; pad 5 sin
  control implementado. La comunicación/escaneo aún no está validada.

La pila alimenta la PCB y esta suministra 5 V a la NUCLEO. **JP2 permanece
en EXT** con esta alimentación externa: ya se comprobó encendido de
NUCLEO y encoders sin USB. ST-LINK puede conectarse para diagnóstico.
El receptor extra funciona únicamente con su USB, todos sus pines libres
y EN habilitado; durante la operación no tiene cables a la PCB.

VM pertenece a la alimentación de potencia del driver, nunca a 3V3 del
STM32. El incidente anterior de alimentación inversa ocurrió con VM
conectado por error a 3V3; ese cableado se retiró. Conectar/desconectar
periféricos y puentes se hace sin alimentación.

## 5. Medición, geometría y odometría

La conversión vigente es **1132.1 cuentas efectivas por vuelta del eje de
salida**: se contaron 11 321 cuentas en diez vueltas manuales. Este valor
ya incluye el modo de conteo utilizado; no se multiplica otra vez por
cuatro. Los 341.2 PPR del anuncio no se usaron como sustituto de esa
calibración porque su definición y la reducción del conjunto no quedaron
confirmadas. La misma conversión se conserva provisionalmente en las cuatro
ruedas; falta calibrar cada conjunto de forma independiente.

```text
vueltas = cuentas_acumuladas / 1132.1
RPM = signo × diferencia_cuentas × 60 / (1132.1 × intervalo_real_s)
```

Se manejan desbordamientos del contador de 16 bits; el salto ambiguo de
media escala se rechaza. El signo de avance confirmado es −1 para LF/LB
y +1 para RF/RB; PH de avance es 1 a la izquierda y 0 a la derecha.

El equipo aportó diámetro exterior de llanta **68 mm** y separación
izquierda/derecha **200 mm**. La pose P1 se obtiene de odometría diferencial
de ruedas. El ángulo mostrado como **Giro IMU** procede del giroscopio
calibrado y es relativo, con giro horario positivo. Ambos apartados de
la GUI muestran ese mismo ángulo. La posición X/Y, el mapa y las rutas
siguen usando P1; todavía no se fusiona la IMU en la estimación de posición.

La calibración provisional más reciente documentada aceptó 200 muestras,
cero rechazos y sesgos X/Y/Z de 78/170/102 miligrados por segundo.
Esto permitió publicar ángulo válido; no establece precisión absoluta.
Se pierde al cortar alimentación o reprogramar el STM32. La IMU debe
quedar rígidamente montada antes de la calibración y ensayos finales.

## 6. Control de RPM y mando Xbox

Cuatro lazos independientes se ejecutan nominalmente cada **10 ms**, con
intervalo real medido por DWT. TIM1 genera PWM a **20 kHz**. El controlador
incluye proporcional, integral con tiempo, derivada de la medición filtrada,
feedforward, rampa de referencia, saturación y antiwindup condicional.
Si integrar agravaría la saturación, se congela esa acumulación. STOP o
referencia cero reinician el estado; las ganancias no crecen solas.

| Parámetro manual actual | Valor provisional |
|---|---|
| Kp | 0.001 |
| Ki / Kd | 0 / 0; las estructuras integral y derivativa están implementadas |
| Feedforward | 0.003 |
| Rampa de referencia | 200 RPM/s |
| Filtro de derivada | 0.03 s |
| Modo normal | Hasta ±80 RPM; duty máximo 25 % |
| Modo alto con Y | Hasta ±264 RPM; duty máximo 80 % |

El porcentaje es un **límite de salida**, no un PWM fijo. La consigna
máxima no garantiza alcanzar esa velocidad. El paso del límite alto de
100 a 80 % fue solicitado tras un paro; la causa de aquel paro no quedó
aislada. Los valores de corriente de IMODE/IPROPI necesitan comprobarse
y la adquisición ADC de corriente sigue pendiente. El PID y la guardia
de progreso no sustituyen una medición de corriente.

| Acción del Xbox | Comportamiento |
|---|---|
| Palanca izquierda | Avance/reversa y mezcla diferencial de giro |
| RB mantenido + pulsar A, palanca centrada | Solicitar autorización |
| Soltar RB o pulsar B | Detener y volver al modo normal |
| Pulsar Y estando autorizado | Alternar normal/alto una vez por pulsación |
| Pulsar X | Capturar la posición actual P1; no mueve un cursor ni activa seguimiento |
| Apagar/perder el mando | Se retira permiso; reconectar no rearma |
| B mantenido 1 s, palanca centrada y RB/A/Y sueltos | Solicitar recuperación explícita; sigue desarmado y exige fallos despejados/reposo |

X exige pose de hasta **150 ms en el ESP32**; la GUI agrega su condición
de captura vigente de **500 ms**. Los eventos llevan secuencia e historial
acotado para evitar duplicados. Armado e inversión requieren 500 ms de
realimentación válida en reposo, bajo 10 RPM. El lease manual STM32 es
300 ms y el timeout genérico de comando 500 ms; son plazos de software,
no una medición del tiempo mecánico de frenado.

Fuentes: [configuración manual](../acar_control/manual_config.h),
[controlador](../acar_control/speed_controller.c),
[supervisor](../acar_control/motor_supervisor.c),
[lógica Xbox](../esp32/manual_drive/ManualDriveLogic.h).

## 7. Telemetría, GUI y Reset

El protocolo ESP-NOW `ACN1` usa canal 6, sesiones, secuencias, CRC de
datagrama y de instantánea y reconstrucción acotada. Un mensaje JSON
completo se publica por línea USB a 230400 baudios. La cadencia programada
es 5 Hz. Con v23 se observaron 215 mensajes válidos en 45 s, media de
208.9 ms entre recepciones y máximo de 249.8 ms; es separación en el host,
no latencia RF medida. El ensayo se realizó con Xbox apagado.

La corrección v23 confirmó la cancelación de la búsqueda Bluetooth clásica
sin retirar BLE. Frente a v22, el máximo observado del callback bajó de
1743 a 30 ms y desaparecieron las pausas de hasta 4.23 s en esa ventana.
No se extrapola esta ventana a conducción o duración indefinida.

La GUI contiene:

- **Odometría:** carrito completo, posición X/Y, velocidad estimada y giro IMU.
- **Navegación:** cuatro encoders, barras con 330 RPM = 100 %, cuentas,
  vueltas, estados A/B, errores, IMU, editor de waypoints y dos vistas LiDAR.
- **PID:** ganancias, referencia, referencia con rampa, velocidad medida,
  error y salida por rueda. Error = referencia − medición.
- **Menú ⋮:** acciones secundarias y diagnóstico. Los paneles de sensores
  todavía sin datos permanecen vacíos; no representan mediciones simuladas.

La posición, giro IMU y velocidad del vehículo conservan la última lectura
válida hasta cinco segundos, con edad visible, y después se borran.
La vigencia interna de pose/IMU y la captura X conservan sus 500 ms;
las ruedas actuales tienen su plazo propio de un segundo en ESP-NOW.
Un dato retenido sirve para observar, sin conferir permiso de movimiento.

**Reset** fija referencias locales de la sesión para X/Y, giro y
cuentas/vueltas. Usa lecturas válidas mostradas de menos de cinco segundos,
IMU calibrada y pares coherentes de rueda/control del mismo arranque,
fuente y geometría. Exige que las ruedas todavía estén mostradas.
Conserva datos originales, rutas/JSON, RPM, PID y vencimientos; pausa
Grabar X. Después de Reset, reactivar Grabar X si se desea seguir capturando.
No reinicia las placas ni recalibra el giroscopio.

La prueba real pasó de X=0.05 m, Y=0.46 m y giro=+173.6° a X=0.00 m,
Y=0.00 m y giro=0°; las cuatro cuentas/vueltas quedaron en cero.
Una deriva posterior pequeña puede aparecer porque la IMU sigue midiendo;
Reset no congela el sensor. Ver
[registro antes/después](../Tests/evidence/gui_reset_20261125/live_reset.json)
y [captura real](../Tests/evidence/gui_reset_20261125/live_reset.jpg).

Las rutas se guardan en el almacenamiento de ese navegador/origen.
Exportar JSON permite llevarlas a otra computadora o perfil de navegador;
no se incluyen automáticamente en Git ni en este respaldo de código.
Pure Pursuit no se ejecuta todavía. Más detalle en
[la documentación de la GUI](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/backup-functional-2026-11-25/docs/FUNCTIONAL_BASELINE_2026-11-25.md).

## 8. Arrancar el sistema conservando esta versión

1. Con el Xbox apagado, alimentar el carrito desde la pila, con JP2 en EXT.
   Mantener el conjunto quieto si se va a calibrar. El extra se conecta solo
   por USB a la computadora, sin cables a la PCB.
2. Desde la raíz del proyecto ejecutar `./tools/start_telemetry_offline.ps1`,
   o desde `telemetry_hub` ejecutar `node tools/offline-server.mjs`.
   Requiere Node ya instalado; no requiere `npm install` ni internet.
3. Abrir `http://127.0.0.1:8766` en Chrome/Edge, pulsar **Conectar** y
   seleccionar el receptor, COM9 durante la prueba. Ningún monitor serie
   debe tener abierto ese puerto.
4. Confirmar ESP-NOW · USB y lecturas coherentes. Si la IMU aparece sin
   calibrar tras apagar el carro, repetir su calibración con el conjunto
   inmóvil mediante el procedimiento de diagnóstico del STM32.
5. Con el conjunto quieto, pulsar **Reset** para elegir el origen visual.
   Guardar/exportar las rutas que se quieran conservar.

La apertura local no cambia la conexión Wi-Fi de la computadora. El dominio
`hub.kimi3d.com` conserva una versión anterior; esta etiqueta identifica la
GUI local actual y no implica una publicación nueva en el dominio.

## 9. Recuperar el respaldo

Se conserva la misma etiqueta en
[firmware](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/tree/backup-functional-2026-11-25)
y [GUI](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/tree/backup-functional-2026-11-25).
Para conservar trabajo posterior, clonar en un directorio nuevo o crear una
rama a partir de la etiqueta; no hacer un reset destructivo del workspace.

El paquete ZIP del respaldo contiene fuentes de ambos repositorios,
imágenes verificadas del STM32/emisor/receptor, manifiestos de compilación,
el auxiliar `boot_app0.bin`, hashes y esta guía. Los binarios se restauran
como conjunto; no elegir el perfil temporal `lidar-diagnostic` ni los
bancos históricos DRV8871. Verificar SHA-256 antes de una carga.

| ESP32, ambos perfiles | Dirección flash |
|---|---|
| Bootloader propio de cada destino | `0x1000` |
| Particiones propias de cada destino | `0x8000` |
| `boot_app0.bin` verificado | `0xe000` |
| Aplicación propia de cada destino | `0x10000` |

Las cuatro regiones dejan intacta la NVS `0x9000–0xdfff`. No usar
`erase_flash` ni una imagen merged de flash completa para esta recuperación:
se perderían los datos de emparejamiento del equipo. El respaldo público
no contiene un volcado NVS, claves Bluetooth ni `NetworkCredentials.h`.
Si una placa nueva no tiene el emparejamiento, habrá que emparejar el mando.

Para el STM32, usar STM32CubeProgrammer/ST-LINK y el archivo HEX
`manual-imu.hex`, cuya dirección está incorporada en el HEX. Para el ESP32
de PCB1, apagar primero ambas placas y colocar el puente de programación con el procesador del extra
deshabilitado mediante EN→su propio GND, mantener BOOT de PCB1 durante
RESET y cargar sus cuatro regiones. Después de verificar la carga,
apagar ambas placas antes de retirar el puente y todos los cables del extra para volver a usarlo como
receptor. El receptor se programa separado, con su propio BOOT/RESET.
Estos son pasos de recuperación futura; documentarlos no reprograma nada.

Para recompilar desde las fuentes, consultar los scripts
`tools/build_firmware.py --target manual-imu`,
`esp32/manual_drive/build.ps1 -Transport espnow` y
`esp32/espnow_receiver/build.ps1`. Requieren los toolchains/SDK instalados.
Una compilación nueva se vuelve a identificar y verificar; las imágenes
del paquete permiten restaurar los bytes exactos del respaldo sin recompilar.

## 10. Evidencia e historial del trabajo

| Hito | Evidencia conservada | Alcance |
|---|---|---|
| Calibración de diez vueltas | Conversión 1132.1 en configuración y reportes | Calibración manual heredada; no tacómetro independiente |
| Práctica PID inicial, LF/DRV8871 | [Reporte y datos Practice4_2](../Reports/Practice4_2/README.md) | Primer lazo cerrado, gráficas, código, compilación y guion; no equivale al ajuste de cuatro motores PCB1 |
| PCB1 final | [Gerber y auditoría](../hardware/pcb1_2026-11-11/pinout_audit.md) | Conectividad declarada por redes del exportado |
| Mando y paradas, 21 de noviembre | [Resumen manual](../Tests/evidence/manual_drive_20261121/session_summary.json) | Pruebas físicas con ruedas levantadas y firmware anterior |
| Cuatro motores, 22 de noviembre | [Pulsos individuales](../Tests/evidence/motor_checks_20261122/summary.json) | 25 % de salida, ganancias P/I/D cero; accionamiento y encoder |
| Recuperación de LB | [Encoder LB](../Tests/evidence/lb_encoder_20261122/summary.json) | Respondió en ambos sentidos tras reinicio/reinserción; causa del contacto no aislada |
| IMU y firmware normal | [Resumen IMU](../Tests/evidence/imu_20261125/summary.json) | Adquisición, restauración `manual-imu` y calibraciones provisionales |
| LiDAR C1 | [Diagnóstico](LIDAR_C1_DIAGNOSTIC.md) | INFO terminó por timeout sin bytes; no se envió SCAN |
| ESP-NOW v23/receptor v2 | [Resumen y registros](../Tests/evidence/espnow_20261125/summary.json) | Continuidad en reposo sin Xbox conectado |
| Reset y GUI actual | [Prueba real](../Tests/evidence/gui_reset_20261125/live_reset.json), [QA sintético](../Tests/evidence/gui_reset_20261125/results.json) | Cero local real; regresiones de edad, integridad y nueve combinaciones de vista/resolución |
| CI GUI | [144 pruebas y sintaxis](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/actions/runs/45758452790) | Código probado `cd843dd` |
| CI firmware | [37 suites portables y ocho perfiles ARM](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware/actions/runs/45751449778) | Verificación software, no ensayo adicional de conducción |

La comprobación del verificador de carga pasó además 17 pruebas.
Los archivos `results.json` distinguen pruebas sintéticas de capturas reales.
El ZIP se comprueba tras construirse, contrastando hashes y contenido.

## 11. Siguiente trabajo, partiendo de este respaldo

1. Probar reconexión Xbox, RB/A/B, X y Y al 80 % mientras ESP-NOW mantiene
   telemetría; conservar registros y empezar con ruedas levantadas.
2. Fijar la IMU; calibrar y medir giro/retorno/deriva con referencias conocidas.
3. Calibrar cada encoder y la geometría efectiva; medir recorridos y giros
   en el piso para evaluar la odometría y el deslizamiento.
4. Ajustar el PID por rueda con registro de referencia, medición, error y
   salida. Medir corriente y verificar componentes/límites de los drivers.
5. Investigar los cuatro incrementos de `rx_bad` observados en el registro
   UART y repetir un ensayo inalámbrico más largo.
6. Corregir y comprobar alimentación/cableado del RPLIDAR C1; después
   validar comunicación, escaneo y mapa. Integrar el ultrasónico frontal.
7. Validar captura/exportación de rutas y luego implementar Pure Pursuit,
   con reglas de detención y pruebas separadas antes de navegación autónoma.

Este respaldo permite regresar a la combinación funcional conocida mientras
esas integraciones avanzan por separado.

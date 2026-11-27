# RPLIDAR C1: escaneo y visualización local por USB

## Estado verificado — 26 de noviembre de 2026

**La vista física en Chrome/COM8 quedó comprobada.** La GUI mostró 154 puntos
en la primera observación y 161 en otra posterior, con secuencia creciente
`3014072990:2:1` → `3014072990:2:121`, radio visible de 4 m y recepción menor
de un segundo según el observador. La sesión terminó automáticamente con
«Escaneo terminado · última lectura retenida 5 s»; después se borraron los
puntos según el plazo previsto. Se conserva la captura real y el registro
DOM en `Tests/evidence/lidar_gui_20261126/`.

El STM32 conserva el perfil diagnóstico, con motores bloqueados y escaneo
detenido. Para repetir, pulsar Escanear 60 s con el rotor libre; para
conducir, restaurar primero el firmware normal. Durante este ensayo la GUI
reportó «Falla de lectura de la IMU»; su causa aún no se determinó y debe
revisarse antes de integrar navegación con ambos sensores.

## Alcance de esta etapa

El C1 se conecta a UART4 de PCB1: TX del sensor a PC11, RX a PC10,
alimentación de 5 V y GND. El sensor usa 460800 baudios; el enlace
ST-LINK hacia la GUI usa **230400 baudios**. Son dos enlaces distintos.

Esta prueba usa la NUCLEO por USB directamente. El perfil
`lidar-diagnostic` mantiene bloqueadas las cuatro salidas del carrito,
rechaza ARM y no permite manejo Xbox. El receptor ESP-NOW y el firmware
del ESP32 conservan su versión; el transporte inalámbrico de nubes LiDAR
queda para una integración posterior.

La etiqueta `backup-functional-2026-11-25` permanece intacta. Los cambios
de esta prueba están aislados en `codex/lidar-live-usb` en ambos repositorios.
El HEX funcional original `manual-imu` sigue siendo el punto de retorno.

## Operación en la GUI

1. Fijar el LiDAR y dejar el rotor libre. El carrito permanece quieto.
2. Cargar el perfil diagnóstico correspondiente a esta revisión y verificar
   su identidad por USB. El arranque transmite STOP al LiDAR.
3. Iniciar la GUI local con `./tools/start_telemetry_offline.ps1` o con
   `node tools/offline-server.mjs` desde `telemetry_hub`.
4. Abrir `http://127.0.0.1:8766` en Chrome/Edge, pulsar Conectar y elegir
   **el ST-LINK de la NUCLEO**, observado como COM8. Cerrar primero otros
   monitores o scripts que ocupen ese puerto.
5. En Navegación, usar el botón de escaneo de 60 segundos del panel LiDAR.
   El botón requiere identidad diagnóstica reciente, salidas bloqueadas y
   estado desarmado. No se habilita en Wi-Fi ni en el receptor ESP-NOW.
6. La nube muestra los retornos de la última revolución completa recibida.
   Detener permite finalizar antes. El STM32 termina automáticamente la
   sesión a los 60 segundos, aunque se cierre el navegador.

Las únicas órdenes añadidas a la GUI son `LIDAR LIVE` y `LIDAR STOP`.
No arman motores ni cambian ganancias. Una prueba de cinco segundos sigue
disponible con `LIDAR TEST`; `LIDAR CHECK` consulta INFO/HEALTH sin SCAN.

## Qué representan los puntos

Cada revolución se reduce a **180 sectores de 2°**, conservando la menor
distancia no nula de cada sector. El centro angular del sector es la
posición dibujada. La actualización se limita a cinco nubes por segundo
para dejar margen al resto de la telemetría. Los ceros indican sectores
sin retorno utilizable y no se dibujan como obstáculos a distancia cero.

La vista está expresada en el marco del LiDAR. Su cero angular todavía
no establece la parte delantera del carrito: falta medir el montaje y su
orientación. No se acumulan escaneos como un mapa global, no hay SLAM y
no se fusionan estos puntos con X/Y. El editor de rutas conserva su marco
y sus datos. La última nube válida se conserva hasta cinco segundos con
edad indicada y después se borra; no se presenta una repetición como una
medición nueva.

## Formato de transmisión

```text
@L1,boot_id,probe,scan_seq,time_ms,part,3,start_bin,60,HEX*CCCC
```

- Una nube se transmite en tres partes, `part=0,1,2`, con `start_bin=0,60,120`.
- `HEX` contiene 60 enteros sin signo de 16 bits, cuatro dígitos hexadecimales
  por distancia. La unidad es un cuarto de milímetro; `distance_mm=q2/4`.
- `CCCC` es CRC-16/CCITT-FALSE: inicio `0xffff`, polinomio `0x1021`, calculado
  sobre el texto entre `@` y `*`. Protege la transmisión al navegador;
  el registro estándar original del C1 no tiene ese CRC.
- Las partes comparten arranque, sesión de prueba, secuencia y tiempo.
  La GUI publica únicamente conjuntos completos y coherentes, con memoria
  y plazo de reconstrucción acotados. Un conjunto incompleto no se dibuja.
- El firmware conserva inmutable una nube mientras envía sus partes y
  descarta conjuntos completos antes de mezclar revoluciones. El parser
  y la preparación de texto se ejecutan fuera de las interrupciones UART.

Una línea ocupa menos de 330 bytes, dentro del límite serie de la GUI.
El máximo del flujo LiDAR es aproximadamente 4.7 kB/s; el enlace 230400/8N1
admite 23.04 kB/s de carga. El presupuesto incluye margen para encoders,
IMU, identidad, estado manual y diagnósticos. Esta estimación no sustituye
los contadores y tiempos registrados durante la prueba real.

## Evidencia del primer escaneo físico

El 26 de noviembre, el ensayo acotado de cinco segundos terminó con:

| Comprobación | Resultado |
|---|---|
| Registros de medición recibidos | 14 315 |
| Distancias no nulas | 11 852 |
| Revoluciones completas observadas | 29 |
| Cobertura acumulada | 36 de 36 sectores de 10° |
| Errores UART / desbordamientos / bytes de resincronización | 0 / 0 / 0 |
| Resultado | `scan_ok=1`, STOP enviado y silencio posterior |
| Vuelta guardada | 424 puntos, completa y sin truncar |
| Motores del carrito | Desarmados, cuatro salidas cero |

La vuelta guardada tiene 334 distancias no nulas, entre 149.5 y 10 514 mm.
Son retornos del sensor; no se compararon con una distancia patrón.
Los archivos están en `Tests/evidence/lidar_scan_20261126/` y distinguen el
ensayo inicial, la transmisión en vivo, la evidencia de GUI y las pruebas
sintéticas. La recepción básica no acredita aún precisión, orientación,
comportamiento con el vehículo en marcha ni alimentación bajo toda carga.

## Verificación del flujo en vivo

La prueba real posterior de diez segundos recibió 102 partes L1,
**34 nubes completas**, sin CRC incorrectos, duplicados ni conjuntos
incompletos. Contenían de 162 a 178 sectores con retorno; los intervalos
entre nubes fueron de 200 a 299 ms, con media de 229.3 ms. El analizador
independiente y el parser real de JavaScript aceptaron el mismo flujo.
El escaneo recibió 39 573 registros originales y 79 vueltas completas;
no hubo errores UART ni desbordamientos. STOP fue aceptado y seguido de
silencio. `scan_ok=0 reason=user_stop` es esperado al detener voluntariamente
esta prueba antes del límite de 60 segundos.

La revisión ARM del perfil diagnóstico está identificada por fuente
`cfcb37460f466041ef6eb9f91c7dbdd95a2140a4ecbe686e7c44294ba79b098a`,
HEX `f7bc54818d646e0e11b16a0cfe8f70c35ea862c6cf6ac59e6512ebbb5349e666`.
Pasaron 37 suites portables, reproducción de registros y 17 pruebas del
verificador de carga; la GUI pasó 154 pruebas y comprobación de sintaxis.
La evidencia está en `live_stream_analysis.json`, `gui_wire_compatibility.json`
y `host_tests.json` dentro de la carpeta del ensayo.

La revisión de navegador aprobó 18 comprobaciones headless, incluidas las
nueve combinaciones de vista/resolución sin scroll, comandos limitados,
ensamblado, CRC, vencimiento y desconexión. La reproducción de los primeros
tres fragmentos USB reales mostró 164 puntos sin recodificarlos. Es una
prueba de compatibilidad y render, separada de la vista física posterior.

## Corrección de recepción y repetición física

El primer intento de Chrome produjo nubes y luego terminó con
`uart_rx_error`. STATUS registró un error hardware ORE (`hal_error_bits=8`),
cero desbordamientos del anillo y 29 nubes preparadas. La FIFO ya estaba
habilitada; `HAL_UART_Receive_IT` de un byte seleccionaba la ruta individual
y rearmaba la recepción tras cada byte.

La revisión usa recepción RXFNE continua y drena como máximo 32 bytes por
IRQ. Conserva UART4 en prioridad 8, SysTick en 7 y USB/manual en 6.
Cualquier PE/FE/NE/ORE mantiene el contador y detiene la transacción; no se
acepta una pérdida como un escaneo correcto. La recuperación de foreground
descarta datos sospechosos y permite enviar STOP. No se añadió DMA.

La revisión cargada es fuente
`2f6fe4f549258f4e24658a0992aa2e31a65f41230835e8de3fda73b7120f37a0`,
HEX `ff7a316ed1e7fae25d33f6989e9da02ebf1d5b77b4975502049f8b8eb441f2c8`.
Pasaron 38 suites portables, replay, 17 pruebas preflight y compilación ARM.
La captura real de 30 s recibió 141 967 registros originales y 128 nubes
completas, sin CRC inválidos, partes incompletas, errores UART o pérdidas de
anillo. STOP y silencio posterior fueron confirmados. Se observaron lotes
de hasta 16 bytes por IRQ. Después se completó la prueba Chrome de 60 s
indicada arriba. Son ventanas de banco; no acreditan operación indefinida
ni conducción simultánea.

## Regresar al manejo normal

Detener primero el escaneo y restaurar el HEX `manual-imu` del respaldo,
SHA-256 `361109c0e930ff3e4ed657439db5637f90b85b0d64993374a7efd7c5d6bdb8e3`.
Confirmar después la identidad y las salidas desarmadas antes de probar el
mando. Cualquier recarga del STM32 borra su calibración IMU en RAM: repetirla
con el montaje quieto antes de usar el ángulo. La nube LiDAR por USB requiere
el perfil diagnóstico; el perfil normal todavía no publica este flujo.

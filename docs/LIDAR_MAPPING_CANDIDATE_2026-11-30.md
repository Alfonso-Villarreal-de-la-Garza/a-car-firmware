# LiDAR con encoders e IMU — candidato del 30 de noviembre de 2026

## Estado y propósito

Este trabajo prepara un perfil separado, `autonomous-lidar`, para adquirir el
RPLIDAR C1 junto con la posición calculada por encoders e IMU. El perfil de
conducción `autonomous-imu` r3 y los binarios ESP32 35 / receptor 5 permanecen
como respaldo. Preparar o compilar este candidato no acredita una carga ni una
prueba física; esos resultados necesitan sus propios recibos.

El candidato inicial ya se cargó y verificó por ST-LINK. Pasaron 67 suites
portables del firmware y 349 pruebas de la GUI. CHECK reconoció el C1 con salud
normal; el escaneo de diez segundos entregó 108 partes L2 y 36 nubes completas,
sin errores UART, desbordamientos ni mezclas. Las salidas del vehículo
permanecieron en cero. La cadencia de origen fue 4.64 nubes/s, medida con el
reloj del STM32, no como tasa de entrega USB.

En esa primera ejecución la IMU no inició: `HAL_I2C_ERROR_ARLO`, SDA baja y P1
inválida, incluso después de RETRY y un apagado completo comunicado por el
equipo. Por ello todavía no se acepta un mapa móvil ni conducción simultánea.
El fallo ocurre antes de inicializar UART4; no demuestra que el LiDAR sea su
causa. Las capturas originales permanecen locales en
`captures/lidar_mapping_20261130/`. Cualquier recuperación posterior se
documentará por separado.

La revisión de recuperación **r2** también se cargó y verificó. Pasaron 68 suites
portables y la revisión independiente de sus 176 entradas y del HEX. Añade
exclusivamente al perfil nuevo una recuperación I2C de drenador abierto: hasta
nueve pulsos, STOP, liberación de ambas líneas y restauración de AF4. Solo corre
en inicio o RETRY explícito; no se ejecuta periódicamente ni altera motores.
Conserva los errores históricos y solo permite un reintento condicionado a la
primera lectura con ARLO/SDA baja. El éxito del bus no sustituye verificar los
identificadores y configurar el BMI088.

En la prueba física r2, SDA siguió baja: `bus=0`, `attempts=1`, `successes=0`,
`failures=1`, sin lecturas ni escrituras de sensor. Se solicitó separar
temporalmente el LiDAR y reinsertar la IMU, con todo apagado antes de manipular
conectores. El mapa sigue bloqueado hasta recuperar P1 válido. Las cuatro
salidas, RPM y fallos de motores permanecieron en cero; el enlace registró cero
errores UART y cero fallos de rearme en esa captura.

El límite del helper es **56 retardos solicitados de un milisegundo**, no 56 ms
de tiempo real. Este HAL añade un tick a `HAL_Delay(1)`; el campo diagnóstico
`stretch_ms=3` identifica tres esperas solicitadas, no una certificación de
estiramiento físico de exactamente tres milisegundos.

La GUI también mostró físicamente la nube: hasta **174/180 sectores**, con la
secuencia avanzando de 4 a 47. STOP fue confirmado antes de liberar COM8. Es
evidencia de visualización en reposo; no acredita mapeo móvil ni precisión.

La captura completa de esa GUI aclaró que, antes de r2, el BMI088 ya respondía
con IDs 30/15 y muestras válidas, pero sin calibración. Después del fallo de
arranque r2, un RETRY explícito posterior sí liberó el bus: dos intentos
acumulados, un éxito y un fallo. CAL completó 200 muestras sin rechazos, con
sesgo y rumbo válidos, y P1 volvió a ser válida. Estos resultados no eliminan
el fallo inicial ni garantizan todos los arranques en frío. Los datos originales
se conservan en las capturas r2 y en la exportación local de la GUI.

La integración inalámbrica posterior tiene su documento propio:
[LiDAR ESP-NOW](LIDAR_ESPNOW_IMPLEMENTATION_2026-11-30.md). Describe los binarios
candidatos 36/6 y distingue las pruebas de software de la aceptación física.

La primera integración transporta las nubes por **USB ST-LINK**, observado como
COM8, a 230400 baudios. **COM10 es el receptor ESP-NOW**: su firmware actual no
transporta nubes LiDAR. No se añade LiDAR al JSON core ni se modifica la agenda
de radio que acaba de probarse.

## Perfiles y responsabilidades

| Perfil | LiDAR | Posición | Accionamiento |
| --- | --- | --- | --- |
| `autonomous-imu` r3 guardado | No incluido | Encoders e IMU | Conducción ya ensayada; respaldo de retorno |
| `lidar-diagnostic` | Escaneo USB L1 | Diagnóstico existente | Las cuatro salidas permanecen bloqueadas; rechaza armado |
| `autonomous-lidar` candidato | Escaneo USB L2 con tiempo de vuelta | Encoders e IMU | Conserva la lógica de conducción; su convivencia con el sensor necesita validación física |

La capacidad del sensor y el bloqueo diagnóstico se separan mediante macros
distintas. Habilitar UART4 no debe convertir el perfil nuevo en diagnóstico ni
retirar accidentalmente el bloqueo del perfil `lidar-diagnostic`. No se ajustan
ganancias, tolerancias de ángulo, referencias de velocidad ni autorizaciones
del mando para conseguir esta integración.

## Conexión y recepción

El conector LiDAR de PCB1 usa +5 V, GND, TX del C1 hacia **PC11 / UART4_RX** y RX
del C1 desde **PC10 / UART4_TX**. UART4 usa 460800 baudios, 8N1. El quinto pin no
tiene control de motor implementado; SCAN y STOP son órdenes del protocolo del
propio sensor.

La recepción conserva el anillo de 8192 bytes, el máximo de 32 bytes drenados
por interrupción y UART4 en prioridad 5. Con LiDAR habilitado, las secciones
compartidas usan un techo BASEPRI de prioridad 6, dejando entrar UART4 durante
el cálculo de control y la preparación de telemetría. Su ISR solo atiende su
anillo y sus contadores.

Un error PE, FE, NE u ORE, una pérdida del anillo o un fallo de recepción
invalida la transacción y lleva a STOP. No se aceptan datos dañados para
mantener aparentemente activo el escaneo. La política ya se ensayó con motores
bloqueados; ejecutarla junto al control exige volver a medir tiempos de ciclo,
errores y pérdidas. La compilación no sustituye esa medición.

## Nube y tiempo de adquisición

Cada nube conserva 180 sectores de 2 grados y la menor distancia no nula por
sector. Se publica como máximo una nube cada 200 ms, en tres partes de 60
sectores. El conjunto queda inmutable cuando comienza su transmisión; una
vuelta posterior no sustituye solo una de sus partes.

El formato nuevo es:

```text
@L2,boot_id,probe,scan_seq,time_ms,duration_ms,part,3,start_bin,60,HEX*CCCC
```

- `time_ms` es el punto medio entre los comienzos observados de dos vueltas
  consecutivas. La nube corresponde a la vuelta ya terminada.
- `duration_ms`, entre 1 y 1000, conserva la separación observada de esos
  comienzos. Inicio y fin se reconstruyen con aritmética modular de 32 bits.
- Las tres partes comparten arranque, sesión, secuencia, tiempo y duración.
  Una mezcla, un CRC incorrecto o una parte faltante no produce una nube.
- `HEX` contiene distancias de 16 bits en cuartos de milímetro. Un cero
  representa ausencia de retorno utilizable, no un obstáculo a distancia cero.
- `CCCC` usa CRC-16/CCITT-FALSE sobre el texto entre `@` y `*`.

Este CRC protege el tramo STM32–GUI. El formato estándar de nodos del C1 no
incluye ese CRC; su validez se comprueba con las reglas del protocolo y los
contadores de recepción disponibles.

Los límites temporales son observaciones del parser en el STM32. **No son
marcas de hardware de cada rayo** y no permiten corregir el movimiento de cada
punto dentro de una vuelta. La edad de una publicación pendiente se controla
por separado del tiempo medio de adquisición.

Para evitar presentar bytes acumulados como una vuelta recién adquirida, L2
invalida la vuelta abierta si el procesamiento se separa más de 20 ms o el
anillo tiene más de 512 bytes pendientes. Descarta los límites de vuelta del
lote sospechoso, drena esa acumulación y espera un comienzo válido posterior.
Una resincronización de nodos también invalida la vuelta temporal abierta.
`lidar event=timing_status` expone el contador de invalidaciones y el estado de
bloqueo. Estas medidas limitan la incertidumbre de procesamiento; no convierten
las marcas observadas en tiempos individuales de adquisición física.

El diagnóstico conserva el formato L1 anterior y su tiempo al cierre de la
vuelta. Seguir interpretando L1 permite repetir los ensayos estáticos guardados;
no lo convierte en una medición móvil con tiempo por punto.

## Cómo se incorpora una vuelta al mapa

La GUI conserva una historia acotada de P1 y busca posiciones que encierren el
inicio, el centro y el fin de la vuelta L2. La asociación exige la misma fuente,
arranque, referencia de posición y geometría del vehículo. Interpola X/Y y el
ángulo por el recorrido angular más corto; no extrapola una posición antigua.

Una nube puede esperar brevemente a una posición posterior necesaria para
cerrar el intervalo. Solo queda pendiente la nube más reciente; reemplazarla o
repetir una parte no renueva la edad original. Desconectar, cambiar de fuente o
reiniciar la referencia invalida la historia y las asociaciones anteriores.

Para comenzar se rechazan vueltas con más de **30 mm de traslación acumulada o
3 grados de giro acumulado** durante el intervalo observado, incluyendo las
poses intermedias. Además se exige una estimación de deformación de
como máximo **50 mm**, considerando la distancia de los retornos y el montaje:
traslación respecto al centro de la vuelta más
`2 × (rango + desplazamiento del montaje) × sin(giro respecto al centro / 2)`.
Así un giro pequeño a gran distancia puede rechazarse aunque no llegue a
3 grados. Estos límites restringen la deformación del escaneo rígido; no son
una garantía de precisión física. No compensan deslizamiento, deriva ni
movimiento durante cada rayo. Si la GUI rechaza una vuelta por movimiento, hay
que enseñar más despacio o detenerse para acumularla; no ampliar la vigencia de
datos viejos.

La posición y orientación del LiDAR respecto al centro del carrito siguen
siendo necesarias. Fijar físicamente el sensor no proporciona por sí solo ese
desplazamiento y ángulo. Los valores provisionales deben identificarse como
tales antes de atribuir un error al estimador.

## Qué sigue siendo independiente

- **Construcción del mapa:** acumula evidencia libre/ocupada usando la posición
  por encoders e IMU. No elimina sus errores mediante cierre de lazo.
- **Localización en mapa fijo:** compara nubes nuevas con una cuadrícula
  congelada. Conserva sus comprobaciones de geometría, ambigüedad, coherencia y
  edad; no necesita suponer que el carrito está en el origen del archivo.
- **Navegación autónoma:** sigue usando encoders e IMU. Este candidato no envía
  correcciones de posición LiDAR al STM32 ni a Pure Pursuit.

Por ello este avance no se presenta como SLAM, evitación de obstáculos o
localización global físicamente validada. La vista blanca, el zoom, guardar y
cargar mapas, los waypoints y sus referencias existentes se conservan.

## Secuencia de aceptación

1. Verificar la identidad y el hash del binario nuevo. Mantener el Xbox apagado,
   las salidas desarmadas y el rotor fijado y libre antes de solicitar SCAN.
2. Comprobar INFO y HEALTH; después realizar un escaneo estático acotado.
   Registrar partes completas, CRC, secuencias, errores UART, nivel del anillo,
   tiempos de control y salidas en cero. Verificar STOP y silencio posterior.
3. Calibrar la IMU con el montaje quieto. Registrar el montaje del LiDAR.
4. Desplazar lentamente el conjunto una distancia marcada, primero con motores
   deshabilitados. Comprobar la asociación L2/P1, las vueltas aceptadas y las
   rechazadas por movimiento. Guardar datos crudos y marcas externas.
5. Crear y guardar un mapa, mover el sensor a varias posiciones conocidas y
   comprobar localización sobre el mapa cargado. La resolución de 10 cm o el
   residuo del ajuste no equivalen a precisión física.
6. Solo después ensayar control y escaneo simultáneos, verificando que no
   empeoren la recepción, los plazos de control ni las protecciones.

Los ensayos de protocolo y simulación deben identificarse aparte de estas
mediciones físicas. La recta larga al 80 por ciento permanece pendiente.

## Transporte inalámbrico pendiente

El canal STM32–ESP32 de 115200 baudios ya comparte ACK, estado manual, ruedas,
posición, IMU, misión y ruta. Añadir tres líneas L2 sin agenda explícita puede
retrasar esa información. Su integración futura requiere reservar presupuesto
en ese UART y una familia LiDAR independiente por ESP-NOW, inicialmente con
frecuencia reducida y almacenamiento acotado.

Debe conservar prioridad de ACK/core, identidad, secuencia, CRC y edad real.
Una nube pendiente puede sustituirse completa, pero no mezclarse ni
rejuvenecerse. La recepción con el Xbox conectado debe medirse de nuevo antes
de considerar funcional el LiDAR inalámbrico.

# Plan de control y automatización de A-CAR

## Objetivo inmediato

Controlar las RPM de LF, RF, LB y RB con cuatro lazos independientes
en el STM32. El ESP32 y el navegador serán supervisores de comandos y
telemetría. El tiempo del lazo pertenece al STM32.

## Respaldo y siguiente prioridad actuales — 25 de noviembre de 2026

La referencia vigente es [el respaldo funcional](RESPALDO_FUNCIONAL_2026-11-25.md),
etiquetado `backup-functional-2026-11-25` en ambos repositorios. El STM32
usa `manual-imu` (fuente `44cc40fe…1a68f`); el ESP32 del carrito usa
ESP-NOW v23 y el extra receptor USB v2. La GUI local pasó 144 pruebas y
15 comprobaciones headless, y Reset se verificó físicamente por COM9.
La prioridad es probar Xbox, X y Y al 80 % simultáneamente con ESP-NOW;
después fijar/calibrar IMU, validar odometría en piso y ajustar cada PID.
El escaneo LiDAR, el ultrasónico y Pure Pursuit siguen pendientes.

## Histórico de IMU y Wi-Fi v16/v17 — anterior al respaldo actual

El STM32 `manual-imu` nuevo ya está cargado y verificado: fuente
`ae554a12a5f8ee7eb1d8b75e49f0617f2a52712054a06ffd4723457d0612fd02`.
ESP32 v16 incorporó I1 y su carga quedó verificada. v17 añade cero local
de referencias y ya está cargada: hashes verificados en las cuatro
regiones y NVS conservada. El ESP32 clásico ESP32-D0WD-V3 rev. 3.1,
MAC `8c:8c:29:b2:a0:e8`, se identificó en COM9 (antes COM10).
Compilación y preflight: 40 fuentes, diez assets, aplicación SHA-256
`bba028b0946f6f517d2c9ca37c32418ddd977b5cc10e5daee7ea5725971370a8`,
con 111 980 bytes de RAM estática.
[Registro de carga v17](../Tests/evidence/imu_20261125/esp32_v17_flash.log).
La captura posterior de 45 s confirmó `identity` versión 17, AP listo
en `192.168.4.1`, estado desarmado y ausencia de errores.
Pasaron 33 suites portables, 91 pruebas Node, 16 Python y 13 comprobaciones visuales sin scroll
en tres resoluciones; la CI de los siete perfiles STM32 pasó en `99427f4`.
La GUI `2244d93` está publicada en [hub.kimi3d.com](https://hub.kimi3d.com),
con los diez assets verificados.
La validación de I1 por Wi-Fi y la flecha de giro/retorno a cero en el
celular, incluido el botón de cero, siguen pendientes. La IMU no tuvo una base estable:
toda calibración de este ensayo se conserva **provisional**. No se
accionaron motores; se hicieron lecturas y `IMU CAL`.
El ciclo de alimentación borró la calibración en RAM. La repetición de las
18:45, con reposo confirmado por el usuario, completó 200 muestras sin
rechazos (`cal=2`), sesgos X/Y/Z de 118/127/93 miligrados/s, banderas 31 y
ángulo próximo a −0.062°, sin errores ni huecos de muestreo. El STM32 en
COM8 conserva la fuente `ae554a12…d0612fd02`, desarmado y con las cuatro
salidas en cero; la IMU está presente, configurada y con muestras válidas.
La calibración se pierde de nuevo al cortar alimentación. Siguen pendientes
montaje rígido y calibración final.
[Recalibración provisional](../Tests/evidence/imu_20261125/imu_calibrate_20261125_184535_402.log).
[Evidencia IMU y límites](../Tests/evidence/imu_20261125/summary.json).

I1 conserva CRC, edad de fuente, origen y banderas de validez. El STM32
adquiere a 100 Hz y alterna P1/I1 a 10 Hz por flujo: ACK/S1 primero y una
sola trama auxiliar por ranura, hasta 394 bytes frente al presupuesto
de 480. El ESP32 acota la edad mediante ACK conocido con ida y vuelta
máxima de 300 ms, 42 ms de UART y residencia posterior; HTTP suma su
duración completa. La GUI vence IMU a los 500 ms desde la fuente,
independientemente de las ruedas. Un dato válido en origen exige edad
máxima de 30 ms, calibración y banderas correctas; antes de H/HELLO no
hay ángulo I1 válido. Las líneas USB anteriores se conservan. No se
fusiona IMU con P1 ni se ejecuta Pure Pursuit.

En el firmware anterior, una calibración falló con 90 rechazos; la
repetición aceptó 200 muestras. El giro manual llegó a +93.932°, pero
esa captura terminó cerca de +85° antes del retorno. La lectura −2.089°
pertenece a otra captura posterior de cinco segundos; no acredita una
precisión de dos grados ni una medida formal de deriva. Tras la carga
nueva, calibración aceptó 200 muestras sin rechazos, sesgos X/Y/Z de
117/140/94 miligrados/s y último ángulo de −0.162°. Todo sigue provisional
por falta de base estable; esa calibración en RAM se perdió después al
cortar alimentación y se repitió provisionalmente a las 18:45, como se
indica arriba. El siguiente ensayo exige cero/giros conocidos en ambos sentidos, con I1 visible
por Wi-Fi; no se accionarán motores para validar este recorrido.

### Aceptación Wi-Fi previa — v15

La v15 se cargó al ESP32 de PCB1, MAC base `8c:8c:29:b2:a0:e8`, en COM10.
Se verificaron los hashes de cuatro regiones y se observaron los contadores
`wifi_transport` exclusivos de v15. No se capturó la línea inicial `identity`.
Se mantienen máximo 264 RPM y límite de salida del 80 %. SHA-256 de aplicación:
`7a5f6a961a8e24b4224ed6cec186405cc24549e4e2d8d0f6ade620a4e5ccafb9`.
En aquella aceptación, STM32 en COM8 ya coincidía con `c1d5536a…ec22846`
y no se volvió a programar. La actualización IMU posterior lo sustituyó.
En la carga inicial de v13, los 445 registros de control de reposo mantuvieron estado
desarmado, `valid=15`, cero fallos y duty cero; los 686 registros del mando
mantuvieron permiso cero. No hubo crashes ni órdenes de movimiento.
El AP anunció `192.168.4.1` y el usuario confirmó que el celular se une a
A-CAR, abre la GUI local y actualiza cuentas, vueltas y velocidad al girar
una rueda a mano, sin accionar motores. El Xbox no está disponible:
reconexión, `ble_guard`, BLE + Wi-Fi
simultáneos, memoria con el mando y pruebas físicas X/Y siguen pendientes.
[Registro de carga y alcance](../Tests/evidence/wireless_20261125/load_status.json).
No se ejecuta navegación autónoma. Las capturas UART posteriores muestran
4.5–5 instantáneas/s, `bad=0`, sin fallos de motor y duty cero.
La observación de la GUI no acredita todavía el ensayo de diez minutos
ni la carga de dos clientes descritos como criterios de aceptación.

Después de esa confirmación, el usuario reportó que los datos desaparecen
y reaparecen. Se reprodujo una carrera de tiempo en v13: el servidor podía
leer el reloj antes de copiar un snapshot actualizado por el otro núcleo,
produciendo edades sin signo enormes. La v14 cambió a copiar primero y
leer el reloj después. La GUI también conserva su última muestra todavía
vigente ante respuestas inválidas o errores transitorios; los duplicados
no renuevan su caducidad de 1000 ms. Pasaron 30 suites portables, 15 pruebas
del verificador y 68 de GUI, además de la compilación CI de siete perfiles
STM32. Se verificaron cuatro regiones escritas y el arranque de v14.
Con v14, el usuario todavía veía guiones entre actualizaciones en el celular.
No se atribuye toda aquella incidencia a esa carrera.
[Recibos de la corrección](../Tests/evidence/wireless_20261125/freshness_fix_status.json).

En Chromium, con entradas sintéticas constantes a 5 Hz y 100 RPM, escritorio
y móvil tuvieron cero fotogramas observados con guiones y recortes de píxeles
idénticos antes/después. Una pausa de fuente de 1250 ms sí produjo guiones,
como control de detección de caducidad. Las escrituras transitorias del DOM
ocurrieron entre pintados: no demuestran un parpadeo visible ni explican el
reporte físico. El usuario confirmó Safari en iPhone, transporte **HTTP**
y que el banner alterna entre **Sin datos recientes** y el estado del mando.
[Resultados de render](../Tests/evidence/wireless_20261125/render_diagnosis/results.json).

La v15 está cargada y verificada. Su CSP
permite explícitamente WebSocket a la IP de la interfaz y `acar.local`,
sin depender de la interpretación de `'self'` por Safari. Un nuevo request
reinicia el presupuesto de transmisión antes del handshake de IDF y un
envío WebSocket exitoso actualiza LRU. Se conservan los plazos y pools.
Los contadores atómicos por USB separan solicitudes HTTP, aceptación,
rechazo y envíos WebSocket, timeouts y edad de la muestra. El usuario
confirmó transporte WebSocket en Safari y lecturas estables tras recargar.
En un tramo activo de 74.101 s, 38 reportes registraron 345 envíos, cero rechazos,
errores y timeouts; `api=7` y `accepts=3` no aumentaron. Las aceptaciones
son acumulativas, no clientes concurrentes. La edad de origen al formar
el payload fue 206–418 ms; no mide latencia extremo a extremo.
Los últimos 32 s de la captura no añadieron envíos; no se observó si Safari
seguía en primer plano. Ese tramo no se cuenta como continuidad del flujo.
Se acepta inicialmente Wi-Fi sin mando. Faltan el ensayo de diez minutos,
dos clientes, coexistencia con Xbox y X/Y físicos; no se comandaron motores.
[Aceptación inicial de Safari](../Tests/evidence/wireless_20261125/safari_websocket_status.json).

### Histórico de preparación offline — 24 de noviembre

Se optimizó, compiló y probó el software sin acceder a las placas. La
siguiente evidencia conserva ese estado anterior a la carga de v13:

- Los cuatro motores y encoders respondieron individualmente al 25 %, con
  ganancias PID en cero. Esto confirma accionamiento y realimentación,
  pero no ajuste ni seguimiento de velocidad bajo carga.
  [Evidencia por rueda](../Tests/evidence/motor_checks_20261122/summary.json).
- El STM32 nuevo publica una pose válida en reposo con geometría de
  68 mm/200 mm. La carga fue verificada; X y el nuevo modo Y todavía no
  tienen una prueba física de aceptación.
  [Registro de carga](../Tests/evidence/firmware_load_20261124/load_status.json).
- En el ESP32 que entonces tenía instalada v12, `gap_connect` devolvió
  `BTSTACK_MEMORY_ALLOC_FAILED` (86) antes de establecer el enlace Xbox.
  La reserva HCI solicita 3732 bytes contiguos: 3724 de estructura y 8 de
  seguimiento. El fallo comprobado es de asignación de memoria; el mensaje
  posterior `Unknown GAP connection type: 0` aparece al limpiar el intento.
  [Diagnóstico v12](../Tests/evidence/xbox_reconnect_20261124/v12_status.json).
- La candidata v13 ya compila: cambia el perfil de búferes Wi-Fi, elimina
  una copia intermedia de telemetría y añade diagnóstico/recuperación
  acotada del fallo 86. Pasaron 29 suites portables, 15 pruebas Python,
  63 pruebas de GUI y la reproducción con datos guardados. Al cerrar esa
  preparación no se había cargado; el 25 de noviembre se verificó su
  arranque, sin probar todavía Xbox ni movimiento.
  [Recibos offline del 24 de noviembre](../Tests/evidence/offline_optimization_20261124/summary.json).
  El archivo `paused_state.json` del diagnóstico anterior conserva el estado
  histórico de la pausa; no describe esta compilación posterior.

La prioridad es recuperar **Xbox y telemetría simultáneos**, comprobar X/Y
y después calibrar y cerrar los cuatro lazos. La interfaz dibujada no
equivale a un sensor integrado ni a una función autónoma validada.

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

Estos son criterios propuestos de aceptación, no resultados ya obtenidos.
Cada etapa registra su versión y conserva la evidencia antes de avanzar.

| Etapa | Dependencia y trabajo | Criterio para avanzar |
|---|---|---|
| 1. Xbox + Wi-Fi | v15 con aceptación inicial Wi-Fi en Safari; ampliar continuidad y, con mando disponible, probar AP/STA sin modificar claves durante el ensayo | Conexión Xbox con `ble_guard=1`, sin error 86 ni reinicios; 10 minutos con telemetría y cinco ciclos de desconexión/reconexión. Datos nuevos cada menos de un segundo y ningún rearme automático. Registrar bloques libres compatibles con `malloc`, pila mínima y errores de red. |
| 2. GUI y botones X/Y | Etapa 1; primero pruebas sin permiso de movimiento y después ruedas levantadas | El panel conserva las cuatro ruedas, PID y sensores sin scroll en escritorio. X genera un evento por pulsación, mantenerlo no repite y solo graba con origen compatible y **Grabar X** activo. Rechaza datos vencidos; reiniciar STM32 o hacer ZERO cambia el origen. Reiniciar ESP32 pausa la grabación y no inventa una pose. Y limita referencia a 264 RPM y salida a 0.8; volver al modo normal restaura 80 RPM y su límite de 0.25. Soltar RB, pulsar B o perder el mando deja salidas en cero; reconectar queda desarmado. |
| 3. Calibración y PID por rueda | Encoders, cuatro DRV8874 y conexiones contrastadas con PCB1; medir tensión/corriente y mantener separadas las cuatro ruedas | Repetir diez vueltas en ambos sentidos por rueda, comprobar signos, rollover y canales independientes. Obtener CPR propio, curva duty–RPM y zona muerta. Empezar P y comparar PI/PD con la misma carga; registrar error estacionario, sobreimpulso, establecimiento, saturación y recuperación. No declarar ajuste con ganancias en cero. |
| 4. IMU | STM32 I1 y ESP32 v17 cargados y verificados. Recalibración provisional de 200 muestras completada a las 18:45; se pierde al cortar alimentación. Montaje rígido/calibración final pendientes | IDs correctos y 200 muestras quietas; datos vigentes por Wi-Fi y cero/giro comprobados en GUI. Repetir giros conocidos en ambos sentidos con retorno y medir deriva formal en reposo. Unificar signo antes de fusionar: I1 actual es independiente de P1. |
| 5. Ultrasónico frontal | Confirmar modelo, alimentación, niveles y redes TRIG/ECHO de PCB1 antes de definir su driver | Capturar ECHO con tiempo y espera acotados, sin bloquear el lazo de 10 ms. Comparar al menos tres distancias conocidas dentro del rango del sensor. Mostrar distancia/validez/edad; ausencia de eco, sensor desconectado y dato vencido no se interpretan como camino libre. Definir y probar un umbral frontal de parada. |
| 6. Odometría en el piso | CPR por rueda, etapas 3–5 y geometría; espacio de prueba medido | Repetir recta de 1 m, reversa y giro sobre el eje tres veces; comparar distancia y rumbo con referencias externas. Objetivo inicial propuesto: error de distancia ≤5 % y retorno angular ≤10°. Registrar deslizamiento y ajustar el ancho efectivo si los datos lo justifican. Fallo/tiempo inválido enclava pose inválida hasta ZERO explícito en reposo. |
| 7. Pure Pursuit | Lazos y pose aceptados; ruta y estimador comparten origen; protocolo de transferencia y modo definidos | Validar algoritmo primero con entradas guardadas/simulación y después con ruta recta y curva a baja velocidad. Registrar error lateral, punto adelantado, progreso y llegada. Límites de velocidad/curvatura, parada final, cancelación manual, pérdida de pose y parada frontal comprobados. Cargar una ruta nunca arma motores. |
| 8. LiDAR y navegación ampliada | Confirmar RPLIDAR C1 disponible, potencia/interfaz y transformación del sensor al carro; memoria y ancho de banda presupuestados | Validar un escaneo con ángulo, distancia, calidad y tiempo; trasladarlo a las dos vistas y comparar obstáculos de posición conocida. Separar lectura local de mapa acumulado. Solo después integrar localización/corrección de deriva y obstáculos en el seguidor, con pruebas nuevas. |

En la etapa 3, realizar primero una rueda con referencias bajas dentro del
modo normal y después las cuatro. Un objetivo inicial para comparar ajustes
es error estable ≤máx(5 RPM, 5 % de la referencia), sin oscilación sostenida;
documentar las condiciones y revisar el objetivo si la cuantización o la
carga lo impiden. Las ganancias permanecen **provisionales** hasta medirlas.
Para medir transitorios se necesita un registro con resolución suficiente;
la telemetría actual de aproximadamente 5 Hz permite comparar mesetas,
pero no demuestra el sobreimpulso máximo ni cada ejecución de 10 ms.
Preparar una captura acotada de una rueda a la frecuencia del control,
sin bloquearlo, antes de reportar tiempos o picos con esa precisión.

Los 68 mm de diámetro y 200 mm entre centros son medidas informadas por el
equipo. Falta comprobar diámetro de rodadura bajo carga y ancho cinemático
efectivo: girar un carro de cuatro ruedas puede producir deslizamiento.

El CPR de 1132.1 viene de 11321 cuentas en diez vueltas del motor de banco.
Su uso compartido actual permite comparar pines con ese mismo motor.
Cada motor del vehículo necesita su calibración. Con ese CPR, una cuenta
en 10 ms equivale aproximadamente a 5.3 RPM. La derivada puede amplificar
esa cuantización, por lo que se evaluará su filtro con datos reales.

El modelo del ensayo anterior sirve como punto de partida para simulación.
Su prueba con tensión continua y rueda suspendida no determina las ganancias
de los cuatro lazos con PWM y carga del vehículo.

## Presupuesto de memoria y aceptación de la optimización

La referencia v12 se obtuvo del ELF que produjo la aplicación con SHA-256
`25edb4587b598ccebfca9a54a30c4314fa92485fbe5f8a49b5655e60acd39e51`.
El tamaño de archivo/flash no representa memoria libre para conexiones.

| Concepto comprobado en v12 | Bytes | Alcance |
|---|---:|---|
| `.dram0.data` + `.dram0.bss` | 25 836 + 87 000 = 112 836 | RAM estática del enlace; no incluye las reservas de ejecución |
| Arreglo Bluepad32 `g_devices` | 23 376 | Ya incluido en BSS; no sumar otra vez |
| Búfer BTstack `hci_ringbuffer_storage` | 22 324 | Ya incluido en BSS |
| JSON + líneas + snapshot + conexiones de red | 4096 + 1536 + 896 + 100 = 6628 | Ya incluidos en RAM estática |
| Pilas solicitadas HTTP y publicador | 8192 + 4096 = 12 288 | Reservas en ejecución; faltan TCB y estructuras del SDK |
| Una conexión HCI | 3732 | Solicitud contigua a `malloc`, antes de otras reservas GATT/HID |

La v13 compilada se identifica por SHA-256 de aplicación
`7333c512b2c3c10ced8f768e302b4dcf9e662709d6bab2bba7e6ac3f509cdb04`.
La comparación siguiente procede de los ELF y del recibo de compilación,
no de una medida de heap en la PCB:

| Concepto | v12 | v13 | Cambio |
|---|---:|---:|---:|
| Programa en flash | 1 205 533 B | 1 207 085 B | +1552 B |
| `.dram0.data` | 25 836 B | 25 836 B | 0 |
| `.dram0.bss` | 87 000 B | 85 576 B | −1424 B |
| RAM estática total | 112 836 B | 111 412 B | −1424 B |
| Copia intermedia de tres líneas | 1536 B | 0 B | −1536 B |
| JSON + snapshot + conexiones | 5092 B | 5092 B | 0 |
| Pilas solicitadas HTTP + publicador | 12 288 B | 12 288 B | 0 |

Los 112 bytes adicionales de diagnóstico/recuperación compensan parte de
los 1536 eliminados: el ahorro estático neto es **1424 bytes**. Los grandes
búferes estáticos de Bluepad32 y BTstack permanecen iguales. No se suma
este ahorro otra vez al total ni se interpreta como memoria libre medida.

El perfil Wi-Fi dinámico evita reservar todos los TX al arrancar. En el
núcleo instalado cambia RX estáticos de 8 a 4, TX estáticos de 8 a 0,
TX dinámicos a un máximo de 32 y caché TX de 16 a 4. Esto cambia reservas
de ejecución, por lo que un ELF de tamaño parecido puede mejorar el heap;
el ahorro real y la fragmentación requieren medición, especialmente con
dos clientes y durante reconexiones. No se reduce una pila únicamente por
la cifra de memoria libre: conservar margen sobre su uso máximo medido.

La comparación v12/v13 debe conservar `.data`, `.bss`, tamaños de pila,
configuración Wi-Fi y hashes; en la PCB, medir antes de `gap_connect`, al
conectar Xbox y durante tráfico GUI. Consultar bloque libre máximo y bytes
libres con `MALLOC_CAP_DEFAULT` y `MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL`.
`ESP.getMaxAllocHeap()` consulta solo memoria interna y no demuestra que
un bloque sea compatible con `malloc`. Tener 3732 bytes asignables es una
condición necesaria; no garantiza las reservas posteriores ni sustituye
el ensayo continuo de la etapa 1. No borrar claves para resolver un fallo
de memoria ni ampliar el timeout como sustituto de corregirlo.

La recuperación de descubrimiento de v13 solo responde al error 86.
Espera al menos cinco segundos desde la nueva observación y exige radio
lista, ningún propietario del mando, cero dispositivos pendientes y cero
dispositivos listos. Con `MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL`, pide
al menos 16 384 bytes libres y un bloque de al menos 3732 + 2048 = 5780
bytes. Los 16 KiB y el margen de 2 KiB son **provisionales**. Si falta
memoria espera otros cinco segundos; si alcanza, permite una sola
reanudación del escaneo por cada nuevo fallo de asignación. No fuerza una
conexión ni cancela iniciadores; conserva dispositivos y claves y no arma motores.
El ahorro de ejecución del perfil Wi-Fi y la suficiencia de esos márgenes
todavía necesitan el ensayo físico de Xbox + GUI, incluidas reconexiones.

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
duty cero y PE0 bajo, con rearme explícito. El mando renueva un lease
de 300 ms y el supervisor de motores limita el comando a 500 ms. Son
plazos de firmware: medir la parada completa, incluida la detección BLE.
La GUI actual solo observa telemetría; cerrar el navegador no retira por
sí mismo el permiso del mando. Desconectar/reconectar, recuperar un fallo,
guardar waypoints o reiniciar un procesador nunca concede armado.

Para invertir una rueda, bajar la consigna, llevar el duty a cero y comprobar
que la velocidad y la corriente hayan bajado. Cambiar PH, reiniciar el estado
del regulador y aplicar la rampa nueva. El umbral de velocidad, el tiempo de
espera y el criterio de corriente se determinan en la etapa de driver abierto.
PE0 es común a los cuatro drivers y una falla deshabilita el conjunto.

El firmware no mide todavía corriente de motor mediante IPROPI/ADC.
Antiwindup limita la integral cuando se satura la salida; no es un límite
de corriente ni comprueba el consumo de una rueda bloqueada. El modo Y al
80 % limita duty y referencia, sin garantizar 264 RPM con cualquier carga.

## Registro y control de versiones

Cada ensayo guarda fecha, revisión de placa, commit, rueda, CPR, signos,
tensión real, carga, consigna, RPM, duty y fallas. Se comparan consigna y
velocidad sobre el mismo eje temporal. Las ganancias se guardan por rueda.
Para radio se añaden versión ESP32, resultado de conexión, memoria por
capacidad, edad de datos y pilas mínimas. Para navegación se añaden
identificador de arranque/origen, geometría, recorrido real y error de pose.
Conservar CSV/log original, resumen de resultados y gráfica; una captura
de pantalla aislada no demuestra continuidad ni tiempos de parada.

Los commits conservan código, pinout y parámetros. La integración continua
compila el banco y ejecuta pruebas del regulador. La energización de la placa
y el ajuste de ganancias se realizan con pruebas de banco documentadas.

## Fuentes técnicas

- [TI DRV8874](https://www.ti.com/lit/ds/symlink/drv8874.pdf)
- [MathWorks, control de velocidad de motor](https://www.mathworks.com/help/simscape-electrical/ug/design-dc-motor-pid-control-using-classical-control-theory.html)

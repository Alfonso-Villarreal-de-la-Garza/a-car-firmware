# Mando Xbox: control manual de PCB1

## Circuito completo — 28 de noviembre de 2026

ESP32 **33** y STM32 de circuito completo cargados y verificados. LB se traslada
del último checkpoint al primero, recorre todos en orden, cierra al primero
y recupera su orientación. La prueba física de esta figura sigue pendiente.
El receptor USB v4 se conserva y la memoria de emparejamiento quedó idéntica
durante la carga. [Operación](../../docs/XBOX_CLOSED_CIRCUIT.md) y
[evidencia de carga](../../Tests/evidence/xbox_closed_circuit_20261128/deployment.json).

Firmware separado del receptor de diagnóstico en esp32/xbox_connection.
Usa Bluepad32 4.1.0, ESP32 clásico con flash de 8 MB y LED2 en GPIO27.
La consola USB-serie permanece en 115200 baudios. UART2 usa RX GPIO16
y TX GPIO17 a 115200 baudios, mediante las conexiones de PCB1 al STM32.

## Estado — 25 de noviembre de 2026

La referencia vigente está en
[el respaldo funcional del conjunto](../../docs/RESPALDO_FUNCIONAL_2026-11-25.md),
etiqueta `backup-functional-2026-11-25`. El perfil
`build.ps1 -Transport espnow` compila el emisor **v23** en
`build/esp32-manual-drive-espnow`. Usa canal 6, sin AP ni servidor HTTP,
conservando Xbox y la seguridad de manejo. Está cargado y verificado;
el receptor USB v2 recibió 215 mensajes válidos en 45 s, sin saltos de
secuencia observados y con separación máxima de 249.8 ms. El callback
máximo observado bajó de 1743 ms en v22 a 30 ms en v23 tras confirmar
la cancelación de búsqueda clásica y conservar BLE. El ensayo se hizo
con Xbox apagado; su convivencia con ESP-NOW sigue pendiente.
El receptor está en `esp32/espnow_receiver`; la GUI funciona en localhost
mediante USB y Reset local quedó verificado. El perfil anterior
sigue disponible con `-Transport wifi`. Véase
[el procedimiento de conexión](../../docs/ESP_NOW_USB.md).

### Histórico de Wi-Fi anterior al respaldo ESP-NOW

Antes del cambio a ESP-NOW, v19 se cargó y verificó en sus cuatro regiones, con NVS conservada,
en el ESP32 MAC `8c:8c:29:b2:a0:e8`, COM9. Aplicación SHA-256
`c5b8866fe9ca4d3103d79985332526eb9859b207b532af3116452b30714e2c9e`.
El arranque físico posterior confirmó `identity` 19, AP listo y H/ACK en
estado desarmado, con `rx_bad=0` y sin reinicios anómalos observados.
[Captura de arranque v19](../../Tests/evidence/imu_20261125/v19_boot_20261125_201439_791_esp.log).
Se inició una captura de 120 s para repetir la aceptación de Safari;
su evaluación de estabilidad y cero sigue pendiente. El arranque correcto
no acredita estabilidad de Wi-Fi.

La prueba v19 configura `TCP_NODELAY` en `OpenConnection` antes de instalar
los callbacks acotados. Una opción fallida cuenta el error y continúa
con el transporte anterior; no añade una nueva ruta de rechazo de apertura.
`nodelay_set` cuenta configuraciones correctas de la opción y
`socket_config_errors` cuenta fallos de esa opción o de instalación de
callbacks. Son acumulativos y se leen con atómicos en `GetTransportStats`,
sin consultar la red desde el lazo de manejo. Se imprimen en la línea
`wifi_transport` existente cada dos segundos. La prueba solo queda
acreditada con `nodelay_set` creciente y `socket_config_errors=0`.

El callback de cierre solo ejecuta `lwip_close` si el socket sigue
registrado: la apertura fallida limpia su registro y el SDK cierra el fd.
Esto evita el doble cierre de esa ruta de ESP-IDF 4.4.7; no modifica el SDK.
Se conservan el plazo de 500 ms, publicación de 5 Hz, búfer TCP, límites
de sockets, JSON de 4096 bytes/esquema 1, GUI v18, BLE y motores.
Desactivar Nagle es una prueba de latencia, no una causa confirmada ni
una solución ya validada.

El STM32 volvió al perfil normal `manual-imu`, cargado y verificado, fuente
`44cc40feab5538418e26d9089e6863749b6eb27d1ad264b1e6408c9759d1a68f`,
HEX `361109c0e930ff3e4ed657439db5637f90b85b0d64993374a7efd7c5d6bdb8e3`.
El arranque posterior confirmó estado desarmado y las cuatro mediciones
válidas, sin reinicios anómalos observados. El perfil temporal
`lidar-diagnostic` ya no está cargado. La restauración borró la calibración
provisional anterior de IMU en RAM.

La IMU presentó inicialmente NACK y `fault=2`. `IMU RETRY` recuperó IDs
30/15, configuración y muestras válidas. La calibración de las 20:16
aceptó 201 muestras con cero rechazos, sesgos X/Y/Z de 91/152/111
miligrados/s, cero errores y huecos, `cal=2`, todas las banderas válidas
y ángulo próximo a 0.009°. Es la nueva calibración **provisional**; el
montaje continúa suelto y no se ha validado precisión ni deriva. Los
valores de calibraciones anteriores descritos abajo son históricos.

### Resultado de v18 y recuperación conservada en v19

Con v18, el usuario siguió observando cortes y alternancia WebSocket/HTTP
en Safari en primer plano. La captura registró dos vencimientos con
`errno=11` (`EAGAIN`): solicitudes de 1513 bytes con 1204 y 1127 aceptados
antes del fallo. Después hubo errores 104 (`ECONNRESET`) al enviar 2 u 11
bytes, sin progreso. No hubo reinicio ni assert de ESP32 en esa captura;
`imu_bad=0` y el STM32 permaneció desarmado. Estos bytes son aceptación
local por TCP, no bytes entregados al navegador; el registro no distingue
por sí solo la causa de la presión sobre el envío.
[Captura v18](../../Tests/evidence/imu_20261125/v18_wifi_recovery_20261125_190721_898_esp.log).

La recuperación de v18 mantiene HTTP durante dos segundos de prueba
de WebSocket con datos vigentes y secuencias que avancen. Una conexión
breve conserva el backoff de 1/2/4/8/10 s; vuelve al mínimo después de
diez segundos saludables en WebSocket. La prueba tiene un límite fijo de
cinco segundos, separado de la espera inicial de conexión y del watchdog
de silencio de 1.5 s. Los límites de vigencia de sensores no cambian.
En v18 pasaron las 100 pruebas de GUI, incluidas 32 del transporte.

En v17 se observaron seis nuevos vencimientos del plazo de envío y seis
fallos WebSocket durante una captura de 60 s. Esto identifica la ruta de
cierre, pero no demuestra interferencia, baja señal o suspensión de Safari.
La recuperación del navegador mejora el reintento; no se declara resuelta
la causa de esos envíos. v18 conserva el límite de envío de 500 ms.

El registro serie `wifi_transport` añade `tx_errors`, `last_tx_errno`,
`last_tx_requested_length` y `last_tx_bytes_written`. Los últimos tres
campos describen el último callback de envío fallido y persisten tras un
envío correcto; no representan una respuesta completa. Cero en errno
significa que no hubo un fallo lwIP previo que suministrara uno. Se leen
atómicos independientes; una lectura puede cruzar dos fallos consecutivos.
`tx_errors` conserva su significado de fallo terminal, separado de timeout.

### Histórico de integración IMU y cero local — v16/v17

v16 añadió IMU I1 y su carga quedó verificada. v17 añadió el cero local
de referencias y se cargó entonces, con hashes verificados en las cuatro
regiones y NVS conservada. Se identificó el ESP32 clásico ESP32-D0WD-V3
rev. 3.1, MAC `8c:8c:29:b2:a0:e8`, en COM9 (antes COM10).
Compilación y preflight con 40 fuentes y diez assets.
Aplicación SHA-256
`bba028b0946f6f517d2c9ca37c32418ddd977b5cc10e5daee7ea5725971370a8`,
RAM estática 111 980 bytes. Pasaron 33 suites portables, 91 pruebas Node,
16 Python y 13 comprobaciones visuales sin scroll en tres resoluciones.
La CI de los siete perfiles STM32 pasó en `99427f4`. La GUI `2244d93`
está publicada en [hub.kimi3d.com](https://hub.kimi3d.com), con sus diez
assets verificados.
[Registro de carga v17](../../Tests/evidence/imu_20261125/esp32_v17_flash.log).
La captura posterior de 45 s confirmó `identity` versión 17, AP listo
en `192.168.4.1`, estado desarmado y ausencia de errores.
El STM32 `manual-imu` de esa etapa se cargó y verificó, fuente
`ae554a12a5f8ee7eb1d8b75e49f0617f2a52712054a06ffd4723457d0612fd02`.
Solo hubo lecturas y `IMU CAL`, sin órdenes de movimiento. El usuario
indicó que la IMU no tenía base estable: aquella calibración fue provisional.
Una calibración provisional anterior aceptó 200 muestras sin rechazos,
con sesgos X/Y/Z de 102/158/106 miligrados/s. El ciclo de alimentación
posterior borró la calibración en RAM. En esa captura el STM32 en COM8
tenía la fuente indicada, estaba desarmado y tenía las cuatro salidas en
cero; la IMU estaba presente, configurada y con muestras válidas. La
repetición provisional de las 18:45, con reposo confirmado por el usuario, completó 200 muestras
sin rechazos (`cal=2`), sesgos X/Y/Z de 118/127/93 miligrados/s, banderas 31
y ángulo próximo a −0.062°, sin errores ni huecos de muestreo. Las cargas
posteriores de diagnóstico LiDAR y restauración normal borraron esa
calibración; también se pierde al cortar alimentación.
Faltan montaje rígido, calibración final y aceptación física del giro y
del botón de cero por Wi-Fi en la GUI del ESP32.
[Recalibración provisional](../../Tests/evidence/imu_20261125/imu_calibrate_20261125_184535_402.log).
[Ensayo IMU y límites](../../Tests/evidence/imu_20261125/summary.json).

### IMU I1 incorporada desde v16

La BMI088 se adquiere en el STM32 a 100 Hz. I1 lleva CRC-16/CCITT,
identificadores de arranque/origen, secuencia, tiempo y edad de muestra,
banderas de presencia/configuración/muestra/sesgo/ángulo, calibración,
fallo, ángulo relativo y velocidad angular en miligrados y miligrados/s.
Declarar ángulo válido exige fuente de hasta 30 ms, todas las banderas,
calibración completada y fallo cero. El identificador de arranque nace
con H/HELLO aceptado por el STM32; antes de ese intercambio, I1 mantiene
el ángulo inválido. Las líneas USB anteriores `imu` y `sensor` se conservan.

ACK/S1 se envía primero en las ranuras UART de 50 ms, seguido por una
rueda T1 o diagnóstico D1 y una sola auxiliar. P1 e I1 alternan a 10 Hz
por flujo; el peor caso probado es de 394 bytes dentro del presupuesto
de 480. El ESP32 correlaciona el ACK con un comando enviado conocido:
acepta un anclaje de reloj con ida y vuelta de hasta 300 ms y conserva
ese margen más 42 ms de UART al calcular la cota de edad de la muestra.
Así, una trama antigua en la cola no adquiere frescura al ser leída.

El JSON añade `imu: {wire, age_ms}` o `imu: null`; la edad incorpora la
residencia en el ESP32. La GUI suma la duración completa de la petición
HTTP y usa un vencimiento IMU de 500 ms desde la fuente, independiente
del plazo de un segundo para ruedas. Duplicados no renuevan ese plazo;
reinicios y cambios de origen invalidan la referencia anterior. La
orientación es relativa al giróscopo: no se fusiona con P1 ni constituye
un rumbo absoluto, y no ejecuta Pure Pursuit ni concede permiso de motor.

En un ensayo histórico anterior se aceptaron 200 muestras de calibración sin
rechazos; los sesgos X/Y/Z fueron 117/140/94 miligrados/s y el último
ángulo fue −0.162°. La base no era estable, por lo que el resultado sigue
provisional y se perdió en RAM al cortar alimentación después. Debe
repetirse sobre una base fija; la repetición de las 18:45 sigue siendo
provisional y ya no está vigente tras las recargas posteriores. Quedan
pendientes el giro/cero de la GUI por Wi-Fi y la calibración final; la aceptación de
Safari descrita debajo corresponde únicamente a v15 y a encoders.

### Aceptación Wi-Fi previa — v15

La versión 15 ya se cargó al ESP32 de PCB1, MAC base `8c:8c:29:b2:a0:e8`,
observado en COM10. Se verificaron los hashes de cuatro regiones escritas
y se conservó NVS. Se observaron los contadores `wifi_transport` exclusivos
de v15, sin capturar la línea inicial `identity`. Se mantienen máximo
264 RPM y límite de salida del 80 %. SHA-256 de aplicación:
`7a5f6a961a8e24b4224ed6cec186405cc24549e4e2d8d0f6ade620a4e5ccafb9`.
En esa aceptación, la NUCLEO en COM8 ya coincidía con la fuente
`c1d5536a…ec22846` y no se volvió a programar entonces. La actualización
IMU posterior sí la sustituyó. Los 445 registros de control
de la captura inicial de reposo con v13 mantuvieron estado desarmado, `valid=15`, cero
fallos y las cuatro salidas en cero; los 686 registros del mando
mantuvieron permiso cero. No hubo crashes ni órdenes de movimiento.

El servidor anunció AP en `192.168.4.1`; el usuario confirmó que su celular
se une a A-CAR, abre la GUI local y actualiza cuentas, vueltas y velocidad
al girar una rueda a mano, sin accionar motores. El Xbox no está disponible en este ensayo: reconexión,
supervisión BLE, BLE + Wi-Fi simultáneos, memoria con el mando y X/Y
físicos siguen pendientes.
[Registro de carga y alcance](../../Tests/evidence/wireless_20261125/load_status.json).

El usuario reportó después desapariciones intermitentes de datos. La
v14 cambió a copiar el snapshot protegido antes de leer el
reloj para impedir edades desbordadas por actualizaciones entre núcleos.
La GUI conserva una muestra aún vigente ante un error aislado y la borra
al vencer su plazo original de 1000 ms; no prolonga datos por duplicados.
Pasaron 30 suites portables, 68 pruebas de GUI, 15 pruebas Python y la
compilación CI de siete perfiles STM32. Con v14, el usuario todavía veía
guiones entre actualizaciones en el celular. Las
capturas UART muestran 4.5–5 instantáneas/s, `bad=0`, sin fallos de motor y
duty cero; no se enviaron órdenes de movimiento.
[Corrección de vigencia](../../Tests/evidence/wireless_20261125/freshness_fix_status.json).

Chromium con entradas sintéticas constantes a 5 Hz y 100 RPM no mostró
guiones en los fotogramas observados de escritorio/móvil; los recortes
antes/después fueron idénticos. Pausar la fuente 1250 ms sí produjo guiones.
Las mutaciones síncronas del DOM no prueban que el usuario vea un borrado.
El usuario confirmó Safari en iPhone, transporte **HTTP** y alternancia
del banner entre datos recientes y **Sin datos**. No se declara estabilidad
con Xbox ni aceptación de X/Y: el mando no está disponible.
[Resultados de render](../../Tests/evidence/wireless_20261125/render_diagnosis/results.json).

La v15 usó CSP con WebSocket explícito
a la IP de la interfaz y `acar.local`; presupuesto nuevo para el handshake
en un socket HTTP reutilizado; actualización de LRU tras envíos exitosos.
No se amplían TTL, pools ni plazos. `wifi_transport` informa por USB cada
dos segundos solicitudes HTTP, aceptación/rechazo y envíos WebSocket,
errores, timeouts y edad de muestra. El usuario confirmó WebSocket en
Safari y lecturas estables tras recargar. En el tramo activo observado de
74.101 s hubo 345 envíos y cero rechazos, errores o timeouts; `api=7` y
`accepts=3` quedaron sin cambios. Las aceptaciones son acumulativas y no
representan tres clientes simultáneos. La edad de origen al formar el
payload fue 206–418 ms; no es latencia extremo a extremo.
Esta es aceptación inicial de Wi-Fi sin Xbox. No cubre diez minutos,
dos clientes, coexistencia BLE ni X/Y físicos; no se comandaron motores.
[Aceptación inicial de v15](../../Tests/evidence/wireless_20261125/safari_websocket_status.json).

## Memoria y recuperación introducidas en v13

El diagnóstico físico de la revisión 12 registró `gap_connect_result=86`:
BTstack no pudo asignar 3732 bytes contiguos para la conexión. La revisión
13 se preparó y validó offline el 24 de noviembre y se cargó el día 25;
sigue pendiente su prueba con el mando y tráfico simultáneo de la GUI.
Usa el perfil de búferes dinámicos de Arduino y elimina las tres líneas
intermedias de 512 bytes al generar el JSON. Conserva el búfer JSON de 4096 bytes,
pilas, límites de conexiones y plazos de red.

La recuperación solo se prepara tras el error 86. Espera a que Bluepad32
elimine su registro pendiente, requiere radio lista, ningún propietario ni
dispositivo listo/pendiente, al menos 16 KiB libres y un bloque contiguo de
la asignación más 2 KiB. Estos márgenes son provisionales. Revisa como máximo
cada cinco segundos y solicita una búsqueda por cada fallo nuevo; no cancela
conexiones, borra claves ni arma motores. `resumes` cuenta solicitudes de
búsqueda, no conexiones exitosas. Un intento de conexión nuevo o un mando
listo deja sin efecto la recuperación anterior.

La GUI incrustada corrige los finales de línea USB, exige una pose posterior
al activar Grabar X, conserva la vigencia de navegación independientemente
de las otras ruedas y actualiza la flecha sin reconstruir el mapa completo.
Tras activar Grabar X, espera la siguiente muestra antes de pulsar X.

Antes de programar, ejecutar `tools/verify_esp32_build.py` con la imagen
`boot_app0.bin` del SDK instalado. Verifica hashes actuales, cabeceras,
particiones y rangos de borrado; genera un recibo y no accede a hardware.

## Manejo

- La palanca izquierda controla avance, retroceso y giro diferencial.
- Desde la revisión ESP-NOW v25, mantener RB y después pulsar A solicita
  permiso aunque la palanca izquierda ya esté inclinada. A se puede soltar;
  RB es el único botón que debe permanecer pulsado para conducir.
- Tras la confirmación del STM32 se aplica la posición actual de la palanca
  con la rampa y los límites existentes. Soltar RB exige pulsar A de nuevo
  para reanudar, incluso si se vuelve a mantener RB.
- El permiso requiere la confirmación READY del STM32; conectar el mando
  o reiniciar un procesador nunca arma automáticamente los motores.
- Mantener RB para conducir. Soltarlo o pulsar B cancela el permiso.
- El límite inicial es 80 revoluciones por minuto y una zona central de
  80 unidades sobre los ejes de aproximadamente 512 unidades.
- Con el permiso activo y RB mantenido, cada pulsación de Y alterna entre
  el modo normal (80 revoluciones por minuto y hasta 25 % de PWM) y el modo
  alto al 100 % (330 revoluciones por minuto y hasta 100 % de PWM). Mantener Y
  pulsado no repite el cambio; conectarlo con Y pulsado tampoco lo activa.
- B, soltar RB, una desconexión o perder la supervisión devuelven el modo
  normal. Y no arma los motores. El PID y la rampa siguen activos: 100 %
  es el límite permitido, no una orden de PWM fijo.
- La inversión de sentido y el accionamiento final corresponden al supervisor STM32.

La revisión ESP-NOW v26 y el STM32 actualizado se cargaron y verificaron el
27 de noviembre de 2026, conservando la memoria Bluetooth. La prueba con las
ruedas levantadas alcanzó 100 % de salida en los cuatro motores, sin fallos
registrados, y terminó con referencia y salida en cero. Véanse los
[resultados y límites de la prueba](../../docs/MANUAL_HIGH_MODE_100.md).

La revisión ESP-NOW v25 se compiló y cargó el 27 de noviembre de 2026,
con verificación de escritura y NVS idéntica antes/después. Pasaron cuatro
suites nativas: intención manual, supervisor manual STM32, puerta de autonomía
y UART de autonomía. Primero el STM32 reportó un fallo de respuesta de LB y,
durante doce segundos girando
esa rueda a mano, sus 57 publicaciones oscilaron solo entre las cuentas −1
y 0: A alternó, pero B permaneció en 1. Se conservan las protecciones y se
reinsertó el conector con todas las alimentaciones apagadas. Tras restaurar
alimentación, 47 publicaciones mostraron un recorrido de 2731 cuentas,
los cuatro estados A/B y cero fallos; queda pendiente comprobar la fiabilidad
del contacto.

El usuario confirmó después que mantuvo la palanca inclinada antes de RB+A;
la telemetría confirmó permiso y movimiento sin fallos durante la captura.
Confirmó también parada al soltar RB y las 38 publicaciones posteriores
mostraron duty cero. Sin embargo, se registró además una alerta de driver
LF/RF con referencia de 264 RPM, por lo que la parada física no queda aislada
como efecto exclusivo de RB. En esa captura la alerta quedó enclavada,
con salidas cero. Después se corrigió el despertar de los drivers en STM32:
dos avances cortos en modo alto, con pausa y nuevo arranque, completaron
sin fallos y con 80 % de PWM observado en cada motor. La parada final
dejó todas las salidas en cero. Detalles y alcance:
[diagnóstico del modo alto](../../docs/DRV8874_HIGH_MODE.md).
Véase `Tests/evidence/manual_arm_v25_20261127/validation.json` en la raíz.

El ESP32 transmite referencias, no PWM de motor. La calibración de dirección,
las ganancias provisionales y el límite de duty se aplican en el STM32.
El límite del modo alto se redujo del 100 % al 80 % el 23 de noviembre por
solicitud del equipo. Los firmwares verificados en ambos procesadores ya
incluyen ese límite; su prueba física y la causa del paro anterior siguen pendientes.
El modo máximo usa el bit 3 de las banderas del protocolo M1 y requiere
firmwares compatibles en ambos procesadores; los mensajes normales anteriores siguen
siendo compatibles. La función Y está comprobada por pruebas de software.
Una versión anterior se cargó y verificó el 22 de noviembre de 2026.
El usuario confirmó después giro en ambos modos; la captura detectó
realimentación trasera deficiente. Ese resultado corresponde al firmware
anterior. La carga de v13 del 25 de noviembre solo verifica programación
y arranque; no constituye una nueva prueba física de X/Y.

## Configuración de banco validada

El 21 de noviembre de 2026 se cargaron y verificaron los firmwares de
control manual del ESP32 y de la NUCLEO-H753ZI. El mapa físico de avance
confirmado tiene máscara de dirección 5: LF y LB usan PH=1, RF y RB PH=0.
Los signos de encoder correspondientes son −1, +1, −1, +1.

El STM32 utiliza Kp=0.001, Ki=0 y Kd=0, con feedforward=0.003 y duty máximo
de 25 %. Son parámetros provisionales de banco; la referencia máxima del
mando es 80 revoluciones por minuto. La conversión de 1132.1 cuentas por
vuelta se conserva del banco previo y no constituye una calibración nueva
de cada rueda.

## Supervisión de comunicación

Xbox puede omitir informes HID cuando se mantiene una palanca inmóvil. Por
eso el mando retenido se admite solo cuando BTstack confirma parámetros
BLE con intervalo entre 15 y 30 ms, latencia cero y supervisión no mayor a
500 ms. Un retorno correcto de la solicitud no basta: se exige el evento
HCI de actualización completada, con estado correcto y valores comprobados.
Un temporizador en el hilo Bluetooth confirma además su actividad cada
50 ms; una antigüedad mayor a 200 ms invalida el permiso.

Si la negociación falla después de tres intentos, el control permanece
deshabilitado. Un cambio posterior a parámetros fuera del límite o la
desconexión invalida la supervisión. LED2 conserva su significado de
conexión Bluetooth y puede permanecer fija aunque el control no esté
habilitado por estas comprobaciones.

En la prueba física, el evento HCI confirmó intervalo de 24 unidades
(30 ms), latencia cero y supervisión de 500 ms, con estado correcto y
guard habilitado. Ese valor corresponde a la supervisión BLE; no es una
medición de latencia completa ni del tiempo de detención mecánica.

UART2 utiliza el protocolo compartido AcManualProtocol: sesión de
arranque aleatoria, secuencias, CRC16 y respuestas del STM32. Solo ACK
nuevos y de la sesión correcta renuevan el plazo de 300 ms. Una pérdida
de supervisión, fallo, revocación, reinicio del STM32 o timeout cancela
el permiso y exige otra pulsación de A desde el centro. La consola UART0
no acepta órdenes de movimiento.

## Compilación y pruebas

Ejecutar esp32/manual_drive/build.ps1. Compila en
build/esp32-manual-drive, conserva huge_app y añade shared como
directorio de bibliotecas. El manifiesto registra las huellas de todos los
archivos de firmware y del protocolo compartido, además de los binarios.
La compilación comprueba también que las fuentes no hayan cambiado entre
el inicio y el final.

Los tests portables en tests/manual_drive_logic_test.cpp comprueban los
límites de mezcla, zona central, armado por flanco, prioridad de B,
liberación de RB y rechazo de una autorización tardía tras cancelación.

La compilación ESP32 de 8 MB y las pruebas portables locales C++11 con
Zig, advertencias activadas y tratadas como errores, finalizaron
correctamente.

## Resultados físicos del control manual

Las pruebas se realizaron con el carrito levantado y las ruedas libres.
La evidencia de esta etapa se conserva en
Tests/evidence/manual_drive_20261121.

| Prueba | Resultado |
| --- | --- |
| Enlace ESP32–STM32 | Handshake y respuestas por UART2 comprobados; reposo sin armado automático. |
| Avance | 20 instantáneas activas con respuesta de las cuatro ruedas, pico informado de aproximadamente 79.5 revoluciones por minuto y duty no mayor a 25 %. |
| Reversa | Nueve instantáneas con las cuatro velocidades negativas. |
| Soltar RB | Permiso cancelado y motores detenidos. |
| Pulsar B manteniendo RB | Doce instantáneas con RB y B pulsados, permiso cancelado y salidas en cero. |
| Giro diferencial | Confirmado por el usuario; la ventana de telemetría no cubrió esa maniobra y no se obtuvo una validación cuantitativa del giro. |
| Apagar el mando | Una captura continua de 85 segundos registra desconexión, parada manual y las cuatro salidas y velocidades en cero; el usuario confirmó la parada. |
| Encender de nuevo el mando | Reconexión y guard BLE habilitado, con permiso desactivado, STM32 desarmado y ruedas detenidas. Se requiere otra pulsación de A para conducir. |

La rodadura en el suelo, el comportamiento bajo carga y la alimentación
independiente de los USB siguen pendientes de prueba. Los sensores y la
conducción automática pertenecen a las siguientes etapas.

## Diagnóstico posterior y recuperación explícita

La captura de máxima referencia del 22 de noviembre informó 330 revoluciones
por minuto en las cuatro referencias; LF/RF midieron 328.607/339.208 y
LB/RB −5.3/0, con salida trasera al 100 %. El usuario vio girar las cuatro.
La lectura trasera no demuestra parada mecánica: resultó insuficiente para
regular. LB siguió con B alto tras reinsertar su conector. RB contó al
girarlo a mano después de reiniciar y observar solo por serie. Fuente y
límites: [encoder_feedback_20261122](../../Tests/evidence/encoder_feedback_20261122/summary.json).

Un fallo del supervisor STM32 permanece enclavado aunque se reinicie el
ESP32. La revisión nueva añade recuperación explícita: soltar B una vez
y mantenerlo después un segundo, con palanca centrada, A/RB/Y sueltos y
sin permiso activo. La petición requiere sesión y secuencia nuevas y una
confirmación; un ACK repetido no acredita éxito. El STM32 exige cuatro
sensores válidos y recientes, reposo y fallos de driver inactivos durante
500 milisegundos. Recuperar deja referencias y salidas a cero, modo normal
y permiso desactivado; se necesita RB+A de nuevo. Conserva el diagnóstico
histórico y no ignora una avería vigente. Esta recuperación necesita aún
validación física.

El primer paro al máximo no se capturó antes del reinicio. No se demostró
sobrecorriente, calentamiento ni caída de alimentación. TI documenta una
posible interacción entre recorte ciclo por ciclo, nFAULT y entrada fija
al 100 %, pero faltan los valores reales de IMODE/VREF/RIPROPI y señales.
Es una hipótesis de banco, no una causa confirmada. Fuentes:
[TI DRV8874, secciones 7.3.3.2 y 7.3.4](https://www.ti.com/lit/ds/symlink/drv8874.pdf)
y [auditoría de PCB](../../hardware/pcb1_2026-11-11/pinout_audit.md).

En esa revisión offline se propuso comprobar LB y después los encoders
por serie. Las comprobaciones posteriores por rueda se conservan en
[motor_checks_20261122](../../Tests/evidence/motor_checks_20261122/summary.json):
accionamiento individual al 25 % con ganancias PID en cero. La regulación
bajo carga, la recuperación y la telemetría simultánea siguen pendientes.

## GUI y telemetría inalámbrica

La interfaz blanca conserva Telemetría, PID y conexión USB. El canal
inalámbrico es exclusivamente de lectura: no hay rutas de armado, ajuste
de ganancias ni órdenes de movimiento por HTTP o WebSocket. Xbox y los
supervisores Bluetooth/UART mantienen el permiso de manejo.

**Perfiles al arrancar.** Sin ajustes adicionales, el ESP32 crea la red
protegida A-CAR y sirve http://192.168.4.1/?source=esp32 sin internet.
NetworkCredentials.h es local e ignorado por Git; su contraseña existente
no se cambia. NetworkCredentials.example.h documenta los parámetros.
Opcionalmente se definen ACAR_WIFI_STA_SSID y ACAR_WIFI_STA_PASSWORD para
un router o hotspot de 2.4 GHz. El ESP32 intenta obtener dirección por DHCP
hasta ACAR_WIFI_STA_TIMEOUT_MS (8 segundos por defecto, máximo 15).
Si no la obtiene, inicia el AP protegido de siempre. El perfil se fija al
arrancar: una caída posterior de STA solicita reconexión a la misma red,
sin cambiar a AP durante el manejo. La IP elegida aparece en la consola
y en el diagnóstico; en STA se abre esa IP, no 192.168.4.1.
ACAR_WIFI_SSID, ACAR_WIFI_PASSWORD y ACAR_WIFI_AP_CHANNEL conservan la
configuración del AP. No se copian credenciales reales al repositorio.

El perfil STA es la primera opción propuesta para comprobar estabilidad
con Xbox. Espressif clasifica STA conectado junto con BLE conectado como
soportado y estable; SoftAP con clientes junto con BLE está clasificado
como soportado pero inestable en su tabla de coexistencia ESP32. Ambos
comparten una sola radio. Esto justifica comparar perfiles; no demuestra
la causa de los fallos anteriores ni garantiza el resultado de esta placa.
[Referencia de coexistencia](https://docs.espressif.com/projects/esp-idf/en/v5.0/esp32/api-guides/coexist.html).

**Transporte.** El servidor nativo esp_http_server ofrece /ws para
WebSocket del mismo origen y /api/telemetry como alternativa HTTP.
startWirelessTelemetry() intenta WebSocket y mantiene polling durante la
comprobación de dos segundos con datos vigentes y secuencias que avancen.
Si falla, tarda más de 2 segundos en iniciar
o permanece 1.5 segundos sin mensajes, usa polling y vuelve a intentar
WebSocket con espera de 1 a 10 segundos; solo diez segundos saludables
devuelven esa espera al mínimo. El polling no superpone peticiones,
consulta después de 200 ms y aborta una petición a los 1.2 segundos.
startWirelessPolling() permanece disponible para los clientes anteriores.
No se transmite ninguna orden desde estos dos transportes.

Se admiten dos clientes WebSocket y cinco sockets HTTP en total, con
expulsión de conexiones inactivas si falta capacidad. Hay un solo trabajo
de publicación pendiente: toma la instantánea más reciente al ejecutarse;
no guarda una cola de muestras ni una copia de carga por cliente.
Cada 200 ms publica JSON de esquema 1 compatible con la GUI anterior.
El cuerpo usa un búfer fijo de 4096 bytes. La publicación nominal de cinco
mensajes por segundo no es una medición del ancho de banda ni garantiza
la entrega por radio. No se implementa todavía el envío de nubes LiDAR.

Las recepciones usan un plazo absoluto de un segundo por petición,
compartido entre todas las lecturas de cabecera, y el SDK limita la
cabecera a 1024 bytes. Las respuestas usan 500 ms compartidos entre
cabecera y cuerpo; avanzar unos bytes no renueva el plazo. Las escrituras
son no bloqueantes y cierran un cliente que no progrese. Los mensajes de
aplicación entrantes por WebSocket se rechazan; únicamente se admiten
tramas de control acotadas a 125 bytes. Estos plazos limitan el trabajo
del servidor, no garantizan la latencia de entrega por radio.
[Servidor nativo ESP-IDF 4.4](https://docs.espressif.com/projects/esp-idf/en/v4.4/esp32/api-reference/protocols/esp_http_server.html).

El servidor y su tarea de publicación están en prioridad cero del núcleo
1, por debajo del manejo Arduino. Copian el estado bajo una sección
crítica corta y liberan esa sección antes de usar red. No esperan al
cliente desde el hilo de control. Wi-Fi sigue iniciándose antes de
Bluepad32 mediante EarlyBootstrap.cpp y los enlaces --wrap=app_main y
--wrap=initArduino. La definición fuerte btInUse() conserva la memoria
BTDM; no se actualiza Bluepad32 ni se añade BluetoothSerial. Se conserva
la búsqueda BLE de 10 ms cada 100 ms y su detención al conectar Xbox.

**Datos y diagnóstico.** El STM32 comparte ranuras de 50 ms entre T1 y D1:
un diagnóstico cada 500 ms sustituye una ranura de rueda. Esto produce
aproximadamente 4–5 conjuntos de cuatro ruedas por segundo (algunos tardan
250 ms). El publicador WebSocket envía a 5 Hz la última instantánea y puede
repetirla; esas repeticiones no renuevan su frescura. El ESP32 acepta solo
grupos coherentes con
CRC, secuencia, tiempo y estado iguales. Se incluyen cuentas, canales A/B,
errores, velocidades, calibración, signo, salida, referencias y ganancias.
La edad comienza con la primera rueda recibida, incluyendo el ensamblado.
La GUI calcula un vencimiento absoluto: un segundo menos la edad de
origen y, para HTTP, menos el tiempo completo de petición como margen
conservador de entrega. Repetir una secuencia nunca extiende su frescura.
Un cambio de sesión reinicia la historia; se rechazan sesiones retiradas
recientes. La GUI no presenta datos vencidos como actuales.

El JSON añade campos opcionales network, boot, diagnostic e imu sin cambiar
el esquema 1. network informa perfil, IP, evento y causa de desconexión,
clientes, memoria libre/mínima/mayor bloque, motivo de reinicio y errores
de recepción/envío. Añade la pila libre mínima de HTTP y del publicador en
bytes, la versión ESP-IDF y la opción de coexistencia compilada. boot
identifica la sesión ESP32 y el arranque STM32.
UpdateDiagnostic() recibe AcDiagnostic validado, conservando el evento
histórico y las observaciones actuales live_drivers, current_valid y
recovery_ready. Estos campos son observacionales; ninguno concede permiso
ni elimina fallos. Un HTTP 503 por falta de ruedas todavía puede entregar
el diagnóstico. La tarea de red no escribe en la consola compartida durante
el manejo: así evita bloquear el lazo por el mutex de HardwareSerial. La IP
se anuncia desde setup antes de habilitar el manejo; los indicadores continuos
se consultan en JSON.

**Verificación pendiente.** Las pruebas de software cubren vencimiento,
replay, reinicio, reconexión, alternativa HTTP, tramas grandes, cancelación,
plazos y carga pendiente acotada. El 25 de noviembre el usuario confirmó
unión a A-CAR, apertura de la GUI local desde el celular y actualización
de cuentas, vueltas y velocidad al girar una rueda a mano. No fue un
ensayo de diez minutos ni de dos clientes. Falta comprobar acceso desde
computadora, coexistencia con Xbox, perfil STA frente a AP, memoria mínima
con dos clientes, clientes lentos y funcionamiento sin USB.
La disponibilidad de Web Bluetooth no es uniforme entre teléfonos y
navegadores; no sustituye este transporte común para computadora y móvil.

La GUI incrustada se regenera con tools/embed_telemetry_gui.py desde
telemetry_hub/public. GuiAssets.h y gui_assets.json conservan la copia
reproducible. Retirar el USB requiere que cada placa reciba alimentación
de la PCB; el canal inalámbrico no sustituye su alimentación eléctrica.

## X: guardar posición como waypoint

X genera un evento por transición suelto→pulsado. No modifica A/B/RB/Y,
consignas, armado ni supervisión del mando. La captura usa la última pose
CRC P1 del STM32, congelada al pulsar y válida durante un máximo de 150 ms;
sin posición o enlace vigente se informa rechazo. Después de conectar o
invalidar el enlace hay que soltar X antes de una nueva pulsación.

Se conservan ocho eventos W1 con sesión/secuencia, origen y coordenadas.
El JSON `navigation` los entrega junto con pose y antigüedad; los clientes
deduplican los eventos. Un envío no bloqueante por UART permite que el STM32
los retransmita a la GUI USB. La GUI debe tener **Grabar X** activo, datos
vigentes y el mismo origen; los eventos retenidos no rellenan una ruta al
activar la grabación. No hay ejecución de Pure Pursuit en este firmware.

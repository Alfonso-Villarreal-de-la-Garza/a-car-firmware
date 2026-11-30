# A-CAR: telemetría ESP-NOW y GUI sin internet

## Estado actual — 30 de noviembre de 2026

La corrección candidata **carrito 35 / receptor USB 5** está compilada y pasó
63 suites portables y 333 pruebas GUI. Ambas aplicaciones ya fueron
escritas y verificadas. La ventana pasiva de un minuto con Xbox conectado
aprobó los criterios de recepción y conservó el core vigente el 100 % del
tiempo desde su primera lectura. La ventana con Xbox apagado conservó dos
pausas de entrega al host y expiraciones: no hay aprobación general del enlace.
La comprobación de entradas de 30 s mantuvo datos vigentes y salidas en cero,
con un rechazo puntual del receptor que se conserva como incidencia; no
cumple el mínimo genérico de 45 s por su duración intencional. La GUI por
COM10 y una orden PID de los mismos valores tuvieron confirmación A1 y eco
de telemetría. Faltan calibración IMU y desplazamiento largo. Los tiempos
miden entrega serial al host, no llegada RF. NVS del carrito quedó idéntica en lecturas
inmediatas antes y después de su escritura. Windows enumera el receptor como COM10;
COM9 corresponde a las capturas anteriores. La NUCLEO conserva r3.
El cambio usa unicast y familias independientes, manteniendo las edades y
los plazos de seguridad. [Diseño, mediciones previas y aceptación](ESP_NOW_STABILITY_2026-11-29.md).
[Evidencia resumida y gráfica](../Tests/evidence/espnow_stability_20261130/README.md).
Las secciones siguientes conservan el historial de las revisiones anteriores;
sus límites de solo recepción no describen las órdenes C1 acotadas actuales.

## Distribución

La versión v23/receptor v2 descrita en el ensayo del 27 de noviembre era
solo de recepción. La revisión candidata v24/receptor v3 añade órdenes
acotadas desde la GUI, ganancias PID y la prueba autónoma de un metro.
Su compilación y pruebas de software están completas; la carga y aceptación
física se registran aparte en [Navegación de un metro](AUTONOMY_ONE_METER.md).
Las restricciones de solo lectura que siguen describen el respaldo v23.

STM32 → UART de PCB1 → ESP32 del carrito → ESP-NOW → ESP32 receptor → USB → GUI local.

El STM32 conserva los encoders, el control de motores, sus límites y la
adquisición de IMU. El ESP32 del carrito conserva el mando Xbox, el permiso
RB/A, la parada B, el límite alto del 80 % con Y y las capturas con X.
ESP-NOW transporta observaciones; no recibe órdenes de movimiento desde la
computadora. El receptor USB no tiene conexión eléctrica con los motores.

El perfil `espnow` usa el canal 6, modo estación sin conexión a router,
sin punto de acceso y sin servidor HTTP en el carrito. La computadora
sirve los archivos locales de la GUI. El dominio y la conexión a internet
son opcionales y no intervienen en este recorrido.

## Estado verificado y límites

El emisor v23 y el receptor USB v2 están cargados y verificados. El receptor
extra, MAC `08:d1:f9:a3:95:98`, está actualmente en COM9, conectado solo
por USB y con todos sus pines libres. La v2 selecciona el reloj UART APB
a 230400 baudios y corrigió la salida ilegible en la prueba aislada:
12 s, 624 bytes, seis líneas de estadísticas limpias y cero bytes con
el bit alto activo. El carrito estaba apagado; los contadores de paquetes
y de instantáneas permanecieron en cero.
[Captura UART del receptor](../Tests/evidence/espnow_20261125/receiver_20261125_212922_619.json).

La prueba anterior con v22 recibió 30 mensajes completos en 30 s:
los 30 pasaron el formato de la GUI y las comprobaciones CRC de posición
e IMU. La GUI mostró las cuatro ruedas válidas, sin fallos, con salida cero
y control desarmado. Las publicaciones llegan en ráfagas próximas a 200 ms,
separadas por pausas de hasta 4.23 s medidas en el host; todavía no se
considera estable. El Xbox no está disponible, por lo que su coexistencia
con ESP-NOW tampoco está comprobada.
[Validación real](../Tests/evidence/espnow_20261125/receiver_v2_actual_validation.json).

La versión v23 está cargada y pasó 37 suites portables con reproducción de
datos. Reintenta la cancelación de búsqueda clásica durante un máximo de
2 s/40 intentos, desde el temporizador Bluetooth existente, y solo confirma
la salida al recibir un evento HCI exitoso. Conserva BLE, sus permisos y los
plazos de radio. La corrección atiende una carrera posible al iniciar la
búsqueda periódica. El arranque físico confirmó dos llamadas de cancelación,
un evento EXIT exitoso y continuidad del escaneo BLE. El retardo máximo
observado de callback bajó de 1743 a 30 ms.
La implementación de [BTstack 1.6.1](https://github.com/bluekitchen/btstack/blob/v1.6.1/src/hci.c#L8679-L8697)
distingue un inicio pendiente de una búsqueda periódica activa; un retorno
de éxito de la API no siempre confirma la cancelación en el controlador.

Con v23, el receptor recibió 215 sobres válidos en 45 s, sin saltos de
secuencia en la ventana observada. La separación máxima fue 249.8 ms,
con media de 208.9 ms. No hubo caídas de vigencia de las ruedas después
de la primera muestra a 86.6 ms; los contadores de descarte de cola y USB
permanecieron en cero. Este ensayo no incluyó un mando conectado.
[Análisis de recepción v23](../Tests/evidence/espnow_20261125/receiver_v23_analysis.json).

Los CRC de posición e IMU también fueron válidos. La posición superaba a
menudo su plazo de 500 ms en el observador, y la IMU aún no estaba calibrada
durante esa captura. Después se calibró provisionalmente con 200 muestras
aceptadas y cero rechazos. Integridad del mensaje, vigencia de la lectura
y calibración son comprobaciones distintas.

La GUI local tiene Odometría, Navegación y PID. Pasaron 144 pruebas de GUI
y 15 comprobaciones visuales sin scroll en 1280×720, 1366×768 y 1920×1080.
Esta versión se usa en `http://localhost:8766`, sin internet; aún no está
publicada en el dominio. Las pruebas de software no sustituyen la aceptación de radio.

Posición P1, giro IMU calibrado y velocidad calculada conservan la última
lectura hasta una edad de cinco segundos; después se borran. La edad se
muestra de forma estable, sin cambiar apariencia al cruzar 500 ms ni
promediar las mediciones. La IMU sin calibrar nunca genera un ángulo retenido.
La vigencia interna de posición e IMU y la captura X mantienen sus plazos
de 500 ms. Reset usa explícitamente las referencias válidas que se muestran,
cada una con edad menor de cinco segundos: exige IMU calibrada, fuente y
arranque compatibles y posición con marco y geometría compatibles con las
ruedas. Las cuatro cuentas y su estado de control deben seguir visibles y
formar el mismo par de lectura; una copia guardada de ruedas ya ocultas no
habilita Reset. La alineación del origen de la ruta se comprueba antes de
aplicar cualquier cambio. Desconexión, cambio de origen/fuente o una lectura
inválida eliminan el historial correspondiente; los duplicados no renuevan edad.
Odometría y Navegación muestran el mismo giro relativo de la IMU, con derecha
positiva y cero en el origen elegido. X/Y, mapa y rutas conservan P1 y sus
coordenadas originales; este cambio no fusiona la IMU dentro de P1.

## Preparar y cargar las dos placas

Ambas placas ya están cargadas. Estos pasos describen cómo repetir la preparación.

1. Mantener inicialmente el ESP32 extra como puente de programación del
   carrito: EN del extra unido a su propio GND, y las conexiones de
   programación existentes a la PCB. Primero cargar el emisor del carrito
   mediante BOOT/RESET de la PCB; conservar la memoria de emparejamiento.
2. Después de terminar esa carga, apagar el carrito y desconectar el USB
   del extra. Retirar todos los cables que unen el extra con la PCB:
   TX, RX y GND. Retirar también el puente EN→GND del extra.
3. Conectar el ESP32 extra **solo por su USB de datos a la computadora**.
   Su procesador debe estar habilitado. No conectar sus pines 5 V, 3V3,
   TX o RX a la PCB para operar como receptor inalámbrico.
4. Identificar el chip y puerto del extra antes de cargar el receptor.
   El proyecto de receptor se compila inicialmente para ESP32 clásico;
   si el chip resulta ser otro, seleccionar su placa y volver a compilar.
5. Las placas DevKit con puente USB–serial suelen entrar automáticamente
   en descarga mediante DTR/RTS. Si hace falta hacerlo manualmente,
   mantener BOOT del extra, pulsar y soltar EN/RESET del extra e iniciar
   la carga; después soltar BOOT y reiniciar para ejecutar.

Durante la operación, el carrito usa su pila y el receptor usa su USB.
No requieren cables entre ellos. La NUCLEO mantiene JP2 en EXT para la
alimentación de PCB ya verificada.

## Compilación

Emisor: `esp32/manual_drive/build.ps1 -Transport espnow`.
Receptor: `esp32/espnow_receiver/build.ps1`.
Los archivos binarios y manifiestos se generan en `build/`, separados
del perfil Wi-Fi anterior. La configuración Wi-Fi sigue disponible
mediante `-Transport wifi`; cambiar el perfil requiere cargarlo.

La GUI se inicia desde `telemetry_hub` con `npm run offline`, sin instalar
dependencias. Solo necesita un Node.js ya instalado. Abrir la URL local
indicada por ese comando en Chrome o Edge y seleccionar **Conectar**,
eligiendo el puerto del receptor a 230400 baudios. El puerto debe estar
libre de monitores serie. La GUI carga todos sus recursos desde disco;
no usa fuentes, bibliotecas ni servicios remotos para esta operación.

El menú superior distribuye Odometría, Navegación y PID. Odometría presenta
el vehículo completo y su pose; Navegación reúne todos los encoders,
IMU, ultrasónico, LiDAR y el editor de waypoints. El menú de tres
puntos contiene las acciones secundarias. Reset pone en cero las
referencias locales de posición, giro y cuentas/vueltas usando sus lecturas
originales. Conserva coordenadas, rutas, RPM, PID y edades de las muestras,
y pausa la grabación X. No envía órdenes al carrito ni reinicia los
microcontroladores. La prueba real por COM9 dejó X/Y, ambos ángulos IMU
y las cuentas/vueltas de las cuatro ruedas en cero; las RPM se conservaron.
La evidencia anterior/posterior está en `Tests/evidence/gui_reset_20261125/live_reset.json`.

## Formato y recepción

Cada instantánea JSON conserva las cuatro ruedas, referencias, ganancias,
fallos, estado del mando, IMU y navegación disponibles en el firmware.
Su máximo es 4095 bytes y la cadencia programada es 5 Hz. V23 recibió
215 mensajes en 45 s; la observación de aproximadamente 1 Hz y ráfagas
con pausas largas corresponde al emisor histórico v22. Se fragmenta en cargas de
220 bytes con encabezado de 28 bytes: 248 bytes por datagrama, compatible
con ESP-NOW v1 del ESP-IDF 4.4.7 usado por Bluepad32.

El protocolo `ACN1` incluye versión, sesión de arranque, secuencia,
longitud, índice y cantidad de fragmentos, CRC-32 del datagrama y CRC-32
de la instantánea completa. El receptor arma una sola instantánea,
descarta duplicados/secuencias viejas y limita la recepción a 150 ms
desde el primer fragmento. El emisor permite un solo envío en vuelo y
abandona una transferencia que exceda 100 ms.

El receptor acepta la MAC estación del carrito `8c:8c:29:b2:a0:e8` y
escucha el canal 6. La primera versión usa difusión sin cifrado; el
filtro MAC y los CRC detectan selección accidental/corrupción, pero no
son autenticación. Este canal no autoriza actuadores.

El callback de radio solo copia el datagrama a una cola fija. El trabajo
de reconstrucción y salida USB ocurre fuera del callback. USB emite una
instantánea completa por línea, con `bridge: "espnow"`, sesión del
receptor, secuencia de publicación y edad de transporte. La secuencia
de publicación permite actualizar IMU y navegación aunque las ruedas no
formen una nueva instantánea. Esa edad suma una reserva de radio de
150 ms, residencia observada de reconstrucción y duración nominal de
serialización con margen. Es una estimación conservadora, no una
sincronización absoluta entre relojes ni una medición de latencia.

La GUI mantiene los límites de vigencia de las ruedas y de la IMU,
rechaza mensajes inválidos y no renueva una muestra duplicada. Las
cuentas/vueltas y las rutas conservan sus conversiones anteriores. Los
paneles LiDAR siguen disponibles, pero el escaneo físico permanece
pendiente; este cambio no crea un mapa LiDAR validado.

## Validación pendiente de banco

La compilación, identificación de las placas, carga, UART aislada y
recepción real en la GUI ya se completaron. V23 eliminó las pausas largas
en el ensayo de 45 s; se observaron cuentas/RPM cambiantes y ángulo IMU
calibrado en la GUI. La retención y borrado a cinco segundos, los duplicados
y los bloqueos se comprobaron en regresión y navegador con datos sintéticos.
El restablecimiento local se verificó por COM9 y quedó documentado en
`Tests/evidence/gui_reset_20261125/live_reset.json`. Falta comprobar el mando
conectado y la calibración con el montaje final. El contador UART rx_bad subió cuatro
durante el registro del emisor; el control permaneció desarmado y el ACK
no superó 194 ms. El ensayo en reposo no valida conducción ni sintonía PID.

## Prueba Xbox + GUI del 27 de noviembre de 2026

Se comprobó el recorrido Xbox → Bluetooth → ESP32 del carrito → ESP-NOW →
ESP32 receptor → USB/COM10 → GUI local. El receptor cambió de asignación COM;
no debe suponerse que siempre será COM9. No se cargó firmware en esta prueba.
La identidad leída del STM32 fue `LIDAR_C1_DIAGNOSTIC`, fuente
`354e16e3d9117b23962b1d0a3a8a3f104399aad3e75d44b7853b364800139809`;
las cuatro salidas de motor permanecieron bloqueadas.

Una captura pasiva de 45 s recibió 212 sobres válidos y validó los 212 CRC y
formatos P1/I1. Hubo 102 mensajes con Xbox conectado; los últimos 101 tenían
la guardia BLE válida. En el tramo conectado de 21.04 s, la separación media
entre lecturas USB fue 208.28 ms, el percentil 95 fue 232.46 ms y el máximo
235.08 ms. No hubo saltos de publicación, duplicados ni reinicios durante ese
tramo. Los tres saltos globales ocurrieron antes de conectar el mando.
Son tiempos de recepción USB del host, no medidas directas de latencia RF.

La GUI real mostró las cuatro ruedas y el estado Xbox conectado. Con la pila
encendida y JP2 en EXT, el equipo retiró el USB ST-LINK y giró LF a mano:
confirmó actualización de cuentas, vueltas y RPM, y se observó después
−1875 cuentas / −1.66 vueltas. Al apagar el Xbox, LED2 volvió a parpadear y
la GUI cambió a Xbox desconectado sin perder telemetría. Al encenderlo sin
Pair, LED2 volvió a quedar fija y la GUI indicó Xbox conectado. La tabla PID
siguió recibiendo las cuatro filas válidas con referencias y duty en cero.

La IMU fue detectada/configurada y entregó muestras sin fallo, pero estaba
sin calibrar: no se considera validado su ángulo ni el Reset general. Las
ruedas conservaron vigencia durante todo el tramo conectado; P1 cumplió su
plazo interno de 500 ms en el 43 % de ese tramo al sumar las edades del
transporte. La retención visual de cinco segundos no convierte esas poses
en recientes. Falta evaluar captura X y navegación que necesite pose reciente.

Esta prueba verifica coexistencia inicial y visualización sin cable al carrito;
no valida conducción, botones X/Y en movimiento, sintonía PID, alcance de radio
ni carga sostenida. El perfil diagnóstico del LiDAR sigue impidiendo conducir.
Los registros y capturas están guardados localmente en
`captures/espnow_xbox_20261127/`, con el análisis agregado en
`analysis_initial_coexistence.json`.

Referencias: [ESP-NOW en ESP-IDF 4.4.7](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/network/esp_now.html),
[ESP-NOW en ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html).

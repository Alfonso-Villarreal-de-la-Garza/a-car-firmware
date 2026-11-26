# A-CAR: telemetría ESP-NOW y GUI sin internet

## Distribución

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

El emisor v22 y el receptor USB v2 están cargados y verificados. El receptor
extra, MAC `08:d1:f9:a3:95:98`, está actualmente en COM9, conectado solo
por USB y con todos sus pines libres. La v2 selecciona el reloj UART APB
a 230400 baudios y corrigió la salida ilegible en la prueba aislada:
12 s, 624 bytes, seis líneas de estadísticas limpias y cero bytes con
el bit alto activo. El carrito estaba apagado; los contadores de paquetes
y de instantáneas permanecieron en cero.
[Captura UART del receptor](../Tests/evidence/espnow_20261125/receiver_20261125_212922_619.json).

La prueba con el carrito alimentado recibió 30 mensajes completos en 30 s:
los 30 pasaron el formato de la GUI y las comprobaciones CRC de posición
e IMU. La GUI mostró las cuatro ruedas válidas, sin fallos, con salida cero
y control desarmado. Las publicaciones llegan en ráfagas próximas a 200 ms,
separadas por pausas de hasta 4.23 s medidas en el host; todavía no se
considera estable. El Xbox no está disponible, por lo que su coexistencia
con ESP-NOW tampoco está comprobada.
[Validación real](../Tests/evidence/espnow_20261125/receiver_v2_actual_validation.json).

La candidata v23 ya compila y pasó 37 suites portables con reproducción de
datos. Reintenta la cancelación de búsqueda clásica durante un máximo de
2 s/40 intentos, desde el temporizador Bluetooth existente, y solo confirma
la salida al recibir un evento HCI exitoso. Conserva BLE, sus permisos y los
plazos de radio. La corrección atiende una carrera posible al iniciar la
búsqueda periódica; su efecto físico sigue pendiente de cargar y medir.
La implementación de [BTstack 1.6.1](https://github.com/bluekitchen/btstack/blob/v1.6.1/src/hci.c#L8679-L8697)
distingue un inicio pendiente de una búsqueda periódica activa; un retorno
de éxito de la API no siempre confirma la cancelación en el controlador.

La GUI local tiene Odometría, Navegación y PID. Pasaron 114 pruebas de GUI
y 12 comprobaciones visuales sin scroll en 1280×720, 1366×768 y 1920×1080.
Esta versión se usa en `http://localhost:8766`, sin internet; aún no está
publicada en el dominio. Las pruebas de software no sustituyen la aceptación de radio.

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
referencias de la vista; conserva las coordenadas de las rutas y no
reinicia los microcontroladores.

## Formato y recepción

Cada instantánea JSON conserva las cuatro ruedas, referencias, ganancias,
fallos, estado del mando, IMU y navegación disponibles en el firmware.
Su máximo es 4095 bytes y la cadencia programada es 5 Hz; la observada
con el emisor v22 todavía ronda 1 Hz. Se fragmenta en cargas de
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
recepción real en la GUI ya se completaron. Falta eliminar las pausas
periódicas de recepción, girar una rueda a mano y comprobar IMU y Reset.
Después apagar el carrito para verificar la caducidad y repetir con Xbox
conectado. La IMU requiere otra calibración tras apagar el STM32; su montaje
continúa provisional. La recepción observada no demuestra continuidad
ni funcionamiento simultáneo del mando.

Referencias: [ESP-NOW en ESP-IDF 4.4.7](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/network/esp_now.html),
[ESP-NOW en ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html).

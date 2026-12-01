# LiDAR por ESP-NOW: integración del 30 de noviembre de 2026

## Estado

Actualización de la prueba física y candidata rápida:
[LiDAR ESP-NOW fast UART](LIDAR_ESPNOW_FAST_UART_2026-11-30.md).
La primera prueba recibió ocho nubes completas, pero superaron la antigüedad
admitida por el mapa. La pareja rápida siguiente todavía necesita cargarse.

La integración de software conserva el control Xbox y agrega un canal de
escaneos independiente. La GUI pasó 365 pruebas. Una prueba cruzada con el
formateador C++, fragmentación, ensamblador, JSON USB y modelo JavaScript integró
tres nubes con edades conservadas. Es evidencia de software; la carga y la
coexistencia física con Xbox necesitan sus propios recibos.

Pasaron las 74 suites portables del firmware, incluida la respuesta de motores
grabada y las nuevas pruebas de presupuesto UART, permiso, protocolo, testigos,
prioridad y acumulación. El preflight independiente verificó 182 entradas
compiladas y 61 archivos de control existentes sin cambios. La NUCLEO ya se
programó por ST-LINK con verificación completa. Su identidad coincide con la
candidata y el BMI088 responde con IDs 30/15. El ESP32 36 y el receptor 6 ya
están cargados con verificación de la aplicación y sin modificar las particiones
ni la memoria de emparejamiento. La calibración inalámbrica posterior fue
aceptada: IMU válida, calibración terminada, sin fallo y P1 válida.

El respaldo de conducción anterior —STM32 r3, ESP32 35 y receptor 5— permanece
conservado. La candidata usa STM32 `autonomous-lidar`, ESP32 del carrito 36 y
receptor 6. No se retocan ganancias, límites de potencia, tolerancia angular,
autorización RB/A, cancelación B ni seguimiento de checkpoints.

## Flujo

```mermaid
flowchart LR
  C1[RPLIDAR C1] -->|UART4 460800| STM[STM32: adquisición y control]
  ENC[Encoders] --> STM
  IMU[IMU BMI088] --> STM
  STM -->|USART2 115200: S1 + L3/L4| CAR[ESP32 del carrito]
  PAD[Xbox] <-->|Bluetooth| CAR
  CAR -->|ESP-NOW: tipo 1 prioritario| RX[ESP32 receptor]
  CAR -->|ESP-NOW: tipo 2 LiDAR| RX
  RX -->|USB 230400| GUI[GUI localhost]
  GUI -->|C1 14/15/16: permiso del sensor| RX
  RX --> CAR
  CAR --> STM
```

El carrito se alimenta desde la pila y JP2 permanece en EXT. El receptor extra
se conecta únicamente por USB a la computadora, con todos sus pines libres.
No requiere internet ni USB en la NUCLEO durante la operación inalámbrica.

## Presupuesto del STM32

- Se mantiene S1 primero en cada transferencia admitida, con ranuras de al
  menos 50 ms y transferencias no bloqueantes de hasta 480 bytes.
- La cota de la nueva parte es L3=383 bytes; con S1=86 suma 469 bytes. Se
  comprueba con el formateador real y el productor UART real sustituido solo
  en su llamada HAL para la prueba portable.
- Una nube tiene 180 sectores de 2 grados, en tres partes. Se conserva como
  máximo una nube en envío, con descarte completo después de 250 ms. Se admite
  como máximo una nube nueva cada 500 ms; no es una garantía de dos nubes/s.
- P1 conserva su ranura. Las tres partes pueden sustituir un ciclo de
  información opcional; una demora no genera una cola histórica.
- L4 se combina con I1 en su ranura, en lugar de eliminar una publicación de
  ruta. Un ACK o la respuesta a guardar X conserva prioridad sobre LiDAR.

Cada parte L3 contiene 60 distancias y un testigo de posición. El historial del
STM32 conserva 32 posiciones originales, con su secuencia, tiempo, referencia
y geometría. Selecciona posiciones antes, cerca del centro y después de la
vuelta. Si falta un testigo, no extrapola. Si detecta movimiento excesivo entre
los testigos, manda las distancias sin una pose utilizable para mapear.

## Radio y USB

La nube canónica contiene 488 bytes: 20 de identificación/tiempo, 360 de
distancias y 108 de tres posiciones. Con tipo y edades, la carga de radio ocupa
505 bytes y tres paquetes de hasta 248 bytes. L4 utiliza 37 bytes.

El tipo 2 tiene cola, ensamblador y secuencia propios, separados del tipo 1 de
telemetría. La agenda normal conserva sus familias core/navegación/ruta/estado.
LiDAR se transmite solo en huecos; reserva los últimos 50 ms de la ranura
normal. Si un callback del sensor llega tarde, se conserva la siguiente
familia normal en vez de consumirla y descartarla. Los contadores exponen
demoras, callbacks tardíos, fallos y descartes. Una radio compartida con
Bluetooth no proporciona una garantía absoluta de callback: hay que medir su
convivencia física.

Si el UART del ESP32 acumula más de 512 bytes, se invalida únicamente el reloj
y el ensamblado LiDAR. Se sigue leyendo el control sin vaciar el puerto; el
sensor no recupera su reloj hasta una S1 nueva, iniciada y completada en una
iteración posterior a vaciar la acumulación. Así una S1 almacenada durante una
pausa no rejuvenece una nube vieja. El contador de acumulaciones permite
comprobar esta condición en el banco.

El receptor no intercala bytes de dos líneas JSON. La telemetría normal tiene
prioridad y la edad incluye la espera, ensamblado y serialización observados,
además del margen conservador de transporte existente. Las edades no equivalen
a sincronización absoluta de relojes ni a una medición de precisión.

## Permiso independiente del escaneo

| Operación C1 | Función | Condiciones |
| --- | --- | --- |
| 14 START | Inicia con token no nulo | Identidad correcta, detenido y desarmado |
| 15 STOP | Detiene solamente el LiDAR | Identidad correcta; disponible durante movimiento |
| 16 RENEW | Renueva el mismo cliente/token | Sin cambiar permisos ni referencia de motores |

La GUI renueva cada segundo; el permiso del sensor vence a los tres segundos.
Los duplicados no extienden el plazo. Ocultar/cerrar la GUI o desconectarla
detiene la renovación y no provoca un reinicio automático posterior. Este
permiso no arma motores ni sustituye la supervisión del mando.

## Creación del mapa

1. Calibrar la IMU con el carrito quieto y comprobar P1 válida. Menu no sustituye
   `IMU RETRY` si existe un fallo de comunicación del sensor.
2. Abrir la GUI local y conectar el puerto del receptor extra.
3. Con el carrito desarmado, pulsar **Escanear inalámbrico**.
4. Pulsar **Crear mapa**, nombrarlo y registrar el montaje. Si se usan ceros
   provisionales, el mapa representa el marco supuesto del sensor.
5. Conducir con Xbox lentamente y hacer pausas en los giros. X sigue guardando
   checkpoints; no inicia ni finaliza el mapa.
6. Finalizar y guardar el JSON después de al menos tres nubes útiles. Detener
   LiDAR no equivale a detener el vehículo; B conserva esa función.

La GUI no usa un paquete LiDAR para renovar ruedas, PID, contexto de comandos
ni la posición actual mostrada. Cada nube utiliza únicamente sus propios
testigos P1 de la misma referencia. Se mantienen los límites de 500 ms de edad
de la nube y del testigo más reciente, huecos de 250 ms, 30 mm de recorrido por
vuelta, 3 grados de giro y 50 mm de deformación estimada. Los testigos históricos
pueden tener hasta dos segundos, con edades coherentes con sus tiempos reales.
No se amplían los límites para simular continuidad.

Estos límites no son una garantía de exactitud. El mapa sigue siendo de
25 × 25 m y celdas de 10 cm, construido con encoders e IMU; todavía no es SLAM,
no corrige Pure Pursuit ni evita obstáculos.

## Aceptación física pendiente

### Comprobado en esta sesión

- Carrito alimentado solo por pila, JP2 en EXT, sin USB en la NUCLEO;
  receptor extra únicamente por USB y con sus pines libres. El usuario confirmó
  que LED1 y las luces de los encoders permanecen encendidas.
- El silencio inicial del receptor correspondió al modo ROM de programación,
  no a una pérdida demostrada de la radio. Los bytes finales reproducen el
  mensaje `DOWNLOAD_BOOT` a la otra velocidad UART. Un reinicio RTS del extra
  recuperó su aplicación v6; no se necesitó modificar el firmware.
- Captura pasiva posterior de 20.035 s: 181 mensajes normales válidos, incluidos
  90 de control, y 33 estados LiDAR L4 válidos. No hubo JSON malformado ni
  errores de CRC detectados. No había escaneo iniciado: cero nubes es lo esperado.
- En el replay de esos tiempos reales de lectura USB, los intervalos de control
  aceptados tuvieron mediana de 224 ms y máximo de 462 ms. Es una observación
  del host, no una garantía de latencia de radio ni de tiempo del controlador.
- La orden inalámbrica C1 `IMU_CAL` fue aceptada. La IMU reportó flags 31,
  calibración 2 y fallo 0; P1 pasó a válida con una nueva referencia. Se envió
  únicamente esa operación, sin órdenes de movimiento.

### Por comprobar

Nubes completas, inicio/parada y expiración del sensor en el hardware real.
Después mover palancas sin habilitar motores para medir coexistencia.
Continuar con ruedas levantadas y movimiento manual corto; finalmente mapear
una zona conocida lentamente, sin USB en el carrito. Registrar edades,
intervalos core, errores UART, pérdidas, tiempos del control y salidas finales
en cero. Conservar los resultados separados de las pruebas de software.

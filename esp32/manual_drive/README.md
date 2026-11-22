# Mando Xbox: control manual de PCB1

Firmware separado del receptor de diagnóstico en esp32/xbox_connection.
Usa Bluepad32 4.1.0, ESP32 clásico con flash de 8 MB y LED2 en GPIO27.
La consola USB-serie permanece en 115200 baudios. UART2 usa RX GPIO16
y TX GPIO17 a 115200 baudios, mediante las conexiones de PCB1 al STM32.

## Manejo

- La palanca izquierda controla avance, retroceso y giro diferencial.
- Mantener RB y pulsar A con la palanca centrada solicita permiso.
- El permiso requiere la confirmación READY del STM32; conectar el mando
  o reiniciar un procesador nunca arma automáticamente los motores.
- Mantener RB para conducir. Soltarlo o pulsar B cancela el permiso.
- El límite inicial es 80 revoluciones por minuto y una zona central de
  80 unidades sobre los ejes de aproximadamente 512 unidades.
- Con el permiso activo y RB mantenido, cada pulsación de Y alterna entre
  el modo normal (80 revoluciones por minuto y hasta 25 % de PWM) y el modo
  máximo (330 revoluciones por minuto y hasta 100 % de PWM). Mantener Y
  pulsado no repite el cambio; conectarlo con Y pulsado tampoco lo activa.
- B, soltar RB, una desconexión o perder la supervisión devuelven el modo
  normal. Y no arma los motores. El PID y la rampa siguen activos: 100 %
  es el límite permitido, no una orden de PWM fijo.
- La inversión de sentido y el accionamiento final corresponden al supervisor STM32.

El ESP32 transmite referencias, no PWM de motor. La calibración de dirección,
las ganancias provisionales y el límite de duty se aplican en el STM32.
El modo máximo usa el bit 3 de las banderas del protocolo M1 y requiere
actualizar ambos procesadores; los mensajes normales anteriores siguen
siendo compatibles. La función Y está comprobada por pruebas de software.
Ambos firmwares se cargaron y verificaron el 22 de noviembre de 2026;
la comprobación física del botón Y sigue pendiente.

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

## GUI por Wi-Fi directo

El ESP32 crea la red protegida A-CAR y sirve la misma interfaz blanca en
http://192.168.4.1/?source=esp32, sin internet. La GUI conserva las vistas
Telemetría y PID, el diseño existente y el modo USB del sitio público.
El navegador consulta la API de solo lectura /api/telemetry cada 200 ms.
No existen órdenes de armado o movimiento por Wi-Fi: Xbox conserva ese
control y su supervisión Bluetooth/UART.

Wi-Fi se inicializa antes del arranque de Bluepad32. Para este mando BLE,
la búsqueda clásica se deshabilita en el hilo Bluetooth y la búsqueda BLE
usa una ventana de 10 ms cada 100 ms. Se detiene al enlazar el mando y se
restablece al perderlo. Esto reduce la ocupación de radio sin modificar
los plazos de supervisión ni las condiciones de armado. La visibilidad
del punto de acceso y la conexión simultánea requieren prueba física.

El perfil aplica ese orden en la entrada real de ESP-IDF mediante
EarlyBootstrap.cpp. build.ps1 enlaza con --wrap=app_main y
--wrap=initArduino: Arduino se inicializa una vez, después el punto de
acceso y finalmente el arranque original de Bluepad32. El punto de acceso
utiliza los búferes estáticos del SDK. El manifiesto registra estas opciones;
se debe compilar con el script para conservarlas. El diagnóstico distingue
el estado AP_STARTED de la mera lectura de la configuración Wi-Fi.

Desde la versión 5, EarlyBootstrap.cpp define además btInUse() como verdadero.
Esto impide que la implementación débil del núcleo libere la memoria BTDM
durante la inicialización anticipada de Arduino. La versión 4 permitió esa
liberación y no llegó a iniciar HCI; no debe usarse como versión funcional.
La comprobación del ejecutable verifica tanto el orden de llamadas como
la definición fuerte de este indicador.

El STM32 envía instantáneas de cuatro ruedas por UART2 a cinco conjuntos
por segundo. Cada rueda lleva CRC y el ESP32 publica únicamente conjuntos
completos con igual secuencia, tiempo y estado. Se incluyen cuentas, A/B,
errores del encoder, velocidades, conversión, signo, salida, referencias
y ganancias. La GUI calcula vueltas, porcentaje y error contra referencia.
El estado del mando, permiso, ACK y fallos también se publica. Los sensores
sin adquisición implementada continúan sin lectura.

La versión 6 limita a 500 ms el tiempo para encolar cada respuesta HTTP,
compartido entre cabecera y cuerpo. Si el socket permanece bloqueado, se
cierra la conexión incompleta y la GUI reintenta; el límite no mide ni
garantiza la latencia de entrega por radio. Los diagnósticos incluyen
tx_timeouts, tx_errors y el mayor bloque libre de memoria. Las rutas usan
longitud conocida; añadir respuestas fragmentadas requiere revisar ese caso.

Las respuestas de control preceden a la telemetría. HTTP se ejecuta en una
tarea de menor prioridad que el manejo, sin acceso al actuador. La edad de
las lecturas comienza con la primera rueda recibida, incluyendo el tiempo
de ensamblado. Consultar HTTP o repetir una muestra no renueva su frescura;
la GUI borra datos con más de un segundo o al perder el enlace.

build.ps1 genera una contraseña aleatoria en NetworkCredentials.h, archivo
local excluido de Git. No cambiarla ni publicarla durante la compilación.
NetworkCredentials.example.h muestra el formato. La GUI incrustada se
actualiza con tools/embed_telemetry_gui.py desde telemetry_hub/public;
GuiAssets.h y gui_assets.json conservan una copia reproducible sin internet.

La conexión Wi-Fi sustituye el canal USB de datos. Retirar un USB que
actualmente alimente una placa requiere que esa placa reciba alimentación
de la PCB. La coexistencia Wi-Fi/Xbox y la operación sin USB se deben
verificar físicamente antes de declararlas probadas.

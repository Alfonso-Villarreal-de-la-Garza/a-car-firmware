# Conexión del control Xbox

Firmware para el ESP32 clásico WROOM-32 de PCB1 con Bluepad32 4.1.0. LED2 usa GPIO27 mediante R28. Parpadea dos veces por segundo mientras espera un control y permanece encendido cuando un gamepad está conectado y listo.

Acepta un control de la familia Xbox a la vez, identificado por Bluepad32 como `CONTROLLER_TYPE_XBoxOneController`, que incluye Xbox Series X/S. Desconecta dispositivos adicionales y otros tipos de control. Conserva las claves Bluetooth al reiniciar para permitir la reconexión. Para el Xbox Series X/S con botón Share (modelo 1914), Bluepad32 indica firmware del mando 5.15 o posterior y conexión Bluetooth de baja energía: [compatibilidad oficial](https://bluepad32.readthedocs.io/en/latest/supported_gamepads/#xbox-wireless-model-1914-3-buttons).

La consola serie predeterminada trabaja a 115200 baudios. Informa la dirección Bluetooth local y eventos de conexión. Publica estado, ejes, gatillos y botones como máximo diez veces por segundo, también desconectado con entradas en cero. `fresh` y `age_ms` indican la antigüedad de los datos recibidos. Después de 500 milisegundos sin datos nuevos, publica `valid=0` y entradas en cero. El LED representa la conexión, aunque el control deje de enviar cambios de entrada. La detección de pérdida física está sujeta al timeout Bluetooth; el estado de frescura no cambia el significado del LED.

Para emparejar el Xbox Series X/S, encenderlo con el botón Xbox y mantener presionado su botón Pair durante aproximadamente tres segundos, hasta que el botón Xbox parpadee rápidamente. Con el firmware ejecutándose, LED2 permanece fijo al establecerse la conexión. El emparejamiento físico está pendiente de comprobarse en la placa.

Se configura GPIO27 y la consola serie predeterminada. La comunicación UART2 y el control de los motores requieren una implementación posterior.

## Carga en el ESP32 de PCB1

El 21 de noviembre de 2026 se identificó el ESP32 de PCB1 como ESP32-D0WD-V3, revisión 3.1, con cristal de 40 MHz y flash de 8 MB. El firmware ya está cargado y ejecutándose. Después del reinicio manual con SW1, el usuario confirmó el parpadeo de LED2 y se capturó su estado por la consola serie. El emparejamiento con el Xbox sigue pendiente.

Con las placas apagadas, usar la placa ESP32 extra únicamente como puente USB–serie:

| Placa ESP32 extra | Destino |
| --- | --- |
| EN | GND de la misma placa extra |
| GND | U17-1 de PCB1 (pad cuadrado) |
| TX / TX0 | U17-2 de PCB1, TXD0 |
| RX / RX0 | U17-3 de PCB1, RXD0 |
| 5V y 3V3 | Dejar libres |

Las etiquetas TX/RX anteriores son las de los pines del procesador de la placa extra: al mantener EN en GND se usa su puente USB integrado. Un adaptador USB–TTL independiente se conecta por el sentido de sus señales: TX del adaptador a RXD0 de PCB1 y RX del adaptador a TXD0 de PCB1.

U17 es un conector de dos columnas y tres filas. La numeración avanza por pares `1–2`, `3–4` y `5–6`, comenzando en el pad cuadrado del pin 1. La primera pareja contiene GND y TXD0, la central RXD0 y EN, y la última BOOT y el pin libre.

PCB1 conserva su propia alimentación. U17-4 es EN, U17-5 es BOOT/GPIO0 y U17-6 se deja libre. Para entrar al cargador, mantener SW2/BOOT pulsado, pulsar y soltar SW1/RESET y conservar SW2 pulsado hasta que esptool identifique el chip. Después se puede soltar BOOT sin pulsar RESET durante la carga. Al terminar la escritura, soltar BOOT y pulsar SW1/RESET para ejecutar el programa. El puente del ESP32 extra no conecta automáticamente EN/BOOT del objetivo.

Antes de escribir, identificar el chip objetivo y el tamaño de flash y guardar un respaldo local de su contenido. La compilación predeterminada usa los 8 MB detectados en PCB1. El respaldo debe permanecer en una carpeta local excluida de Git porque puede contener credenciales.

## Respaldo y registros de la prueba

El respaldo anterior a la carga está en `captures/esp32_xbox_20261121/pcb_before_xbox_8mb.bin`, con 8388608 bytes y SHA-256 `9f9b02f5ee6cbef5e018c1ee424095fc21a842ea6968c0d36114b5930dab2ba1`. `backup_read.log` y `backup_info.json`, en la misma carpeta, registran la lectura y sus datos de verificación.

La escritura de bootloader, tabla de particiones, `boot_app0` y aplicación finalizó con verificación MD5 correcta para las cuatro imágenes. Los registros están en `captures/esp32_xbox_20261121/flash_write.log` y `flash_result.json`.

La captura de seis segundos `captures/esp32_xbox_20261121/runtime_after_reset.log` muestra `identity profile=xbox-connection`, `connected=0`, `led2=BLINK_2HZ` y entradas de gamepad en cero. El usuario confirmó visualmente que LED2 parpadea. La compilación y sus huellas están también en `Tests/evidence/esp32_xbox_20261121/build_info.json` y `compile.log`.

## Comprobación física pendiente

1. Poner el mando en modo de emparejamiento. Comprobar `event=connected`, `connected=1` y LED2 fijo.
2. Mover las dos palancas y accionar gatillos y botones. Guardar los registros `gamepad` con entradas cambiantes y `fresh=1`.
3. Apagar el mando. Tras detectar la desconexión Bluetooth, comprobar `event=disconnected`, `connected=0`, entradas en cero y LED2 parpadeando.
4. Encender de nuevo el mando y comprobar la reconexión con las claves guardadas.

La ejecución y el parpadeo de LED2 están comprobados. La conexión del mando, LED2 fijo, desconexión y reconexión siguen pendientes. Esta prueba no requiere activar los motores.

Para compilar con el core instalado localmente, ejecutar desde PowerShell.

```powershell
& 'D:\Documents\DC_Motor_Encoder\esp32\xbox_connection\build.ps1'
```

El script usa por defecto `esp32-bluepad32:esp32:esp32:FlashSize=8M,PartitionScheme=huge_app`. El parámetro `-FlashSize` acepta `4M` y `8M`. Se fija también `build.partitions=huge_app` para conservar la tabla aunque cambie el tamaño de flash.

La tabla `huge_app` contiene una aplicación de 3 MB desde `0x10000`, SPIFFS desde `0x310000` y coredump hasta `0x400000`. Estas particiones ocupan los primeros 4 MB. En la flash de 8 MB, la región `0x400000–0x7FFFFF` queda sin asignar. Guarda binarios, registro y huellas SHA-256 en `build/esp32-xbox-connection`. La compilación usa el paquete instalado y genera archivos locales.

Compilación comprobada el 21 de noviembre de 2026. El programa ocupa 714313 bytes de flash y 87084 bytes de memoria global. El archivo `build_info.json` vincula el código y los binarios por SHA-256.

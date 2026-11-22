# Conexión del control Xbox

Firmware para el ESP32 clásico WROOM-32 de PCB1 con Bluepad32 4.1.0. LED2 usa GPIO27 mediante R28. Parpadea dos veces por segundo mientras espera un control y permanece encendido cuando un gamepad está conectado y listo.

Acepta un control de la familia Xbox a la vez, identificado por Bluepad32 como `CONTROLLER_TYPE_XBoxOneController`, que incluye Xbox Series X/S. Desconecta dispositivos adicionales y otros tipos de control. Conserva las claves Bluetooth al reiniciar para permitir la reconexión. Para el Xbox Series X/S con botón Share (modelo 1914), Bluepad32 indica firmware del mando 5.15 o posterior y conexión Bluetooth de baja energía: [compatibilidad oficial](https://bluepad32.readthedocs.io/en/latest/supported_gamepads/#xbox-wireless-model-1914-3-buttons).

La consola serie predeterminada trabaja a 115200 baudios. Informa la dirección Bluetooth local y eventos de conexión. Publica estado, ejes, gatillos y botones como máximo diez veces por segundo, también desconectado con entradas en cero. `fresh` y `age_ms` indican la antigüedad de los datos recibidos. Después de 500 milisegundos sin datos nuevos, publica `valid=0` y entradas en cero. El LED representa la conexión, aunque el control deje de enviar cambios de entrada. La detección de pérdida física está sujeta al timeout Bluetooth; el estado de frescura no cambia el significado del LED.

Para emparejar el Xbox Series X/S, encenderlo con el botón Xbox y mantener presionado su botón Pair durante aproximadamente tres segundos, hasta que el botón Xbox parpadee rápidamente. Con el firmware ejecutándose, LED2 permanece fijo al establecerse la conexión. El emparejamiento físico está pendiente de comprobarse en la placa.

Se configura GPIO27 y la consola serie predeterminada. La comunicación UART2 y el control de los motores requieren una implementación posterior.

## Carga en el ESP32 de PCB1

El 21 de noviembre de 2026 el usuario indicó que ninguno de los ESP32 estaba conectado. La carga y el emparejamiento físico siguen pendientes.

Con las placas apagadas, usar la placa ESP32 extra únicamente como puente USB–serie:

| Placa ESP32 extra | Destino |
| --- | --- |
| EN | GND de la misma placa extra |
| GND | U17-1 de PCB1 (pad cuadrado) |
| TX / TX0 | U17-2 de PCB1, TXD0 |
| RX / RX0 | U17-3 de PCB1, RXD0 |
| 5V y 3V3 | Dejar libres |

Las etiquetas TX/RX anteriores son las de los pines del procesador de la placa extra: al mantener EN en GND se usa su puente USB integrado. Un adaptador USB–TTL independiente se conecta por el sentido de sus señales: TX del adaptador a RXD0 de PCB1 y RX del adaptador a TXD0 de PCB1.

PCB1 conserva su propia alimentación. U17-4 es EN, U17-5 es BOOT/GPIO0 y U17-6 se deja libre. Para entrar al cargador, mantener SW2/BOOT pulsado, pulsar y soltar SW1/RESET y después soltar SW2. El puente del ESP32 extra no conecta automáticamente EN/BOOT del objetivo.

Antes de escribir, identificar el chip objetivo y el tamaño de flash y guardar un respaldo local de su contenido. El perfil compilado requiere ESP32 clásico y flash de al menos 4 MB. El respaldo debe permanecer en una carpeta local excluida de Git porque puede contener credenciales.

## Comprobación física pendiente

1. Cargar el programa, reiniciar el ESP32 objetivo y abrir su consola a 115200 baudios. Comprobar `identity profile=xbox-connection`, `event=ready` y LED2 parpadeando a 2 Hz.
2. Poner el mando en modo de emparejamiento. Comprobar `event=connected`, `connected=1` y LED2 fijo.
3. Mover las dos palancas y accionar gatillos y botones. Guardar los registros `gamepad` con entradas cambiantes y `fresh=1`.
4. Apagar el mando. Tras detectar la desconexión Bluetooth, comprobar `event=disconnected`, `connected=0`, entradas en cero y LED2 parpadeando.
5. Encender de nuevo el mando y comprobar la reconexión con las claves guardadas.

La compilación no demuestra el emparejamiento ni el funcionamiento físico del LED. Esta prueba no requiere activar los motores.

Para compilar con el core instalado localmente, ejecutar desde PowerShell.

```powershell
& 'D:\Documents\DC_Motor_Encoder\esp32\xbox_connection\build.ps1'
```

El script usa `esp32-bluepad32:esp32:esp32:FlashSize=4M,PartitionScheme=huge_app`, con flash de 4 MB y una partición de aplicación de 3 MB. Guarda binarios, registro y huellas SHA-256 en `build/esp32-xbox-connection`. La compilación usa el paquete instalado y genera archivos locales.

Compilación comprobada el 21 de noviembre de 2026. El programa ocupa 714313 bytes de flash y 87084 bytes de memoria global. El archivo `build_info.json` vincula el código y los binarios por SHA-256.

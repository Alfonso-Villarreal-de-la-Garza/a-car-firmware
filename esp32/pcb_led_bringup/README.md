# Prueba temporal de LED2

Este sketch comprueba LED2 de PCB1, conectado a GPIO27 mediante R28, en un ESP32 clásico WROOM-32. Mantiene GPIO27 en HIGH y publica su identidad y el estado del LED cada segundo por la consola serie a 115200 baudios.

Es una prueba temporal de encendido. El firmware completo del vehículo requiere una implementación adicional. El sketch configura GPIO27 y la consola serie predeterminada, sin Wi-Fi ni comandos de control.

Compilación local con Arduino ESP32 3.3.8, placa genérica ESP32 Dev Module y flash de 4 MB.

```powershell
$env:ARDUINO_DIRECTORIES_DATA = 'C:\Users\alfon\AppData\Local\Arduino15'
& 'C:\Users\alfon\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' compile --fqbn 'esp32:esp32:esp32:FlashSize=4M' --build-path 'D:\Documents\DC_Motor_Encoder\build\esp32-pcb-led\cache' --output-dir 'D:\Documents\DC_Motor_Encoder\build\esp32-pcb-led' 'D:\Documents\DC_Motor_Encoder\esp32\pcb_led_bringup'
```

La compilación genera archivos locales. La verificación del chip físico y la carga en la placa son pasos posteriores.

## Puente de programación para esta PCB

El archivo de prueba del Gerber identifica el conector U17 así:

| Pin U17 | Red |
|---|---|
| 1 | GND, pad cuadrado de referencia |
| 2 | TXD0 del ESP32 de la PCB |
| 3 | RXD0 del ESP32 de la PCB |
| 4 | ESP_EN |
| 5 | ESP_BOOT, GPIO0 |
| 6 | NET_102, sin uso identificado; dejar libre |

La placa ESP32 extra se detectó como CH340 en COM9. Para utilizar su
convertidor USB-UART sin programar su procesador, mantener su EN conectado
a su GND. Con las placas sin alimentación, conectar GND extra a U17-1,
TX/TX0 extra a U17-2 y RX/RX0 extra a U17-3. Las etiquetas coinciden porque
se usa el convertidor USB en lugar del procesador de la placa extra.
Este cableado supone las etiquetas habituales de UART0 del ESP32 de desarrollo.
La PCB conserva su alimentación de 3.3 V; no unir 5V ni 3V3 del extra con ella.

El arranque de programación del ESP32 de la PCB se selecciona con su
BOOT/GPIO0 bajo durante un pulso de reset EN, usando SW2 y SW1 de la PCB.
El auto-reset de COM9 actúa sobre la placa extra, no sobre la PCB. Por eso
la consulta/carga al objetivo cableado usará reset manual y `--before no-reset`.
Antes de escribir, confirmar el chip y el tamaño de flash del objetivo y
guardar una copia de su contenido. La imagen de prueba requiere ESP32
clásico y al menos 4 MB de flash. No se afirma que el firmware ya esté cargado.

Compilación comprobada el 20 de noviembre de 2026 con resultado correcto. El programa ocupa 284688 bytes de flash y 22084 bytes de memoria global. Los binarios y el registro `compile.log` están en `build/esp32-pcb-led`.

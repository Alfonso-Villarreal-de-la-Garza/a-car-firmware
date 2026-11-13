# Panel de encoders A-CAR

Desde esta carpeta, ejecuta `py -3 -m http.server 8765 --bind 127.0.0.1` y abre
`http://localhost:8765` en Chrome o Edge. El modo **Demostración** genera
datos simulados para probar el panel sin conectar la tarjeta.

Para medir, carga `acar_encoder_bench.hex` actualizado, conecta el USB
ST-LINK y cierra cualquier terminal que esté usando su puerto COM. Pulsa
**Conectar NUCLEO** y selecciona el puerto ST-LINK. La configuración serial es
230400 baudios, 8N1. Las tramas antiguas muestran la posición y dejan las RPM
vacías porque carecen de tiempo de muestreo.

Las vueltas son la posición acumulada en cuentas dividida por 1132.1,
calibración de banco del mismo motor. Las RPM son firmadas y se calculan
del cambio de posición y el tiempo de la NUCLEO entre tramas, normalmente
200 ms. La primera trama establece la referencia de velocidad.

## Telemetría de la IMU y el ultrasónico

La vista del carrito también acepta tramas de sensores por USB o SSE.
Envíalas en líneas o eventos independientes de las tramas de encoders.

```text
sensor t=1200 yaw=-25.5 front=42.0
```

`t` es el tick en milisegundos. `yaw` es el giro horizontal en grados
respecto al objetivo. El emisor fija 0° al apuntar al objetivo. El giro
hacia la derecha es positivo y hacia la izquierda es negativo. El panel
muestra la diferencia angular más corta. `front` es la distancia en centímetros.
Usa `na` para un dato ausente y `noecho` en `front` cuando no regrese el
eco. El firmware de encoders aún requiere la adquisición de estos sensores
y el envío de sus tramas para mostrar mediciones reales.

## Transporte para ESP32

Sirve `index.html`, `app.js` y `telemetry.js` desde el ESP32 y abre
`/?source=esp32`. El botón de conexión usa `GET /events` del mismo origen.
El firmware futuro del ESP32 debe implementar ese endpoint con
`Content-Type: text/event-stream` y enviar cada trama completa como un
evento SSE sin nombre. Ejemplo de una trama en el stream, seguida de una
línea vacía.

```text
data: t=200 LF=0 A/B=1/1 err=0 | RF=0 A/B=1/1 err=0 | LB=0 A/B=1/1 err=0 | RB=0 A/B=1/1 err=0

```

El campo `t` lleva el tick de 32 bits en milisegundos de la NUCLEO. Para la
migración, queda pendiente agregar la salida hacia el ESP32 en USART2 del
STM32 y retransmitirla por SSE desde el ESP32. Esta versión de banco usa el
puerto USB ST-LINK por USART3.

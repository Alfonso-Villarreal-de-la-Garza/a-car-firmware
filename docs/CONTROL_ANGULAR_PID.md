# Control angular PID — 27 de noviembre de 2026

Estado: implementado y compilado para STM32 y ambos ESP32. La GUI local
incluye **PID → Control de ángulo**. Falta cargar este conjunto y validarlo
físicamente; las pruebas matemáticas no demuestran precisión real del carrito.
El respaldo funcional del 25 de noviembre y el conjunto al 100 % del día 27
permanecen intactos.

## Comportamiento

El objetivo es una orientación de −180° a 180° en el marco local de navegación.
**Activar con 0° no cambia el cero:** corrige hacia la orientación que quedó
definida al iniciar o ejecutar **Cero de navegación**. Positivo significa
antihorario, hacia la izquierda. No es una brújula ni orientación magnética.

Se usa la orientación fusionada de encoders y giroscopio BMI088. El PID externo
calcula velocidad angular; los PID de velocidad existentes regulan las cuatro
ruedas. Para girar sobre su centro se solicitan velocidades opuestas en los
lados izquierdo y derecho, con velocidad lineal de referencia cero.

Cada 10 ms:

```
error = wrap(objetivo − orientación, −π, +π)
integral = integral + Ki × error × Ts
velocidad angular = Kp × error + integral − Kd × velocidad del giroscopio
velocidad izquierda = −ancho_de_vía × velocidad angular / 2
velocidad derecha   = +ancho_de_vía × velocidad angular / 2
```

Las velocidades lineales se convierten a revoluciones por minuto usando el
diámetro de llanta de 68 mm. Se conserva la vía de 200 mm y la calibración
provisional de 1132.1 cuentas por vuelta. La derivada usa la velocidad del
giroscopio para evitar un impulso al cambiar la referencia.

## Valores iniciales y límites

| Parámetro | Inicial | Permitido o comportamiento |
| --- | --- | --- |
| Kp angular | 1.5 | 0.001–10; entrada en radianes |
| Ki angular | 0 | 0–3; integral multiplicada por Ts |
| Kd angular | 0.15 | 0–3; derivada medida con giroscopio |
| Velocidad angular | — | ±0.6 rad/s, aproximadamente ±34.4°/s |
| Aceleración angular | — | 1.2 rad/s² |
| Tolerancia | 2° | Sale de mantenimiento si el error supera 3° |
| Referencia de rueda | — | Máximo absoluto de 45 revoluciones por minuto |
| PWM autónomo | — | Tope 35 %; configuración inicial de rueda limita a 25 % |
| Adquisición | — | 20 s; parada si no hay progreso angular durante 4 s |

Las ganancias son provisionales. Kp debe ser positivo para que el primer
comando seleccione el sentido antes de armar. No se permite un controlador
solo integral o solo derivativo para iniciar esta modalidad.

La integral angular se limita y no sigue creciendo contra los límites de
velocidad/aceleración. Se pausa cuando los actuadores no están disponibles;
se borra al detener, reiniciar o permanecer dentro de la tolerancia. Ki en cero
también borra su estado. Las ganancias de rueda iniciales del perfil autónomo
conservan la selección previa del equipo: Kp 0.002, Ki 0.003 y Kd 0.

Dentro de la tolerancia, la salida queda en cero y el modo continúa activo.
Si se desplaza su orientación, vuelve a corregir. Esto requiere mantener la
supervisión; no existe reanudación automática después de una parada o falla.
Un cambio de sentido exige dormir los drivers, observar las cuatro ruedas
quietas durante 500 ms con lecturas válidas y volver a seleccionar las fases.
La protección de arranque de los drivers y los fallos latentes se conservan.

## Prueba física pendiente

1. Cargar el STM32 `autonomous-imu`, ESP32 del carrito versión 27 y receptor
   ESP-NOW versión 4. El extra vuelve a quedar solo por USB y con pines libres.
2. Con montaje de IMU firme, calibrar inmóvil y horizontal. Colocar el carrito
   en el piso con espacio para girar; no medir orientación moviendo solo las
   ruedas. Hasta fijar la IMU, la calibración sigue siendo provisional.
3. Con el carrito en la orientación elegida, ejecutar **Cero de navegación**.
4. En **PID → Control de ángulo**, probar primero +15° o −15°. Mantener RB,
   palanca centrada y A/B sueltos; pulsar **Activar control** en la GUI. No
   habilitar marcha manual con A. Conservar la pestaña visible.
5. Comprobar el signo del giro y registrar objetivo, orientación, error y
   velocidad angular. Soltar RB o pulsar **Detener** cancela el control.
6. Detener, solicitar 0° y comprobar el retorno al cero original con una
   referencia física. Cuantificar error final, oscilación y tiempo de llegada
   antes de cambiar ganancias. Para cambiar objetivo o ganancias, detener.

La prueba requiere telemetría y supervisión recientes; los valores retenidos
cinco segundos en pantalla no autorizan movimiento. Pérdida de RB, pestaña
oculta, heartbeat vencido, sensores inválidos o fallos de driver detienen el
modo. El control manual con Y al 100 % y la prueba de un metro se conservan.

## Integración y recuperación

El control angular usa órdenes C1 7 (activar con referencia) y 8 (ganancias).
STOP y heartbeat conservan sus operaciones existentes. H1 transmite marco,
objetivo, error, velocidad angular, integral, ganancias y estado de tolerancia.
N1 mantiene su formato; N1/H1 se envían juntos con el mismo origen y secuencia.
El UART conserva 115200 baudios y un máximo de 480 bytes por ranura de 50 ms.
La GUI verifica ACK y lectura posterior para confirmar las ganancias.

Esta etapa prepara un lazo angular reutilizable por Pure Pursuit. Todavía no
ejecuta seguimiento de rutas ni usa LiDAR para dirigir.

Artefactos del STM32: `build/heading-control/stm32/`. Carrito y receptor:
`build/esp32-manual-drive-espnow/` y `build/esp32-espnow-receiver/`.
Pruebas portables: `build/heading-control/host-tests/`; pruebas GUI:
`build/heading-control/gui-tests.log`.

Para recuperar la versión física anterior al 100 %, utilizar el conjunto
pareado de `build/backups/working_100pct_pair_20261127.json`. No mezclar el STM32
anterior con un ESP32 que anuncie las nuevas capacidades de control angular.

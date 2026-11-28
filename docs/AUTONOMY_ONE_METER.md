# Navegación con encoders e IMU: prueba de un metro

Esta revisión añade el perfil STM32 `autonomous-imu`, el ESP32 del carrito
v24, el receptor USB v3 y controles en PID de la GUI local. Son versiones
separadas del respaldo `backup-functional-2026-11-25`. La integración LiDAR
queda fuera de esta primera navegación.

## Medición y control

El STM32 ejecuta cada 10 ms la lectura de cuatro encoders, estimación local
de posición y control de velocidad. Usa llantas de 68 mm, separación de
200 mm y 1132.1 cuentas por vuelta de salida, según las medidas/calibración
del equipo. Los signos de encoder son LF−, RF+, LB− y RB+ para avanzar.

La distancia viene del promedio de los cuatro encoders. El giro combina
el incremento de los encoders con la velocidad angular del giroscopio
BMI088, compensada por el sesgo de la calibración. Con constante de 2 s,
el peso incremental del giroscopio a 10 ms es aproximadamente 0.995.
X apunta al frente del origen local, Y a su izquierda y el giro positivo
es antihorario. No se obtiene rumbo magnético ni posición absoluta.

El controlador exterior mantiene el rumbo inicial mediante corrección
proporcional y derivativa. Cada rueda conserva su PID de RPM, rampa,
límites y anti-windup. Todas las ganancias siguen siendo provisionales.
La IMU debe estar rígida al chasis y calibrarse inmóvil antes de conducir.

## Ganancias desde la GUI

En PID se elige una rueda, se escriben Kp, Ki y Kd y se aplica con el
carrito detenido y desarmado. El STM32 valida valores finitos de 0 a 10,
reinicia el estado acumulado de esa rueda y confirma la solicitud. La
tabla sigue mostrando la telemetría real: un envío no se presenta como
ganancia aplicada sin confirmación y lectura de vuelta.

El rango 0–10 está visible junto a los campos. Un campo vacío, no numérico,
negativo o mayor de 10 marca el error y deshabilita Aplicar antes del envío.
La GUI no recorta valores en silencio; admite ambos extremos y ganancias
decimales pequeñas representables por el STM32. Este rango es el límite del
firmware, no una recomendación de sintonía.

Las ganancias viven en RAM hasta reiniciar el STM32. La GUI no las vuelve
a aplicar automáticamente al recargar o reconectar. Sus unidades corresponden
a salida duty de 0 a 1: Kp duty/RPM, Ki duty/(RPM·s), Kd duty·s/RPM.
El feedforward existente se conserva.

## Órdenes y supervisión

El enlace ahora es bidireccional:

GUI local ↔ USB ↔ receptor ESP32 ↔ ESP-NOW ↔ ESP32 del carrito ↔ UART ↔ STM32.

C1 contiene únicamente operaciones acotadas: ganancias, inicio de prueba,
parada, renovación de permiso, calibración y cero de navegación. A1 confirma
el resultado y N1 informa pose, avance, error de rumbo, desviación lateral
y estado. Se verifican CRC, sesiones, arranque y secuencias; el ESP32 comprueba
un eco reciente de telemetría. No hay paso de texto UART arbitrario.
En este perfil C1 se recibe por el ESP32 supervisado, no por el USB directo
de la NUCLEO. Los comandos antiguos CFG/SET/ARM por USB quedan bloqueados.

La prueba exige Xbox conectado, RB sostenido, palanca centrada y A/B sueltos.
La GUI renueva el permiso a 10 Hz. El STM32 detiene la prueba por pérdida
del permiso de GUI (300 ms), guardia física del mando, IMU de más de 30 ms,
encoder inválido, fallo del supervisor, falta de avance o desviación excesiva.
B, soltar RB o mover la palanca cancelan la prueba. No hay reanudación automática.

## Prueba acotada

- Objetivo: 1000 mm desde la pose y el rumbo al pulsar Inicio; no cambia el
  origen global de la sesión.
- Velocidad de crucero: 0.10 m/s; referencias individuales limitadas a 45 RPM.
- Límite de PWM autónomo: el menor entre la configuración y 35 %; el valor
  inicial de la configuración manual es 25 %.
- Desaceleración en los últimos 200 mm, tolerancia interna de parada 8 mm,
  tiempo máximo 20 s y falta de progreso durante 1.5 s.
- Se detiene si el error lateral supera 0.10 m o el error de giro 30°.

La tolerancia interna de 8 mm es una condición del programa, no precisión
física acreditada. Al desactivar las salidas puede quedar desplazamiento
por inercia. El sistema continúa estimando la posición durante esa parada.

## Método para medir precisión

1. Primero comprobar en banco el sentido de los cuatro encoders, la dirección
   del giroscopio, la calibración y las paradas del mando/conexión.
2. Preparar un piso horizontal, IMU fija y un tramo recto libre de unos dos
   metros. Marcar en el suelo una referencia del centro del chasis y la línea
   objetivo a un metro; conservar la misma referencia al medir el final.
3. Calibrar IMU con el carrito inmóvil. Poner navegación en cero si se quiere
   un origen nuevo; no confundirlo con volver a calibrar el sesgo.
4. Mantener RB con la palanca centrada y pulsar Inicio en la GUI. No empujar
   el carrito. Cancelar con B o soltar RB si es necesario.
5. Esperar la detención completa y descargar CSV. Medir externamente el avance
   longitudinal y la desviación lateral; registrar también el giro final.
6. Calcular error longitudinal = distancia medida − 1.000 m y error porcentual
   = 100·error/1.000 m. Repetir al menos tres veces con iguales condiciones.

Comparar un metro solicitado con un metro indicado por los mismos encoders
solo comprueba coherencia interna. El deslizamiento, diámetro efectivo y escala
del encoder requieren la medida externa. La IMU mejora la estimación del giro,
pero no elimina por sí sola los errores de distancia ni la deriva.

## Estado de validación

El 27 de noviembre de 2026 se cargaron y verificaron el perfil STM32
`autonomous-imu`, el ESP32 del carrito v24 y el receptor USB v3. La NVS del
carrito fue idéntica antes y después de programar. El arranque de v24 mostró
20 segundos desarmado, 187 registros de estado, cuatro encoders válidos,
cero errores de recepción UART y cero fallos reportados.

Tras devolver el extra a receptor independiente, se recibieron 33 mensajes
en diez segundos. Una única orden C1 STOP recibió A1 con estado 0 desde el
STM32; se observaron 57 mensajes en doce segundos sin salidas de motor ni
fallos. Esto verifica el enlace bidireccional completo. La calibración IMU,
la aplicación y lectura de ganancias desde la GUI y la prueba física de un
metro siguen pendientes. Evidencia resumida:
`Tests/evidence/autonomy_upload_20261127/validation.json`.

Una actualizacion STM32 posterior corrigio el intervalo de despertar del
DRV8874 y conservo las fallas enclavadas en las rutas STOP. Con el ESP32 v25
se completaron dos avances cortos en modo alto y la parada con ruedas
levantadas: se observaron 80 % de PWM en cada motor y cero fallos en los
441 registros vivos. Sigue pendiente la precision de un metro en el suelo.
Detalles: [diagnostico del modo alto](DRV8874_HIGH_MODE.md).

Los módulos y protocolos tienen pruebas de software y una simulación de
avance con planta asimétrica. Ese resultado no es un ensayo del vehículo.
Las versiones compiladas, cargas y pruebas físicas se registran por separado;
no debe marcarse la prueba de un metro como completada antes de medirla.

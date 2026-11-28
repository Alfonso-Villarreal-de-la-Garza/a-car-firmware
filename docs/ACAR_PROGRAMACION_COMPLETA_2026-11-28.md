# A-CAR — Documentación completa de programación

**Corte:** 28 de noviembre de 2026. **Plataforma:** NUCLEO-H753ZI / STM32H753ZIT6, ESP32 del carrito, ESP32 receptor USB y GUI local. Este documento reúne el código, su lógica, las conexiones, las pruebas y los pendientes del proyecto. Describe el estado actual; los documentos de sesiones anteriores conservan valores y decisiones históricos.

## 1. Estado actual y alcance

| Componente | Versión o función actual | Estado |
| --- | --- | --- |
| STM32 | Perfil `autonomous-imu` | Cargado y verificado por ST-LINK. Control de cuatro ruedas, IMU, pose, captura de checkpoints y cierre autónomo. |
| ESP32 del carrito | Firmware **32**, transporte `espnow` | Cargado y arranque verificado. Xbox por Bluetooth y enlace inalámbrico con el receptor. |
| ESP32 extra | Receptor USB **4** | Cargado; recibe ESP-NOW y comunica con la GUI por USB. |
| GUI | Revisión `7c9e8f1`, servidor local | Panel blanco: Odometría, Navegación, LiDAR y PID. Funciona sin internet. |
| Regreso autónomo | Crucero solicitado de **0.25 m/s** | Software compilado y cargado; **prueba física de esta velocidad pendiente**. |
| LiDAR | RPLIDAR C1, perfil separado | Escaneo y mapas implementados por USB directo. Todavía no participa en la conducción autónoma. |

**Pendiente inmediato:** en la última revisión del carrito la IMU reportó `fault = 2` —fallo de comunicación/lectura—, sin primera muestra válida. Por eso la pose no era válida, X rechazaba guardar y no aparecía el vehículo en el mapa. Las cuatro lecturas de encoder sí eran válidas. No se ha confirmado todavía la recuperación de esa IMU ni la prueba física del perfil de 0.25 m/s.

El sistema ya ha completado regresos físicos al inicio y a su orientación. En el ensayo largo, la GUI estimó una ida de 9.71 m, pero el usuario reportó unos **50 cm de error físico longitudinal al volver**, con desplazamiento lateral aproximadamente cero y orientación cualitativamente correcta. Esa diferencia queda documentada; la pose estimada no equivale a precisión física comprobada.

## 2. Arquitectura y responsabilidades

| Capa | Responsabilidad |
| --- | --- |
| STM32 | Adquirir encoders e IMU, calcular pose, ejecutar PID de rueda y control angular, generar PWM/dirección, supervisar fallos y ejecutar la misión autónoma. Es la autoridad de movimiento y de la ruta guardada. |
| ESP32 del carrito | Leer el Xbox con Bluepad32, interpretar botones, gestionar permisos de manual/automático, intercambiar comandos y telemetría con el STM32 y transportarlos por ESP-NOW. |
| ESP32 receptor | Recibir las instantáneas inalámbricas y entregarlas por USB. Reenviar únicamente comandos remotos válidos y acotados. No calcula PID ni tiene conexión eléctrica con los motores. |
| Navegador | Abrir el USB mediante Web Serial, interpretar telemetría, mostrar datos y enviar ajustes permitidos. |
| Node.js local | Servir los archivos estáticos de la GUI en `127.0.0.1:8766`. No abre el puerto serial ni controla motores. |

### Flujo general de comunicación

```mermaid
flowchart LR
    XBOX["Xbox Series X/S"] <-->|"Bluetooth / Bluepad32"| CAR["ESP32 del carrito v32"]
    CAR <-->|"USART2 · 115200 baudios"| STM["STM32 · control y sensores"]
    STM <-->|"PWM / dirección / encoder"| WHEELS["4 drivers DRV8874 y motores"]
    IMU["BMI088"] -->|"I2C1"| STM
    CAR <-->|"ESP-NOW · canal 6"| RX["ESP32 receptor v4"]
    RX <-->|"USB · 230400 baudios"| GUI["GUI · Web Serial"]
    NODE["Node local · puerto 8766"] -->|"HTML / CSS / JavaScript"| GUI
    STM <-->|"USB ST-LINK · 230400 baudios"| BENCH["Herramientas de banco"]
    LIDAR["RPLIDAR C1"] -->|"UART4 · perfil LiDAR separado"| STM
```

El recorrido Xbox → carrito → receptor → GUI funciona **sin router y sin internet**. El perfil ESP-NOW actual no crea una red Wi-Fi A-CAR ni ejecuta un servidor HTTP en el carrito. El punto de acceso Wi-Fi, Safari/WebSocket y el dominio fueron etapas anteriores; no son necesarios para este enlace. No se ha verificado que la versión publicada en el dominio coincida con la GUI local actual.

## 3. Hardware y definición de señales

La PCB1 actual usa **cuatro motores GM25-370 y cuatro DRV8874 independientes**. Los bancos antiguos con uno o varios DRV8871 siguen disponibles como perfiles de prueba, pero no definen el cableado de la PCB actual.

### Pines actuales de la PCB1

LF = delantera izquierda; RF = delantera derecha; LB = trasera izquierda; RB = trasera derecha. En las instrucciones del mando, **RB también es el botón superior derecho**; el contexto distingue botón y rueda.

| Rueda | PWM, TIM1 | Dirección | nFAULT | Encoder A / B | Decodificador | Red IPROPI física |
| --- | --- | --- | --- | --- | --- | --- |
| LF | PE9 / canal 1 | PG14 | PD7 | PC6 / PC7 | TIM8, canales 1/2 | PA3 |
| RF | PE11 / canal 2 | PG12 | PD3 | PB4 / PB5 | TIM3, canales 1/2 | PC0 |
| LB | PE13 / canal 3 | PF3 | PE4 | PD12 / PD13 | TIM4, canales 1/2 | PC3_C |
| RB | PE14 / canal 4 | PD14 | PE5 | PB10 / PD11 | LPTIM2, entradas 1/2 | PB1 |

- `nSLEEP` común: **PE0**; alto habilita los drivers.
- PWM: **20 kHz**, calculado con reloj de 64 MHz y 3200 cuentas por periodo. El firmware actual trabaja a 64 MHz, aunque el microcontrolador admite otras frecuencias.
- `nFAULT` es activo en bajo. Al arrancar, las salidas PWM permanecen en cero mientras se comprueba el despertar de los drivers.
- Existen redes IPROPI en la PCB, pero **todavía no se adquiere corriente con el convertidor analógico-digital ni se ejecuta control de corriente**. La supervisión de respuesta usa el encoder; no sustituye una medición de sobrecorriente.
- Los encoders se decodifican en hardware con contadores de 16 bits. La rueda RB usa LPTIM2; no depende de interrupciones GPIO por cada flanco.

### Sensores, comunicaciones y LEDs

| Elemento | Configuración |
| --- | --- |
| IMU Bosch BMI088 | I2C1: PB8 SCL / PB9 SDA. Acelerómetro `0x18`; giroscopio `0x68`; hasta 100 kHz. |
| STM32 → ESP32 | PD5 TX → GPIO16 RX; PD6 RX ← GPIO17 TX. USART2, 115200 baudios, 8N1. |
| USB ST-LINK | USART3, PD8/PD9, 230400 baudios, 8N1. Puerto virtual para banco y diagnóstico. |
| Debug del ESP32 del carrito | UART0, 115200 baudios. |
| USB del receptor | 230400 baudios, 8N1; reloj UART APB para evitar salida ilegible. |
| RPLIDAR C1 | UART4: PC10 TX / PC11 RX; 460800 baudios, 8N1; alimentación de 5 V. Quinto pin sin control implementado. |
| LED1 de PCB | PG2, CN8-14; encendida por el STM32. |
| LED2 de PCB | GPIO27 del ESP32; parpadeo de 2 Hz sin Xbox, fija cuando conecta. |
| Ultrasónico frontal | Espacio y soporte de visualización preparados; adquisición física y validación pendientes. |

LED2 fija confirma conexión del mando. **No acredita** pose válida, calibración de IMU o permiso para mover motores.

### Geometría y escala

| Parámetro | Valor programado | Procedencia / limitación |
| --- | --- | --- |
| Diámetro exterior de rueda | 68 mm | Medida proporcionada por el equipo. |
| Separación entre centros izquierda/derecha | 200 mm | Medida proporcionada por el equipo. |
| Cuentas por vuelta | 1132.1 | 11 321 cuentas en diez vueltas manuales de un conjunto motor–encoder. Se descartó la prueba de cinco vueltas por falta de estandarización. |
| Signos de encoders LF/RF/LB/RB | −1, +1, −1, +1 | Adaptación al montaje; positivo significa avance del vehículo. |

La conversión de 1132.1 se aplica actualmente a las cuatro ruedas. Falta validar cada encoder, el diámetro efectivo bajo carga y la vía efectiva de giro. La reducción mecánica exacta del motor no se confirmó; no hace falta asumirla para convertir cuentas del eje de salida calibradas experimentalmente.

## 4. Organización del programa y ejecución periódica

El STM32 usa **bare-metal: bucle principal e interrupciones, sin FreeRTOS**. El ESP32 sí trabaja sobre las tareas del entorno ESP-IDF/Arduino/Bluepad32. Por eso no sería correcto decir que toda la arquitectura carece de sistema operativo en tiempo real.

En el STM32, SysTick opera cada milisegundo. Cada **10 ms, 100 Hz**, se ejecuta la cadena de adquisición y control. DWT mide el tiempo real transcurrido; el programa rechaza huecos de control/pose mayores de 30 ms.

```mermaid
flowchart TD
    BOOT["Arranque STM32"] --> INIT["Relojes, GPIO, PWM en cero, encoders, UART, IMU"]
    INIT --> PARALLEL["Bucle principal e interrupciones"]
    PARALLEL --> IRQ["SysTick cada 1 ms: permisos y supervisión"]
    IRQ --> DUE{"¿Corresponde muestra de 10 ms?"}
    DUE -->|"No"| IRQ
    DUE -->|"Sí"| ENC["Leer encoders y tiempo DWT"]
    ENC --> NAV["AutonomyTick: pose fusionada y controlador exterior"]
    NAV --> PID["Supervisor de motores y PID de rueda"]
    PID --> ODO["Actualizar odometría clásica"]
    ODO --> OUTPUT["Aplicar salidas permitidas"]
    OUTPUT --> IRQ
    PARALLEL --> MAIN["Foreground: sondear IMU, procesar comandos y preparar telemetría"]
    MAIN --> QUEUE["Colas y transmisión UART no bloqueante"]
    QUEUE --> MAIN
```

El sondeo I2C y el formateo de texto se hacen fuera de la interrupción de control. El control consume la última muestra disponible y comprueba su edad. Cada transferencia I2C tiene un plazo de 3 ms.

USART2 y USART3 tienen colas RX de ocho posiciones de 192 bytes —siete mensajes utilizables—. USART2 transmite desde un buffer de 576 bytes, con grupos limitados a 480. Sus slots llegan hasta 20 Hz y rotan P1, I1, N1+Q1 y R1+V1: aproximadamente 5 Hz por familia antes de dar prioridad a confirmaciones y eventos. **Controlar a 100 Hz no implica actualizar todas las tablas de la GUI a 100 Hz.**

Prioridades: UART4 = 5, USART2/3 = 6 y SysTick = 7. El perfil LiDAR permite que UART4 interrumpa las secciones protegidas correspondientes; usa un anillo de 8192 bytes y hasta 32 bytes por interrupción, sin DMA.

## 5. Control manual con Xbox

### Botones y comportamiento

| Entrada | Acción actual |
| --- | --- |
| Mantener RB y pulsar A | Solicitar habilitación manual. La palanca **no tiene que estar centrada**; una palanca ya inclinada solicita movimiento al aceptarse la autorización. |
| Palanca izquierda | Eje vertical: avance/reversa. Eje horizontal: giro diferencial. |
| Soltar RB | Detener y desarmar el manejo manual; volver al modo normal. Se necesita otra pulsación de A para rearmar. |
| B | Detener/desarmar. No borra los checkpoints. |
| Y | Alternar referencia máxima manual entre **80 y 330 revoluciones por minuto**. No significa 80 % y 100 %. |
| X | Guardar la posición actual del STM32; la primera guarda también la orientación de casa. |
| View + X, un segundo | Borrar los checkpoints, sin cambiar el origen de pose. View es el botón de los dos rectángulos. |
| Menu, dos segundos | Con ruta vacía y carrito quieto/desarmado, solicitar calibración y nuevo origen. Menu es el botón de las tres líneas. |
| LB | Iniciar el regreso directo del último checkpoint al primero. Durante automático, otra pulsación cancela. |
| B mantenido, un segundo | Solicitar recuperación explícita de fallo de motores, con controles y condiciones de reposo válidos. No rearma por sí sola. |

RB es el único interruptor de presencia mantenido del **manejo manual**. El automático iniciado con LB tiene su propio permiso supervisado y no exige mantener RB.

```mermaid
flowchart TD
    LINK{"¿Xbox conectado y enlace supervisado?"} -->|"No"| SAFE["Desarmado; referencias cero"]
    LINK -->|"Sí"| RB{"¿RB mantenido y nueva pulsación de A?"}
    RB -->|"No"| SAFE
    RB -->|"Sí"| REQUEST["ESP32 solicita autorización al STM32"]
    REQUEST --> ACK{"¿ACK y guardas válidos?"}
    ACK -->|"No"| SAFE
    ACK -->|"Sí"| MIX["Leer palanca, zona muerta y mezcla diferencial"]
    MIX --> SEND["Enviar referencias de ruedas"]
    SEND --> CHECK{"¿RB sigue activo, sin B ni fallo?"}
    CHECK -->|"Sí"| MIX
    CHECK -->|"No"| SAFE
    SAFE --> LINK
```

El mezclador utiliza `avance = −Y`, `giro = X`, `izquierda = avance + giro` y `derecha = avance − giro`. Aplica zona muerta de 80 unidades y normaliza ambos lados conjuntamente para conservar la proporción al saturar.

El modo normal tiene referencia máxima de 80 revoluciones por minuto y límite base de salida del 25 %. El modo alto permite 330 revoluciones por minuto y salida hasta 100 %. Estos límites manuales **no cambian** el perfil autónomo. Reconectar el mando nunca rearma ni reanuda un movimiento automáticamente.

## 6. PID de velocidad de cada rueda

Cada motor tiene su propio estado de controlador. La referencia y la medición se expresan en revoluciones por minuto. El PID calcula una magnitud de salida entre cero y el límite permitido; la dirección se gestiona por separado.

| Ajuste inicial efectivo en `autonomous-imu` | Valor |
| --- | --- |
| Kp | 0.002 |
| Ki | 0.003 |
| Kd | 0 |
| Alimentación anticipada, kFF | 0.003 de duty por revolución por minuto |
| Rampa de referencia | 200 revoluciones por minuto por segundo |
| Constante del filtro derivativo | 0.03 s |
| Periodo nominal | 0.01 s |

Son ganancias provisionales. Durante un ensayo anterior se aplicó Ki = 0.006 en RAM a las cuatro ruedas, con confirmación y lectura posterior. **La recarga actual vuelve al valor inicial de 0.003; no se ha confirmado reaplicar 0.006.** Los valores antiguos de `manual_config.h` no describen por sí solos los ajustes efectivos de todos los perfiles.

### Cálculo implementado

Con `r` como referencia después de la rampa y `y` como medición orientada según el sentido solicitado:

```text
error = r - y
derivada_medida = (y - y_anterior) / dt
D_filtrada += dt / (0.03 + dt) * (derivada_medida - D_filtrada)
base = kS * (r > 0) + kFF * r + Kp * error - Kd * D_filtrada
incremento_integral = Ki * error * dt
candidato = base + integral + incremento_integral
si NO ((candidato > limite_de_salida Y incremento_integral > 0)
       O (candidato < 0 Y incremento_integral < 0)):
    integral += incremento_integral
salida = limitar(base + integral, 0, limite_de_salida)
```

La integral solo acepta el incremento si no profundiza una saturación superior o inferior: **antiwindup por integración condicional**. Si Ki vale cero, se borra la integral. Al solicitar referencia cero, se fuerzan rampa y salida a cero y se reinicia el estado acumulado.

Ki es una ganancia constante; lo que acumula con el tiempo es el **estado integral**. Si una referencia resulta inalcanzable, la salida queda limitada y el antiwindup evita seguir acumulando en el sentido de saturación. Esto no mide corriente ni garantiza que cualquier carga sea eléctricamente admisible.

```mermaid
flowchart LR
    REF["Referencia solicitada"] --> RAMP["Rampa de 200 RPM/s"]
    RAMP --> ERR["Error interno = referencia en rampa menos medición"]
    ENC["Encoder y conversión a RPM"] --> ERR
    ERR --> P["Kp por error"]
    ERR --> I["Ki por error por dt; antiwindup"]
    ENC --> D["Derivada de medición filtrada; signo negativo"]
    RAMP --> FF["kFF y kS según perfil"]
    P --> SUM["Sumar términos"]
    I --> SUM
    D --> SUM
    FF --> SUM
    SUM --> LIMIT["Límite de duty y permisos"]
    LIMIT --> PWM["PWM y dirección"]
    PWM --> MOTOR["Motor / rueda"]
    MOTOR --> ENC
```

La compensación estática `kS = 0.14` se activa únicamente para referencias no nulas del cierre autónomo Xbox. Se suma con la alimentación anticipada y los términos del PID **antes de la saturación**; no obliga a mantener un mínimo del 14 %, porque los otros términos pueden reducirla o cancelarla. Manual y bancos anteriores conservan kS = 0. Es provisional y aún requiere caracterización bajo carga.

**Diferencia de errores:** la tabla y la gráfica PID de la GUI muestran `referencia solicitada − medición`. El cálculo interno usa `referencia en rampa − medición`. Durante un cambio de consigna pueden ser distintos. La columna Rampa permite identificar ese efecto.

La barra del 100 % representa **330 revoluciones por minuto**. El porcentaje de velocidad, el duty de PWM y la corriente son magnitudes diferentes.

### Ajustes desde la GUI

Las ganancias de rueda admiten valores finitos entre 0 y 10. Los valores fuera del intervalo se rechazan; no se recortan silenciosamente. Una aplicación exige telemetría reciente, estado permitido, ACK del comando y lectura real posterior. La GUI no presenta el valor como aplicado antes de confirmarlo ni lo reenvía automáticamente al reconectar. Los ajustes viven en RAM.

## 7. IMU, calibración y pose fusionada

El BMI088 contiene **acelerómetro y giroscopio; no incluye magnetómetro**. El acelerómetro ayuda a verificar reposo y orientación respecto a gravedad. El giroscopio aporta velocidad angular para el giro relativo; no proporciona un norte magnético.

Configuración actual: acelerómetro ±6 g, giroscopio ±500 grados por segundo, sondeo cada 10 ms y ancho de banda giroscópico de 32 Hz. La calibración toma 200 muestras durante al menos dos segundos, con plazo de diez segundos y comprobaciones de gravedad, velocidad angular y varianza. Debe hacerse con la IMU fija al chasis e inmóvil; con montaje suelto solo sirve como calibración provisional.

### Marco de coordenadas

- X positivo: hacia el frente inicial del carrito.
- Y positivo: hacia la izquierda de ese frente inicial.
- Giro positivo: antihorario, en el plano horizontal.
- Metros, radianes y segundos en navegación; la GUI puede presentar grados y una vista de giro horario convertida para su indicador.

No hay posición global, norte magnético o corrección absoluta. Al reiniciar/cambiar el origen se crea otro marco y no se deben mezclar puntos de marcos distintos.

### Fusión de encoders y giroscopio

```text
ds_i = signo_i * delta_cuentas_i * pi * diametro / cuentas_por_vuelta_i
ds_izquierda = promedio(LF, LB)
ds_derecha = promedio(RF, RB)
ds = (ds_izquierda + ds_derecha) / 2
delta_angulo_encoder = (ds_derecha - ds_izquierda) / separacion
alpha = 2 / (2 + dt)
delta_angulo = alpha * velocidad_gyro_CCW * dt
              + (1 - alpha) * delta_angulo_encoder
x += ds * sinc(delta_angulo / 2) * cos(angulo + delta_angulo / 2)
y += ds * sinc(delta_angulo / 2) * sin(angulo + delta_angulo / 2)
angulo = envolver_a_pi(angulo + delta_angulo)
```

`sinc(z) = sin(z)/z`, con límite uno en cero. La integración usa el arco y la orientación intermedia. La fusión combina **incrementos**; no es una corrección absoluta del rumbo. A 10 ms, alpha es aproximadamente 0.995. El giroscopio domina el incremento de giro y las ruedas aportan avance y una corrección pequeña.

Se exigen las cuatro lecturas válidas, giroscopio de hasta 30 ms y tiempo de ejecución válido. Se rechazan saltos de cuentas incompatibles con 450 revoluciones por minuto más dos cuentas de margen. El deslizamiento, la deriva del giroscopio y los errores geométricos todavía pueden acumular error.

### Qué hace cada cero o Reset

| Acción | Qué cambia | Qué conserva |
| --- | --- | --- |
| Reset general de GUI | Referencias locales de visualización de posición, giro y vueltas, de forma atómica. | Cuentas originales, pose del controlador, calibración y ruta del STM32. Se bloquea si hay checkpoints Xbox. |
| Menu del Xbox | Con ruta vacía: solicita calibración y, solo si termina bien, nuevo origen de navegación. | No aplica cero al recibir simplemente la solicitud; un fallo no cuenta como éxito. |
| View + X | Vacía la ruta. | Origen y pose. |
| X / LB / B | Capturar / iniciar regreso / detener, respectivamente. | No redefinen el origen ni borran automáticamente la ruta. |
| `C1 NAV_ZERO` | Orden explícita al STM32 para cambiar origen bajo sus guardas. | Es distinta del Reset visual. |
| `ANGLE ZERO` | Cero del banco angular separado, detenido. | No equivale a solicitar objetivo angular cero. |

## 8. Control angular

El controlador angular exterior solicita velocidad de giro y genera referencias opuestas de las ruedas. Los PID de velocidad interiores convierten esas referencias en PWM.

```text
error_angular = envolver_a_pi(objetivo - angulo_medido)
velocidad_angular = Kp * error_angular + integral - Kd * velocidad_gyro
```

Ganancias actuales: **Kp = 1.5, Ki = 0, Kd = 0.15**; límite de giro 0.6 rad/s y aceleración angular 1.2 rad/s². La integral se pausa si el actuador no está disponible y tiene antiwindup frente a límites de giro/aceleración.

La tolerancia usa **histéresis**:

1. Entra en espera al alcanzar ±0.5° y velocidad angular de hasta 3°/s.
2. En espera pone salida e integral en cero; conserva las ganancias.
3. Si el error supera ±1°, vuelve a corregir con el mismo controlador.
4. Para cambiar fases se exigen 500 ms de reposo observado.

Esto evita arrancar y detener continuamente por ruido cerca del objetivo. No consiste en ajustar ganancias hasta que el error estacionario coincida con la tolerancia. Tras `COMPLETE`, la misión termina y **no mantiene una corrección angular indefinida**.

El banco `heading-bench` permite pruebas exclusivamente por ST-LINK; no inicializa el enlace de mando Xbox en ese perfil. Comandos: `ANGLE STATUS`, `IMU CAL`, `IMU STATUS`, `ANGLE ZERO`, `ANGLE PID 1.5 0 0.15`, `ANGLE START 15`, `ANGLE HB` y `ANGLE STOP`. El heartbeat se envía cada 100 ms y vence a 300 ms. `ANGLE START 0` vuelve al origen existente; no crea otro cero. Se probaron giros y regresos, incluidos 15°, 45° y 90°; las lecturas internas no constituyen metrología angular externa.

## 9. Checkpoints guardados con X

La memoria autoritativa vive en **RAM del STM32**, con capacidad de 32 puntos. X captura la pose de ese microcontrolador, no una posición retrasada del navegador o del ESP32. La primera captura guarda además el ángulo de casa.

```mermaid
flowchart TD
    PRESS["Nueva pulsación de X"] --> REQUEST["ESP32 envía solicitud de captura"]
    REQUEST --> STATE{"¿Sin misión o calibración incompatible?"}
    STATE -->|"No"| REJECT["Rechazar con motivo; conservar ruta"]
    STATE -->|"Sí"| VALID{"¿Pose válida de hasta 30 ms y marco correcto?"}
    VALID -->|"No"| REJECT
    VALID -->|"Sí"| BOUNDS{"¿Capacidad, separación y alcance permitidos?"}
    BOUNDS -->|"No"| REJECT
    BOUNDS -->|"Sí"| FIRST{"¿Es el primer punto?"}
    FIRST -->|"Sí"| HOME["Guardar posición y orientación de casa"]
    FIRST -->|"No"| APPEND["Añadir posición actual"]
    HOME --> REV["Incrementar revisión y publicar W1 / R1 / V1"]
    APPEND --> REV
    REV --> VIEW["GUI verifica instantánea completa y dibuja puntos"]
```

| Límite de la ruta Xbox actual | Valor |
| --- | --- |
| Capacidad | 32 puntos |
| Coordenadas guardadas | De −100 a +100 m por eje |
| Separación mínima consecutiva | 1 mm |
| Longitud de polilínea enseñada | Hasta 200 m |
| Cierre directo último → primero | Hasta 100 m |
| Pose permitida durante ejecución | ±100.5 m por eje |

Los puntos sobreviven a B, desconexión de la GUI y reconexión del ESP32 si el STM32 sigue encendido. **Apagar o reiniciar el STM32 los pierde**. No hay persistencia automática de rutas en memoria no volátil. Cargar un JSON antiguo en una herramienta no instala por sí solo esa ruta en el controlador.

Motivos de rechazo X: 1 sin pose; 2 pose antigua; 3 inválida; 4 capacidad llena; 5 duplicada; 6 ocupado; 7 marco distinto; 8 coordenada fuera de rango; 9 longitud excedida. Un rechazo no sustituye el último punto ni guarda uno nuevo.

La GUI actual usa un **visor**, sin edición, alta o borrado de checkpoints. Conserva zoom, desplazamiento y ajustar vista. Espera R1/V1 completos y checksum válido; W1 informa el resultado de X, pero no sustituye la instantánea autoritativa.

## 10. Navegación autónoma y Pure Pursuit

### Operación implementada

El recorrido manual registra los puntos. Desde el **último checkpoint**, LB inicia un tramo automático **directo hasta el primero** y recupera la orientación inicial. Así se cierra el circuito físico formado por la ida manual y el regreso automático. **Todavía no se reproducen todos los checkpoints intermedios de la ida** ni se invierte esa polilínea.

Para empezar se exigen al menos dos puntos, ruta del mismo marco, pose/IMU válidas y recientes, distancia estimada de hasta 15 cm al último punto, controles neutrales correspondientes y enlace Xbox supervisado. Se revoca manual y se esperan 500 ms de reposo, con plazo de 2.5 s para adquirir el inicio.

```mermaid
flowchart TD
    TEACH["Manual: X en casa y X en los siguientes puntos"] --> LAST["Detenerse en el último punto; tramo a casa libre"]
    LAST --> LB["Nueva pulsación de LB"]
    LB --> GUARDS{"¿Ruta, pose, IMU, enlace y proximidad válidos?"}
    GUARDS -->|"No"| REJECT["Rechazar inicio autónomo"]
    GUARDS -->|"Sí"| STILL["Parar manual y observar 500 ms de reposo"]
    STILL --> TURN["TURNAROUND: orientar hacia casa"]
    TURN --> RETURN["RETURN: Pure Pursuit sobre el segmento directo"]
    RETURN --> ALIGN["FINAL_ALIGN: recuperar ángulo del primer X"]
    ALIGN --> DONE{"¿Dentro de 3 cm estimados, banda angular y reposo?"}
    DONE -->|"Sí"| COMPLETE["COMPLETE: referencias y salidas cero"]
    DONE -->|"Aún adquiriendo ángulo o reposo"| ALIGN
    DONE -->|"Reposo adquirido y posición fuera de 3 cm"| STOP
    TURN -.-> STOP["B, otra LB, palanca, pérdida de permiso, sensor o fallo: detener"]
    RETURN -.-> STOP
    ALIGN -.-> STOP
```

Si ya está cerca de casa puede pasar directamente a alineación final. Las fases Q1 son `IDLE=0`, `TURNAROUND=2`, `RETURN=3`, `FINAL_ALIGN=4`, `COMPLETE=5`, `FAULT=6` y `STOPPED=7`. `OUTBOUND=1` pertenece al recorrido legacy. **Estos códigos de fase no son los códigos de estado N1.**

La alineación no intenta corregir una traslación girando indefinidamente: si se aleja más de 15 cm del punto de giro, falla por posición. Al adquirir la condición angular y 500 ms de reposo, una distancia a casa mayor de 3 cm también produce fallo de posición, en lugar de declarar el circuito completado.

### Cálculo de seguimiento

Pure Pursuit busca un objetivo adelantado y calcula `curvatura = 2*y_objetivo / distancia_objetivo²` en el marco del carrito. A partir de la velocidad de traslación y de giro:

```text
velocidad_angular = velocidad_lineal * curvatura
velocidad_izquierda = velocidad_lineal - separacion * velocidad_angular / 2
velocidad_derecha = velocidad_lineal + separacion * velocidad_angular / 2
referencia_RPM = 60 * velocidad_de_rueda / (pi * diametro)
```

Si se alcanza un límite de rueda, se escalan las referencias conjuntamente para conservar la proporción. El controlador desacelera cerca del destino. Aproxima el segmento con margen de 1.5 cm y solo completa dentro de 3 cm **estimados**, con la condición angular y de reposo satisfecha.

| Ajuste | Cierre Xbox actual | Bancos / otros modos |
| --- | --- | --- |
| Crucero | **0.25 m/s solicitado**, sin validar físicamente | Pure Pursuit por defecto 0.08 m/s; C1/PATH_CONFIG hasta 0.12 m/s. |
| Referencia máxima de rueda | 90 revoluciones por minuto | PATH/giro anteriores: 45. |
| Duty máximo | 45 % | PATH/giro anteriores: 25 %. |
| kS | 0.14 provisional | Cero en manual y bancos anteriores. |
| Distancia de anticipación | 0.20 m | Configuración del seguidor. |
| Aceleración lineal | 0.25 m/s² | Limitada antes de las ruedas. |
| Giro y aceleración angular | 0.6 rad/s; 1.2 rad/s² | Mismas guardas angulares. |

El perfil rápido exige política explícita `XBOX_FAST`, propietario Xbox, misión activa y modo PATH. Recibir una trama N1 con referencias de hasta ±90 revoluciones por minuto es observación, no una autorización para aplicar ese límite a cualquier modo.

El presupuesto de misión es `max(180 s, 1.25 * distancia_directa / crucero + 40 s)`, redondeado hacia arriba al milisegundo, con techo de 1800 s. Para 100 m a 0.25 m/s resulta aproximadamente 540 s de presupuesto; no es una garantía de tiempo o precisión física.

### Prueba de un metro desde la GUI

Es una función separada del regreso Xbox: combina encoders e IMU para una recta de prueba, exige RB y supervisión de la GUI cada 100 ms. Conserva crucero por defecto de 0.10 m/s, máximo de 0.15 m/s y techo de duty del 35 % —sujeto al límite menor activo—. Tiene plazo máximo de 20 s, desaceleración en 0.20 m, llegada interna de 8 mm y parada por desviación lateral de 0.10 m, error angular de 30° o falta de avance de 1.5 s. Estas tolerancias no son precisión certificada. Ocultar/desconectar el supervisor de esta prueba revoca su permiso; no se aplica ese comportamiento a la misión propiedad del Xbox.

## 11. Supervisión, fallos y recuperación

| Guarda | Comportamiento |
| --- | --- |
| Pérdida de RB en manual | Desarmar y ordenar cero. |
| B / segunda LB / palanca durante automático | Cancelar la misión; no reanudar automáticamente. |
| Pérdida del Xbox o invalidación Bluetooth | Revocar permisos, incluso si reconecta rápidamente. |
| Tarea Bluetooth | Antigüedad máxima de 200 ms; propietario y generación de conexión comprobados. |
| Permiso Xbox G | Publicación cada 50 ms; separación menor de 150 ms en el STM32 y token de tarea que avance antes de 300 ms. |
| Heartbeat de navegación | Vence a 300 ms; una trama tardía no revive la misión. |
| IMU / tiempo de ejecución | Muestra de hasta 30 ms; rechazar huecos mayores de 30 ms. |
| Encoders / drivers | Las cuatro mediciones deben ser válidas; comprobar nFAULT y respuesta. |
| Respuesta de motor | Ventana de un segundo. En automático se vigilan referencias desde 8 RPM, rampa desde 5 RPM, duty desde 0.08 y movimiento mínimo de 0.02 vueltas según condiciones del supervisor. |
| Progreso de trayectoria | Parar después de cuatro segundos sin al menos 3 mm de avance. |
| Giro detenido | Máximo de 20 s por fase y mejora angular de al menos 0.5° en cuatro segundos. |
| Desviación lateral del regreso | Parar al superar 0.15 m. |

En N1, `FAULT=4`; motivos relevantes: 6 supervisor de motores, 7 permiso vencido y 10 sin avance. Otra LB puede recuperar **solo** el motivo 7 y únicamente después de todas las comprobaciones. No borra automáticamente un fallo por falta de avance.

B mantenido solicita R con motores deshabilitados, controles permitidos, realimentación válida y 500 ms de reposo/driver sin fallo. Una R aceptada puede solicitar recuperar el fallo de navegación por supervisor en la siguiente muestra válida dentro de 100 ms. Conserva pose, ruta y marco y deja el carrito detenido; requiere otra solicitud válida para moverse. **La recuperación tras un fallo real todavía necesita prueba física dedicada.**

Las inversiones no cambian dirección sobre una salida activa: se ordena parada, se deshabilita y se espera reposo antes del cambio de fase/sentido. No se han eliminado las guardas para conseguir que el carrito arranque.

### Corrección del paro en modo alto

Se registraron fallos de driver enclavados durante las pruebas anteriores al 80 %. El programa podía despertar los DRV8874 y leer nFAULT en esa misma iteración. Se añadió una secuencia acotada de **dos ticks de milisegundo desde el despertar físico**, manteniendo los cuatro PWM en cero. Solo se permite marcha después de una muestra sin fallo al terminar la espera; repetir comandos no prolonga ese intervalo. Un fallo persistente o durante marcha se enclava y detiene, sin aplicar un filtro que oculte fallos activos. STOP tampoco borra el fallo enclavado.

Después de la corrección se comprobaron avances al 80 % y, posteriormente, salidas del 100 % con ruedas levantadas y parada al soltar RB. No se midieron corriente, temperatura ni transitorios; no se concluyó que la causa física fuera sobrecorriente o subtensión. El BOM declara IMODE a GND mediante resistencias de cero ohmios y un umbral nominal de regulación de unos 3.09 A por driver; **no es corriente continua garantizada ni una medición del módulo montado**. Detalle y evidencia: [arranque DRV8874](DRV8874_HIGH_MODE.md), [modo manual al 100 %](MANUAL_HIGH_MODE_100.md) y [valores del BOM](../hardware/pcb1_2026-11-11/bom_driver_values.json).

## 12. Protocolos y transporte inalámbrico

### Familias de mensajes

| Familia | Función |
| --- | --- |
| M1 / S1 | Orden manual y estado/confirmación. |
| T1 | Telemetría de cada rueda. |
| D1 | Diagnóstico de firmware, drivers y validez. |
| I1 | Estado, calibración y datos de IMU. |
| P1 | Pose fusionada y su identidad de marco. |
| W1 | Resultado de guardar con X. |
| N1 / Q1 | Navegación, referencias, estado / misión, fase y propietario. |
| R1 / V1 | Metadatos y fragmentos de la ruta autoritativa. |
| C1 / A1 | Comando acotado desde GUI / confirmación. |
| L1 | Nube LiDAR por USB, en el perfil de diagnóstico. |

Las familias estructuradas usan tramas ASCII del tipo `@familia,...*CRC\n`, con CRC16-CCITT, inicial `0xFFFF` y polinomio `0x1021`. Las líneas humanas de consola son otro formato. Boot, sesión, marco, secuencia y tiempo evitan aceptar datos de arranques o referencias antiguos. Las rutas añaden FNV-1a de 32 bits sobre palabras little-endian para verificar la instantánea completa.

### ESP-NOW y USB

La instantánea admite hasta 4095 bytes; el productor se ha verificado con presupuesto de 4070. Se divide en fragmentos de hasta 220 bytes más 28 de cabecera: 248 bytes por paquete y hasta 19 fragmentos. Usa identificador `ACN1`, CRC32 IEEE de paquete y conjunto, ensamblado de 150 ms, plazo del emisor de 100 ms y un envío en vuelo. Los callbacks copian a colas acotadas; no hacen el procesamiento pesado de la GUI.

El receptor empaqueta el JSON para USB con límite de 4352 bytes y lo reenvía sin reinterpretar cada sensor. En sentido inverso solo acepta C1 válido para un carrito; no es un túnel libre para cualquier comando UART. La verificación por MAC y CRC protege selección/integridad, **no constituye autenticación criptográfica**; la configuración actual de difusión ESP-NOW no está cifrada.

Las ráfagas y pausas de radio se investigaron junto con Bluetooth: se retiraron registros periódicos bloqueantes, se corrigió la cancelación de búsqueda clásica y se separó la supervisión de tarea de la edad del último evento HID. Mantener un botón quieto no genera necesariamente eventos nuevos y no debe confundirse con desconexión. El estado real del enlace sigue supervisado.

## 13. GUI y funcionamiento offline

| Sección | Contenido actual |
| --- | --- |
| Odometría | Carrito, posición X/Y, orientación y velocidad. |
| Navegación | Cuatro encoders: porcentaje, revoluciones por minuto, vueltas, cuentas, canales A/B y errores; IMU y espacio frontal de ultrasónico. |
| LiDAR | Mapa grande, lectura en vivo, creación/comparación de mapas y subpestaña Waypoints como visor Xbox. |
| PID | Ganancias ajustables, referencia, rampa, medición, error, duty, gráficas y prueba separada de un metro. |
| Diagnóstico | Identidades, transporte, validez, fallos e historial acotado de incidentes; exportación JSON. |

La disposición blanca evita scroll de página en escritorio desde 850×550. Se verificó el visor a 1280×720 y 1440×900. En pantallas menores se permite disposición vertical y algunos diálogos pueden desplazarse; no se promete ausencia de scroll en cualquier teléfono.

Para evitar parpadeos, las últimas lecturas pueden permanecer hasta **cinco segundos**, identificadas como antiguas. Los duplicados no renuevan el plazo. La tabla PID tolera 1.5 s antes de anunciar pausa. **Los comandos conservan su exigencia de datos de menos de 600 ms**; mostrar un último dato no lo vuelve válido para controlar. La ruta completa puede seguir visible desconectada, sin conceder permiso de movimiento.

La posición del vehículo solo se dibuja cuando existe pose válida y compatible con el marco de la ruta. No se inventa un carrito en `(0,0)` cuando falta la IMU o cambió el boot/marco.

### Abrir el panel

Desde PowerShell, con Node.js instalado y los archivos locales presentes:

```powershell
Set-Location D:\Documents\DC_Motor_Encoder\telemetry_hub
npm run offline
```

Abrir `http://127.0.0.1:8766` en un navegador con Web Serial, como Chrome, y seleccionar el **ESP32 receptor USB**. COM10 fue el último puerto usado; puede cambiar. COM8 corresponde al ST-LINK cuando está presente y se utiliza para banco/LiDAR directo. Solo una aplicación puede abrir cada puerto a la vez.

El servidor local usa GET/HEAD en loopback. No se necesita instalar un servicio en internet ni conectar la computadora a la Wi-Fi del carrito. Los botones del navegador no sustituyen la supervisión de los microcontroladores.

## 14. LiDAR, mapas y localización

El RPLIDAR C1 tiene un flujo **separado** con el perfil `lidar-diagnostic`, motores forzados a sleep y GUI conectada directamente al ST-LINK. Los puntos LiDAR no atraviesan actualmente el enlace ESP-NOW. El perfil autónomo actual no inicializa el LiDAR para dirigir y no evita obstáculos.

```mermaid
flowchart TD
    C1["RPLIDAR C1: datos de distancia y ángulo"] --> UART["UART4 460800; anillo de 8192 bytes"]
    UART --> PARSE["Validar protocolo y organizar nube"]
    PARSE --> BINS["180 sectores de 2 grados; retorno más cercano"]
    BINS --> L1["L1: tres fragmentos de 60 sectores"]
    L1 --> USB["USB ST-LINK directo"]
    USB --> GUI["GUI valida CRC y reúne nube"]
    GUI --> LIVE["Puntos en tiempo real; frente de 0 grados arriba"]
    GUI --> BUILD["Crear y finalizar mapa de referencia"]
    BUILD --> FILE["Guardar / cargar JSON offline"]
    FILE --> MATCH["Comparar nube con mapa congelado en Worker"]
    MATCH --> QUALITY{"¿Cobertura, geometría y ambigüedad aceptables?"}
    QUALITY -->|"Sí"| POSE["Mostrar estimación LiDAR separada"]
    QUALITY -->|"No"| INVALID["No declarar localización válida"]
```

- Escaneo acotado hasta 60 s, con parada automática y comando `LIDAR STOP`. El `STOP` general de motores no detiene el escaneo.
- L1 usa CRC16, ensamblado de 500 ms y retención de presentación de cinco segundos.
- La corrección de `uart_rx_error` incluyó prioridades y secciones críticas para que UART4 se atienda a tiempo; no se ocultó el error ni se añadió DMA.
- El mapa permite zoom, desplazamiento y ajustar vista. Estas acciones cambian la cámara, no las coordenadas de los datos.
- Crear/Finalizar/Guardar/Cargar mapas siguen disponibles. La retirada del editor de **waypoints** no elimina las herramientas de mapas LiDAR.

### Mapa offline

Cuadrícula de 25×25 m, resolución de 0.1 m, formato `acar.lidar-map/v1` y tamaño máximo de archivo de 1 MB. Distingue celdas libres, ocupadas y desconocidas; una lectura sin retorno no demuestra espacio libre.

La comparación usa mapa congelado y búsqueda de alineación de grueso a fino en un Worker del navegador. Comprueba cobertura, geometría y ambigüedad antes de aceptar la pose. No es un sistema completo de SLAM y su resultado todavía no realimenta motores.

La medición ΔLiDAR compara con una nube inicial fija y es distinta de X/Y de ruedas. Una referencia estática inicial puede usar el origen del propio sensor, marcada como provisional. Para convertirla al centro del vehículo faltan los desplazamientos y el ángulo de montaje medidos. Los marcos y sus metadatos deben coincidir; no se intercambian mapas históricos con convenciones de ejes distintas sin conversión.

Se hizo una comprobación de traslación de 20 cm: el usuario confirmó desplazamiento medido y lectura de 20 cm. No se tomó una visualización anterior de 0.18 m como medida física. Falta validar Y, giro, repetibilidad y localización en recorridos reales.

## 15. Diagnóstico actual de la IMU y siguiente recuperación

La última observación corresponde al boot STM32 `3351522676`: I1 mostró fallo 2, flags cero y timestamp de muestra cero. Eso indica que no hubo una primera adquisición válida; no se trata solo de falta de calibración. El puerto ST-LINK no estaba disponible para una captura directa en ese momento.

La inicialización BMI088 se intenta una vez al arrancar. Si falla y `configured=false`, el sondeo y el inicio de calibración devuelven fallo; **repetir Menu no reinicializa el dispositivo**. Existe `IMU RETRY` explícito por USB/ST-LINK, con el sistema desarmado y sin autorización manual. No hay reintento automático ni paso libre de ese comando por el receptor/GUI.

```mermaid
flowchart TD
    INIT["Inicializar BMI088"] --> OK{"¿Comunicación y configuración válidas?"}
    OK -->|"No"| FAULT["Fallo IO; pose inválida; X y navegación bloqueados"]
    FAULT --> RECOVER["Diagnóstico de alimentación / I2C; IMU RETRY por ST-LINK o ciclo completo"]
    RECOVER --> INIT
    OK -->|"Sí"| STILL["IMU fija y carrito inmóvil"]
    STILL --> CAL["Solicitar calibración; reunir 200 muestras"]
    CAL --> VALID{"¿Calibración y datos recientes válidos?"}
    VALID -->|"No"| BLOCK["Conservar bloqueo y reportar motivo"]
    VALID -->|"Sí"| ZERO["Aplicar origen explícito si fue solicitado"]
    ZERO --> P1["Pose P1 válida; volver a mostrar vehículo"]
```

El ciclo completo de alimentación se propuso, pero **no se ha confirmado ejecutado ni exitoso**. La recuperación debe verificarse con I1/P1 antes de grabar otra ruta. LED2 fija y encoders válidos no bastan para esa comprobación.

## 16. Etapas anteriores conservadas

### Adquisición inicial y simulación MATLAB

Se desarrolló adquisición periódica de un encoder, conversión a velocidad/posición, transmisión no bloqueante y captura CSV con tiempo, cuentas, revoluciones por minuto, velocidad angular, delta, validez, secuencia y contadores de pérdida/tiempo. La calibración aceptada fue la de diez vueltas: 11 321 cuentas de magnitud. El conteo negativo expresa sentido de giro y el contador de 16 bits puede envolver; no son por sí solos fallos.

Los archivos locales `matlab/motor_model_parameters.m`, `build_motor_model.m`, `capture_encoder.m`, `compare_motor_capture.m` y `read_encoder_log.m` permiten construir el modelo, adquirir/importar datos y comparar simulación. **Actualmente no están rastreados en el repositorio Git de firmware**; que existan en esta computadora no significa que estén incluidos en el respaldo remoto.

El modelo clásico de posición es:

$$G_\theta(s)=\frac{\theta(s)}{V_a(s)}=\frac{K_m}{LJ s^3+(LB+RJ)s^2+(RB+K_mK_b)s}.$$

Representa un motor ideal con condiciones iniciales cero y sin par externo de carga en esa transferencia. El modelo del eje de salida usa además la reducción y la inercia reflejada; no deben mezclarse parámetros del eje del motor y de la rueda.

| Parámetro usado en los scripts | Valor | Procedencia |
| --- | --- | --- |
| Tensión nominal / velocidad de referencia | 12 V / 330 revoluciones por minuto | Valores nominales empleados en el modelo. |
| Resistencia R | 3.8 ohmios | Valor reportado como medido por el equipo. |
| Inductancia L | 0.001 H | Suposición del modelo; sin identificación experimental. |
| Reducción N | 26 | **No confirmada** para el conjunto real. |
| Corriente sin carga | 0.1 A | Suposición usada en el cálculo. |
| Inercia del rotor | 1×10⁻⁶ kg·m² | Suposición. |
| Masa / radio de rueda | 0.044 kg / 0.034 m | Masa asumida y radio consistente con la medida proporcionada. |
| Factor de inercia de rueda | 0.75 | Suposición de distribución de masa. |

Los scripts calculan `Ke = (Vnom − R*I0)/omega_motor`, `Kt = Ke`, `B = Kt*I0/omega_motor` y `Jeq = Jmotor + Jrueda/N²`. Por tanto, no son todos parámetros identificados. Las pruebas a **11.17 V y 12.01 V** usaron lecturas externas de multímetro aportadas por el usuario; el CSV no mide tensión automáticamente. El PID actual no depende directamente de esta función de transferencia. Construir la transferencia requiere Control System Toolbox; importar/capturar datos tiene requisitos distintos.

### Bancos y transportes anteriores

- Perfiles DRV8871 para un motor, tres drivers y un par trasero compartido, conservados para pruebas de banco. La PCB final tiene cuatro DRV8874 independientes.
- Validación de cuatro pares de encoder y corrección de signos de avance; se detectaron contactos intermitentes del conector LB y se recuperaron lecturas al reinsertarlo.
- GUI Wi-Fi alojada en el ESP32 y versiones de dominio; se corrigieron compatibilidad WebSocket/Safari y retención de datos. El enlace operativo actual usa ESP-NOW y localhost.
- Editor antiguo de waypoints con guardar/cargar rutas: conserva código histórico, pero ya no está montado en la GUI actual por decisión del equipo. La operación actual de checkpoints es Xbox X/LB y visor.
- Banco angular USB independiente y pruebas de Pure Pursuit por comandos: siguen disponibles y tienen límites propios. No se mezclan sus permisos con la misión Xbox.

## 17. Mapa del código

### Repositorio de firmware

| Archivo o carpeta | Responsabilidad |
| --- | --- |
| [acar_control/main.c](../acar_control/main.c) | Inicialización, planificación, comandos, integración y telemetría. |
| [encoders_stm32.c](../acar_control/encoders_stm32.c) | Decodificadores hardware, deltas, validez y conversión de encoder. |
| [motor_output_stm32.c](../acar_control/motor_output_stm32.c) | PWM, dirección, nSLEEP y nFAULT de PCB1. |
| [motor_supervisor.c](../acar_control/motor_supervisor.c) | Estados, rampa de referencia, límites, respuesta, inversión, fallos y recuperación de motores. |
| [speed_controller.c](../acar_control/speed_controller.c) | PID de velocidad, filtro, alimentación anticipada y antiwindup. |
| [manual_drive.c](../acar_control/manual_drive.c) | Autorización manual y solicitudes por rueda en el STM32. |
| [fused_navigation.c](../acar_control/fused_navigation.c) | Pose fusionada, vigencia, modos y supervisión de navegación. |
| [odometry.c](../acar_control/odometry.c) | Odometría clásica separada. |
| [bmi088.c](../acar_control/bmi088.c) y [imu_stm32.c](../acar_control/imu_stm32.c) | Sensor, calibración y transporte I2C. |
| [heading_controller.c](../acar_control/heading_controller.c) | Control angular con histéresis. |
| [pure_pursuit.c](../acar_control/pure_pursuit.c) y [path_mission.c](../acar_control/path_mission.c) | Seguimiento y fases de misión. |
| [xbox_route.c](../acar_control/xbox_route.c) y [route_store.c](../acar_control/route_store.c) | Capturas, casa, revisiones y almacenamiento RAM. |
| [autonomy_motor.c](../acar_control/autonomy_motor.c) | Adaptación de referencias autónomas y autorización del perfil rápido. |
| [remote_control.c](../acar_control/remote_control.c) | Validación de órdenes acotadas de GUI. |
| [vehicle_geometry.h](../acar_control/vehicle_geometry.h) y [xbox_home_config.h](../acar_control/xbox_home_config.h) | Escalas físicas y límites del cierre Xbox. |
| [lidar_protocol.c](../acar_control/lidar_protocol.c), [lidar_uart_stm32.c](../acar_control/lidar_uart_stm32.c) y [lidar_probe.c](../acar_control/lidar_probe.c) | Protocolo C1, adquisición UART y diagnóstico LiDAR. |
| [esp32/manual_drive](../esp32/manual_drive) | Xbox, gestos, supervisión Bluetooth y publicación ESP-NOW. |
| [esp32/espnow_receiver](../esp32/espnow_receiver) | Receptor inalámbrico y puente USB de telemetría/comandos acotados. |
| [shared](../shared) | Formatos y validadores de protocolos comunes. |
| [tools](../tools) y [Tests/evidence](../Tests/evidence) | Construcción, pruebas, capturas y recibos verificables. |
| [Auditoría de pines PCB1](../hardware/pcb1_2026-11-11/pinout_audit.md) | Correspondencia de señales del diseño y firmware. |

### Repositorio de GUI

La GUI está en otro repositorio; estos enlaces fijan la revisión auditada:

| Módulo | Función |
| --- | --- |
| [public/app.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/app.js) | Coordinación, sesiones, estado, transporte y Reset visual. |
| [telemetry.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/telemetry.js) / [espnow.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/espnow.js) | Parsers, validez, envolturas y sesiones. |
| [pid.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/pid.js) / [remote-control.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/remote-control.js) | Ganancias, gráficas, comandos y confirmaciones. |
| [navigation.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/navigation.js) / [imu.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/imu.js) | Pose, IMU y representación del carrito. |
| [route-viewer.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/route-viewer.js) | Visor de la ruta autoritativa, zoom y desplazamiento. |
| [lidar-map.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/lidar-map.js) / [lidar-map-localization.js](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/public/lidar-map-localization.js) | Mapa offline, comparación y localización en Worker. |
| [tools/offline-server.mjs](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub/blob/7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8/tools/offline-server.mjs) | Servidor estático local. |

No bastan solamente `main.c` y el controlador PID para reconstruir el proyecto: se necesitan módulos, cabeceras, protocolos, HAL, arranque, linker y configuración de construcción.

## 18. Compilar, probar y cargar

### Perfiles disponibles

`encoder-bench`, `motor-control`, `manual-control`, `manual-imu`, `autonomous-imu`, `heading-bench`, `pure-pursuit-bench`, `lidar-diagnostic`, `drv8871-bench`, `drv8871-three` y `drv8871-rear-pair`.

El perfil cargado de conducción actual es `autonomous-imu`. Cargar `heading-bench` o `lidar-diagnostic` cambia capacidades y permisos; no es añadir una pantalla a la imagen de conducción.

### Construcción local

Desde la raíz, usando el compilador GNU Arm instalado; si no está en PATH, pasar su carpeta real mediante `--toolchain-bin`:

```powershell
python tools/build_firmware.py --target autonomous-imu --output-dir build/autonomous-imu
```

ESP32 del carrito y receptor, con Arduino CLI y los paquetes ya instalados:

```powershell
./esp32/manual_drive/build.ps1 -Transport espnow -FlashSize 8M
./esp32/espnow_receiver/build.ps1
```

Los scripts aceptan `-ArduinoCli` y `-ArduinoData` si las rutas de instalación no se detectan. La construcción del carrito usa Bluepad32 4.1.0 / entorno ESP-IDF 4.4.7 y partición de aplicación para flash de 8 MB; el receptor usado tiene flash de 4 MB. Compilar **no carga** automáticamente el hardware.

Pruebas nativas/GUI con las herramientas locales:

```powershell
python tools/run_host_tests.py --compiler build/host-toolchain/zig-x86_64-windows-0.17.1/zig.exe --output-dir build/host-tests --gui-dir telemetry_hub --node "C:/Program Files/nodejs/node.exe"
```

Los bancos `tools/heading_bench.py` y `tools/pure_pursuit_bench.py` requieren Python y PySerial, mantienen su heartbeat y envían parada al terminar. Las herramientas de captura pasiva no autorizan movimiento. El COM se descubre en cada sesión; no se fija por el nombre de una captura anterior.

### Alimentación y carga

Con la PCB alimentando a la NUCLEO mediante sus 5 V, JP2 permanece en **EXT**. USB ST-LINK solo puede no alimentar el procesador en esa configuración. VM pertenece a la alimentación de potencia y **no se conecta a 3V3 ni a un GPIO**. La conexión histórica VM→3V3 fue un error corregido, no una conexión válida del diseño.

Para cargar el ESP32 del carrito usando el extra como puente, cablear con todo apagado:

| ESP32 extra | Destino |
| --- | --- |
| EN | Su propio GND, para mantener deshabilitado su procesador. |
| GND | U17-1 de la PCB. |
| TX0 | U17-2 de la PCB. |
| RX0 | U17-3 de la PCB. |
| 5V / 3V3 | Sin conexión a la PCB; esta conserva su alimentación. |

Las etiquetas TX/RX coinciden porque se utiliza el puente USB del extra con su procesador deshabilitado. En la PCB: mantener SW2/BOOT, pulsar y soltar SW1/RESET y mantener solo BOOT durante la entrada a carga; después de verificar, soltar BOOT y reiniciar sin BOOT.

Para volver a receptor, apagar antes de retirar cableado, quitar **todos** los cables hacia la PCB y EN→GND y dejar el extra únicamente por USB, con todos sus pines libres. Reiniciar el extra sin BOOT. No puede servir simultáneamente como puente con EN a GND y como receptor ejecutando su firmware.

Las últimas cargas del carrito escribieron solo la aplicación ESP32 en `0x10000`, preservando NVS. Se comprobó igualdad exacta de NVS antes/después; no se necesita borrado completo para la actualización normal. No se incluyen credenciales ni contenido NVS en Git.

## 19. Evidencia, resultados y límites de las conclusiones

| Verificación | Resultado documentado | Lo que no acredita |
| --- | --- | --- |
| Cuatro perfiles ARM | Compilaron sin advertencias: autónomo, manual con IMU, banco angular y banco Pure Pursuit. | Funcionamiento físico de todas las condiciones de carga. |
| Pruebas de software | 59 suites nativas, 311 pruebas Node de GUI y 11 comprobaciones visuales. Fuentes verificadas antes/después: 197 de host/GUI y 43 de ESP. | Precisión, velocidad o corriente reales. |
| Simulación integrada de retorno de 10 m a 0.25 m/s | Completó en 51.73 s; error del modelo de 0.014 m y 0.415°. | Son resultados sintéticos, no una prueba del carrito sobre el piso. |
| Carga actual STM32 + ESP32 v32 | Imágenes y arranque verificados; salidas cero, cuatro encoders válidos y receptor operativo. | No demuestra IMU sana; después se observó su fallo IO. |
| Manual y parada | Usuario confirmó cuatro ruedas, ambos modos y parada al soltar RB; desconexión/reconexión sin rearranque. | Capacidad térmica o eléctrica continua al 100 %. |
| Primer cierre corto | Usuario confirmó regreso y recuperación de orientación; GUI terminó en cero de salida. | Los centímetros estimados no tienen regla externa ni repetibilidad suficiente. |
| Ensayo largo | Segundo X en `(9.712, −0.118)` m estimados; completó y recuperó orientación. Usuario reportó aproximadamente 0.50 m longitudinales de error físico y Y≈0. | La ida no se midió externamente; no se puede calcular un error porcentual físico fiable. |
| LiDAR, traslación | Comprobación de 20 cm medida y confirmada por el usuario. | Localización completa validada en X, Y y giro o integración con motores. |

En el cierre largo, la GUI mostró llegada en `(0.016, −0.007)` m y unos +0.9°, frente a orientación inicial de +0.3°. Ese error interno de aproximadamente 1.75 cm **no sustituye los 50 cm físicos reportados**. Se desconoce el signo del error longitudinal y no se midió la ida. No se corrigió la escala de odometría por conjetura con un solo resultado. Tampoco se atribuye el primer cierre exitoso exclusivamente a kS, porque variaron geometría y condiciones.

Recibos principales: [validación de software](../Tests/evidence/xbox_speed250_20261128/software-validation.json), [carga y arranque de 0.25 m/s](../Tests/evidence/xbox_speed250_20261128/deployment.json), [recepción inalámbrica](../Tests/evidence/xbox_speed250_20261128/wireless-startup.json), [ensayo largo](../Tests/evidence/xbox_10m_trial_20261128/README.md) y [primera vuelta de la etapa v30](../Tests/evidence/xbox_route_v30_20261128/README.md).

## 20. Versiones y respaldos

| Repositorio | Revisión base auditada antes de este documento |
| --- | --- |
| [Firmware](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-firmware) | `bbd2f9ac3e6cc85fe5109448b904039f79450be4` |
| [GUI](https://github.com/Alfonso-Villarreal-de-la-Garza/a-car-telemetry-hub) | `7c9e8f19adcfbb73e9cdff34d46c3fc3abc8f4c8` |

Ambos usan la rama `codex/encoder-imu-autonomy`. La revisión Git de documentación puede avanzar sin cambiar los binarios cargados.

| Artefacto cargado | SHA-256 |
| --- | --- |
| Conjunto de fuentes STM32 | `6e4bef91a4e9d266b60c3facae0817d2e4a6ff9bc1802101ba669f5678978ede` |
| STM32 HEX | `82067472062eb9f70eb5d71c990eb3539a32f90a78ccf22f4b96ef963b2d02f6` |
| STM32 ELF | `be67dfd2b09eddcc171f44dab0b0ea80de95280b3f5ced69e316df5787d199f3` |
| ESP32 del carrito v32, aplicación | `2b95063be4336eff5224c4b7463b3237a859a13daf4f609e81911a78e37f513a` |
| Conjunto de fuentes ESP32 v32 | `5994d064d1f87f1bf2a474067e8f28d1e9c3c6df655eef5186ec9be2e73ee6be` |
| Receptor v4, aplicación | `0c430fbbbfb8695282d57b08b3833ea070cbc8a4be405b62c30fa54ad2f5392b` |

Respaldo local inmutable más reciente: `build/backups/xbox-speed250-candidate-20261128_112840_139633Z`. Contiene 39 archivos verificados, imágenes, fuentes filtradas y recibos, sin credenciales ni NVS. SHA-256 de su manifiesto: `d9ee838bbb739f4f7aa55dc9cd7c01fa440c12754a1132a60281ba7c7f0bc918`.

`build/` es local e ignorado por Git: esos binarios no están automáticamente en GitHub. Los recibos seleccionados sí están en `Tests/evidence`. El candidato de 0.12 m/s se archivó **sin cargar** y fue sustituido por la decisión de 0.25 m/s. El respaldo anterior y la etiqueta `backup-functional-2026-11-25` permanecen intactos; su guía es [Respaldo funcional del 25 de noviembre](RESPALDO_FUNCIONAL_2026-11-25.md).

## 21. Trabajo pendiente, en orden práctico

1. **Recuperar y verificar IMU:** inicialización válida, calibración con montaje firme, I1 reciente y pose P1 válida antes de grabar.
2. **Ensayar 0.25 m/s físicamente:** medir velocidad, respuesta de ruedas, giro, parada y comportamiento bajo carga. No basta el resultado sintético.
3. **Cuantificar el error de regreso:** medir ida y llegada con referencias externas, repetir varias distancias y separar longitudinal, lateral y angular. Registrar tensión y superficie.
4. **Calibrar geometría y encoders:** cuentas por vuelta de cada rueda, diámetro efectivo y separación efectiva de giro. Investigar contacto intermitente LB si reaparece.
5. **Afinar PID por rueda:** comparar referencia en rampa, medición, error y saturación; conservar ganancias provisionales hasta tener series de pruebas. Ki = 0.006 fue temporal, no un ajuste final persistente.
6. **Medir corriente y capacidad eléctrica:** integrar IPROPI/ADC o medición externa, validar límites reales y temperatura. Hoy no existe telemetría de corriente medida.
7. **Repetir rutas y recuperaciones:** confirmar captura, motivos de rechazo, pérdida del mando, parada, recuperación R y ausencia de rearranque inesperado.
8. **Integrar LiDAR a navegación:** validar localización contra mapa, extrínsecos sensor–vehículo, confianza, obstáculos y fusión con pose antes de usarlo para controlar.
9. **Completar ultrasónico y persistencia:** adquisición física, validación y, si se requiere, guardado duradero de rutas con identidad de marco. No están terminados hoy.
10. **Ampliar la misión solo después de validar:** seguimiento de todos los checkpoints, planificación y repetición de trayectorias largas. El alcance permitido de 50–100 m no demuestra precisión a esas distancias.

## 22. Procedimiento de operación actual, una vez recuperada la IMU

1. Encender con alimentación de PCB y JP2 en EXT. Mantener IMU fija, vehículo horizontal y controles sueltos.
2. Si hay ruta anterior, detener/desarmar y mantener View + X un segundo para borrarla. B por sí solo no la borra.
3. Con ruta vacía, mantener Menu al menos dos segundos; soltar y esperar inmóvil a la confirmación real de calibración/origen. Una práctica de tres segundos mantenido y tres quieto deja margen, pero no sustituye revisar el resultado.
4. Pulsar X en el origen. Confirmar un punto y orientación de casa. Conducir con RB + A, detenerse y guardar los siguientes puntos con X.
5. En el último punto, soltar RB y centrar la palanca. Esperar la instantánea completa de ruta y dejar libre el tramo directo a casa y el giro.
6. Pulsar LB una vez, con A/B/X/View/Menu sueltos. No hace falta mantener RB. B, otra LB o mover la palanca cancelan.
7. Esperar giro inicial, regreso y alineación final. Al completar quedan referencias/salidas en cero. Medir el resultado físico antes de mover el carrito a mano.

La GUI es opcional para conducir y ejecutar la misión Xbox. Sirve para observar y registrar lo sucedido; no es la memoria principal de los checkpoints ni una fuente de posición inventada cuando falta un sensor.

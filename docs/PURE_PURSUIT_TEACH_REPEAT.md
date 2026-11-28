# Pure Pursuit: enseñar una ruta y repetirla con regreso al inicio

Esta revisión incorpora una misión autónoma con encoders e IMU: recorrer los checkpoints enseñados, volver al primer punto y recuperar la orientación que tenía el carrito al guardarlo. El LiDAR todavía no participa en este control.

El conjunto preparado es **STM32 `autonomous-imu` + ESP32 del carrito v27 (`espnow`) + receptor USB v4 + GUI local actualizada**. Es desarrollo posterior al respaldo `backup-functional-2026-11-25`; no sustituye la evidencia física de ese respaldo. La misión nueva tiene pruebas portables y simulaciones aprobadas; su aceptación sobre el carrito sigue pendiente.

## Arquitectura y referencias

El enlace funciona sin internet:

```text
Xbox ──Bluetooth── ESP32 del carrito ──UART── STM32
                         │                    │
                      ESP-NOW          Encoders + BMI088
                         │                    │
                 ESP32 receptor USB     Pose y control
                         │                    │
                    GUI localhost       PID de cada motor
```

La GUI prepara la ruta y muestra la telemetría. El STM32 calcula la posición, ejecuta la misión y conserva los límites del accionamiento. El ESP32 recibe el mando y transporta órdenes y datos; la computadora no calcula las salidas de motor.

Las coordenadas usan metros en el mismo marco de navegación durante enseñanza, preparación y ejecución: **X hacia el frente del origen, Y hacia su izquierda y giro positivo antihorario**. El cero es local a la sesión. Arrancar una ruta o cambiar entre manejo manual y autónomo no pone la pose en cero.

La distancia procede del promedio de los cuatro encoders. El giro combina sus incrementos con la velocidad angular del giroscopio BMI088, compensada por la calibración. La constante de fusión es 2 s. Se conservan las medidas del equipo: diámetro de rueda de 68 mm, separación entre lados de 200 mm y conversión provisional de 1132.1 cuentas por vuelta. Esto no proporciona posición global ni rumbo magnético y no elimina el error por deslizamiento o deriva del giroscopio.

## Uso desde la GUI y el Xbox

1. Usar la configuración de PCB1 existente, IMU fija al chasis, encoders válidos y calibración IMU completada con el conjunto inmóvil. El receptor extra va solo por USB, con todos sus pines libres. En el carrito, la pila alimenta la NUCLEO con JP2 en EXT. Los nombres COM pueden cambiar: seleccionar el receptor, no el puerto ST-LINK.
2. Abrir la GUI local y conectar el receptor. En **LiDAR → Waypoints**, activar **Grabar X**. Conducir manualmente y pulsar X para guardar cada posición; soltar X entre pulsaciones. El primer punto conserva también su orientación como orientación de regreso.
3. Enseñar una ruta corta, continua y con curvas amplias. Los puntos se recorren en su orden: no son destinos aislados y el programa no busca automáticamente cómo llegar al primero. Guardar la ruta permite conservarla; Importar/Exportar intercambia el archivo JSON.
4. Volver manualmente al primer punto, aproximarse a la dirección del primer tramo y pulsar B para desarmar. Con el carrito quieto, pulsar **Preparar ruta**. Este paso envía la ruta al STM32 y espera sus confirmaciones; todavía no mueve el carrito.
5. Para comenzar, mantener RB con la palanca centrada y A, B y X sueltos. Pulsar **Seguir ruta** en la GUI o dar una pulsación de **LB** en el Xbox. No se pulsa A para iniciar el modo autónomo.
6. Mantener RB durante la misión. Soltar RB, pulsar B, mover la palanca o perder el mando cancela el movimiento. **Detener** también cancela. Una nueva pulsación de LB durante la misión solicita parada; no debe mantenerse desde antes de conectar el mando.
7. Esperar el final: el carrito debe quedar detenido junto al primer punto y orientado como cuando se guardó. Medir el resultado con referencias físicas externas, además de revisar la pose de la GUI.

**Seguir ruta** usa permiso de la GUI: esta envía heartbeat cada 100 ms y debe permanecer visible y conectada. **LB** usa permiso del mando: la misión sigue sin depender de que la pestaña permanezca visible, pero RB, el enlace Bluetooth y la comunicación interna siguen siendo obligatorios. No hay reanudación automática después de parada o fallo; empezar otra vez exige una solicitud explícita y volver a cumplir las condiciones de inicio.

La preparación actual exige estar a no más de 0.15 m del primer punto. Arrancar exige además que la dirección del carrito difiera como máximo 60° de la dirección del primer tramo. Si se conduce manualmente después de preparar, la ruta preparada se invalida y hay que prepararla otra vez. No se transforma una ruta antigua silenciosamente cuando cambia el origen. Un Reset de navegación, recalibración o nuevo arranque invalida su asociación al marco anterior: conservar el JSON no equivale a conservar una localización válida.

Si un archivo no incluye `frame.home_heading_deg`, la GUI ofrece **Fijar orientación inicial**. Debe hacerse con el carrito situado y orientado en el primer punto; no se debe inventar la orientación de regreso.

## Qué hace la misión

| Fase | Acción |
| --- | --- |
| `OUTBOUND` | Sigue los puntos en el orden enseñado mediante Pure Pursuit. |
| `TURNAROUND` | Al llegar al último punto, detiene la traslación y gira hacia el primer tramo de regreso. |
| `RETURN` | Sigue los mismos puntos en orden inverso, avanzando con el frente del carrito. |
| `FINAL_ALIGN` | Cerca del primer punto, se detiene y recupera la orientación inicial guardada. |
| `COMPLETE` | Mantiene referencias y salidas en cero; la misión ha terminado. |
| `FAULT` / `STOPPED` | Cero de comandos y nueva solicitud explícita antes de otra ejecución. |

El regreso no es conducir todo el trayecto en reversa: primero se gira y luego se sigue la ruta invertida hacia delante. Si el último checkpoint ya está a 3 cm o menos del primero, la ruta se considera cerrada: pasa directamente de `OUTBOUND` a `FINAL_ALIGN` y evita dar otra vuelta completa.

El progreso mostrado es distancia recorrida a lo largo de los segmentos de la misión. En una ruta abierta, el total previsto es dos veces su longitud; en una cerrada es una sola vez. El avance de segmento es local y ordenado para evitar saltar de rama cuando una ruta se cruza consigo misma.

Pure Pursuit selecciona un punto adelantado y calcula la curvatura para alcanzarlo. En coordenadas del carrito, con desplazamiento lateral del objetivo `y` y distancia real al objetivo `d`, usa `curvatura = 2·y/d²`. Combina esa curvatura con la velocidad para obtener el giro; después calcula velocidades izquierda/derecha y las convierte a revoluciones por minuto. Cada motor sigue su referencia con su PID existente. La velocidad disminuye en curvas y cerca del final, y la reducción de ambos lados conserva su proporción cuando se alcanza un límite.

Para los giros detenidos se reutiliza el controlador angular con **Kp = 1.5, Ki = 0 y Kd = 0.15**, sin cambiar las ganancias del equipo. Adquiere la condición de espera al entrar en ±0.5° y vuelve a corregir si sale de ±1°. Por eso no se afirma que todo final sea siempre menor de 0.5°: después de adquirir esa banda, puede estabilizarse dentro de la banda de liberación de 1°. El programa exige además 500 ms de reposo observado antes de cambiar de giro a traslación y antes de completar la alineación final.

En el perfil `autonomous-imu`, los PID de rueda arrancan con valores provisionales **Kp = 0.002, Ki = 0.003 y Kd = 0**, usados en las pruebas anteriores de velocidad baja. Se pueden cambiar desde la GUI y esos ajustes se conservan al preparar la misión. El perfil `manual-imu` mantiene sus valores anteriores; el respaldo de manejo manual al 100 % conserva su imagen original.

El final comprueba la distancia real estimada al primer punto, no solo el avance de segmento. El regreso emplea una tolerancia de llegada de 1.5 cm para dejar margen al giro final; la finalización exige estar dentro de 3 cm del primer punto. Las rutas cerradas usan también 1.5 cm al aproximarse a su último punto. Si la posición final queda fuera de 3 cm, se informa fallo en lugar de declarar éxito. Estas son condiciones internas, no precisión física ya demostrada.

## Límites y supervisión actuales

| Parámetro | Valor actual |
| --- | --- |
| Periodo de cálculo | 10 ms; rechaza ejecución inválida o huecos de más de 30 ms. |
| Puntos de ruta | De 2 a 32, con al menos 1 mm entre puntos consecutivos. |
| Coordenadas aceptadas | De −3 a +3 m en X e Y. |
| Longitud de la ruta enseñada | Entre 0.06 y 5 m con la tolerancia normal de 3 cm. |
| Velocidad de crucero | 0.08 m/s inicial; configurable entre 0.02 y 0.12 m/s. |
| Distancia de anticipación | 0.20 m inicial; configurable entre 0.10 y 0.50 m. |
| Referencia por rueda | Magnitud máxima de 45 revoluciones por minuto. |
| Velocidad angular solicitada | Magnitud máxima de 0.6 rad/s. |
| Aceleración de traslación / giro | 0.25 m/s² y 1.2 rad/s². |
| Duty autónomo | Máximo del 25 %, o el límite configurado si es menor. |
| Error lateral del seguidor | Detiene por encima de 0.15 m. |
| Permiso de ejecución | Heartbeat con vencimiento de 300 ms y permiso físico reciente del mando. |
| IMU | Calibrada, válida y con muestra de hasta 30 ms. |
| Sensores de rueda | Los cuatro deben ser válidos; el supervisor verifica su vigencia y respuesta. |
| Falta de avance | 4 s sin al menos 3 mm de progreso. |
| Giro detenido | Máximo 20 s por fase; vigila también mejora angular de 0.5° en 4 s. |
| Misión completa | Máximo 180 s. Admite la ruta solo si `longitud_de_misión / crucero + 20 s ≤ 180 s`. |

El límite manual alto de 330 revoluciones por minuto y 100 % de salida no se aplica al seguidor autónomo. En los tramos Pure Pursuit no solicita marcha atrás ni gira sobre su sitio; si el objetivo queda detrás y no puede seguirse hacia delante, se detiene. Los cambios de sentido de rueda necesarios en las fases de giro conservan la parada y el reposo previo del coordinador de motores.

Parar por fallo, vencimiento, sensor inválido o pérdida de autorización pone los comandos a cero y deshabilita el accionamiento. La supervisión de respuesta y los fallos de driver siguen activos. Esto no convierte el duty en una medida de corriente: la calibración de corriente y los ensayos bajo carga siguen siendo tareas separadas.

## Carga de ruta y telemetría

La GUI usa el protocolo acotado C1. No envía comandos UART arbitrarios:

| Operación C1 | Función |
| --- | --- |
| `PATH_BEGIN` (7) | Abre una preparación con cantidad de puntos, token y marco. |
| `PATH_POINT` (8) | Añade el siguiente punto; exige índices consecutivos. |
| `PATH_CONFIG` (9) | Guarda velocidad y anticipación una vez recibidos los puntos. |
| `PATH_HOME` (12) | Guarda orientación inicial para la alineación de regreso. |
| `PATH_COMMIT` (10) | Verifica cantidad, configuración, orientación y checksum FNV-1a antes de aceptar. |
| `PATH_START` (11) | Inicia únicamente la ruta confirmada del token y marco actuales. |
| `PATH_INVALIDATE` (13) | Invalida la preparación; detiene si esa ruta estaba ejecutándose. |

Los paquetes llevan CRC, sesión del cliente/carrito, identidad de arranque y secuencias. Una ruta confirmada queda inmutable; modificarla exige nueva preparación. Se exige carrito quieto y desarmado para preparar. El STM32 valida también geometría, límites y duración antes de aceptarla. Una confirmación no arma los motores.

A1 confirma cada solicitud. N1 informa pose y estado de navegación. Q1 añade token, marco, checksum, propietario, fase, segmento, objetivo adelantado, curvatura, progreso, distancia restante y orientación inicial. El propietario es 1 para inicio desde GUI y 2 para inicio desde LB. El marco y token permiten detectar que la GUI está viendo una ruta diferente o invalidada.

## Compilación y banco USB separado

Desde la raíz del repositorio, con las herramientas instaladas:

```powershell
python tools/build_firmware.py --target autonomous-imu
powershell -ExecutionPolicy Bypass -File esp32/manual_drive/build.ps1 -Transport espnow
powershell -ExecutionPolicy Bypass -File esp32/espnow_receiver/build.ps1
```

La compilación no carga los procesadores. Antes de programar deben verificarse el perfil, sus recibos de compilación y el dispositivo de destino. La placa extra se usa como receptor en funcionamiento normal; si se convierte temporalmente en puente de programación del carrito, después deben retirarse los cables hacia PCB1 y EN→GND para que vuelva a ejecutar el receptor. Véase [ESP-NOW y USB](ESP_NOW_USB.md).

Existe además el perfil **`pure-pursuit-bench`**, independiente del Xbox y de la GUI inalámbrica. Solo ese perfil acepta texto `PATH` por USB ST-LINK a 230400 baudios. No confundirlo con el perfil de uso `autonomous-imu`, que recibe C1 desde el ESP32 supervisado.

```text
PATH STATUS
PATH CLEAR
PATH ADD 0 0
PATH ADD 0.5 0
PATH CFG 0.08 0.20
PATH HOME 0
PATH START
PATH HB
PATH STOP
```

`PATH HOME` está en grados; `ADD` usa metros y `CFG` usa m/s y metros. `PATH HB` debe repetirse durante la ejecución antes de los 300 ms: una sola línea no mantiene la misión. `PATH ZERO` redefine el origen de forma explícita con el carrito quieto; no forma parte del inicio normal. El script [pure_pursuit_bench.py](../tools/pure_pursuit_bench.py) gestiona heartbeat, parada y capturas; `--status` solo consulta y `--upload-only` prepara sin arrancar. Los registros se guardan por defecto en `captures/pure_pursuit/<fecha-hora>/`, con resumen, registro serie, ruta y CSV cuando hay muestras. El banco USB no prueba el permiso del Xbox ni ESP-NOW.

## Evidencia disponible y validación pendiente

Las siguientes pruebas se ejecutan en la computadora, sin puertos serie ni movimiento físico:

- [pure_pursuit_test.c](../acar_control/tests/pure_pursuit_test.c): geometría, orientación, avance ordenado, límites, cruces, rutas cerradas y paradas.
- [path_mission_test.c](../acar_control/tests/path_mission_test.c): fases, regreso, orientación inicial, reposo observado, histéresis, tiempos y fallos enclavados.
- [route_store_test.c](../acar_control/tests/route_store_test.c): preparación atómica, propietario, marco, orden, checksum y límites.
- [fused_path_test.c](../acar_control/tests/fused_path_test.c): misión con encoders cuantizados y giroscopio, pose conservada al arrancar, fallos de sensores, heartbeat, límite de 180 s y ceros después del final.

Las cuatro suites fueron compiladas y ejecutadas con advertencias tratadas como errores. Las simulaciones incluyen una respuesta de motor de 120 ms y un lado 5 % más débil. Ejemplos de la prueba fusionada:

| Trayectoria sintética | Error estimado al volver a casa | Error angular | Duración |
| --- | --- | --- | --- |
| Recta de ida y vuelta | 0.014 m | 0.413° | 47.38 s |
| Curva de ida y vuelta | 0.014 m | 0.413° | 45.93 s |
| Ruta cerrada, una sola vuelta | 0.012 m | 0.413° | 37.42 s |

**Estos resultados verifican la implementación; no son mediciones del carrito ni acreditan su precisión real.** La prueba física anterior de control angular tampoco sustituye la aceptación de esta misión nueva.

El recibo [validation.json](../Tests/evidence/pure_pursuit_20261127/validation.json) registra la validación final: 54 suites portables, 278 pruebas de GUI y 18 del cliente USB aprobadas. También compilaron los perfiles STM32 de uso, banco USB, manejo manual e inspección LiDAR, el carrito v27 y el receptor v4. Las imágenes y los hashes quedaron respaldados como candidatos separados; no se cargaron procesadores durante estas verificaciones. La inspección visual del editor en una ventana de 1422 × 791 no requirió scroll.

Para validar en el carrito, comenzar con una recta de unos 0.5 m a 0.08 m/s, enseñar dos puntos con X y medir externamente tanto el extremo como el regreso. Registrar al menos tres repeticiones, orientación final, distancia final al primer punto, desvío lateral y cualquier parada. Después probar una curva amplia y una ruta cerrada. En cada etapa comprobar B, soltar RB y pérdida de enlace antes de ampliar la ruta. Guardar el JSON, la telemetría y el video de la misma ejecución.

El 28 de noviembre se cargaron y verificaron el STM32, el carrito v27 y el receptor v4. La calibración IMU aceptó 200 muestras sin rechazos y se recibió telemetría inalámbrica. La primera enseñanza detectó un problema de pausa de captura en la GUI; su corrección y los seis puntos recuperados se documentan en [el registro de recuperación](../Reports/Waypoint_Recovery_20261128/README.md). Ese borrador es parcial y no se ejecutó autónomamente.

Quedan pendientes la aceptación física de la misión, precisión repetida sobre el suelo, escala efectiva de cada rueda, deriva IMU, curvas con deslizamiento y efecto de batería/carga. La navegación actual no evita obstáculos ni usa localización LiDAR. Esas funciones necesitan una integración posterior; una ruta enseñada no constituye por sí misma un mapa de obstáculos.

## Archivos de implementación

El núcleo está en [pure_pursuit.c](../acar_control/pure_pursuit.c); la secuencia de ida, regreso y orientación en [path_mission.c](../acar_control/path_mission.c); la fusión y sus guardas en [fused_navigation.c](../acar_control/fused_navigation.c); y la preparación atómica en [route_store.c](../acar_control/route_store.c). [main.c](../acar_control/main.c) integra propietario, permiso físico, telemetría y salida supervisada. Los límites de la tabla provienen de esos archivos y de [RemoteAutonomyGate.h](../esp32/manual_drive/RemoteAutonomyGate.h).

La geometría de Pure Pursuit sigue el informe primario de [R. Craig Coulter, CMU-RI-TR-92-01](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf), expresada con los ejes locales indicados arriba.

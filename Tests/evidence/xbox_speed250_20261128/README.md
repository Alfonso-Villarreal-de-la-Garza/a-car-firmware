# Xbox: regreso directo a 0.25 m/s

**Estado: `LOADED`, carga y arranque verificados; prueba física de velocidad pendiente.** El usuario pidió un crucero de 0.25 m/s. Esta versión sustituye la preparación de 0.12 m/s, que se conserva en el commit `e98de4e` y [su evidencia](../xbox_speed120_20261128/README.md), pero nunca se cargó. Todavía no se ha validado el movimiento del carrito a 0.25 m/s.

El conjunto cargado ahora es STM32 fuente `6e4bef91a4e9d266b60c3facae0817d2e4a6ff9bc1802101ba669f5678978ede` + ESP32 del carrito **32**, con crucero Xbox solicitado de **0.25 m/s**. Su [recibo de carga y arranque](deployment.json) confirma los hashes del STM32 y del ESP32. El conjunto anterior de 0.08 m/s permanece documentado en [su recibo](../xbox_long_routes_20261128/deployment.json); los respaldos y la línea funcional del 25 de noviembre se conservan.

## Alcance del cambio

| Elemento | Candidato de 0.25 m/s |
| --- | --- |
| Activación | Solo cierre Xbox iniciado con LB, desde el último checkpoint al primero y después alineación con la orientación inicial. |
| Política explícita | `PURE_PURSUIT_POLICY_XBOX_FAST`; el valor cero sigue siendo `LEGACY`. |
| Crucero solicitado | 0.25 m/s; puede reducirse por curvatura y al acercarse a casa. |
| Referencia de rueda | Hasta 90 revoluciones por minuto de magnitud. Con ruedas de 68 mm, 0.25 m/s rectos requieren aproximadamente 70.2 revoluciones por minuto. |
| Límite de salida | 45 % exclusivamente en el cierre Xbox autorizado. No es una salida mínima ni una medición de corriente. |
| Fricción estática | kS provisional de 0.14, sumada antes de saturación y antiwindup cuando la referencia es distinta de cero; el PID puede cancelarla. |
| Ganancias | Se heredan las ganancias configuradas; este cambio no ajusta Kp, Ki ni Kd. |
| Traslación y giro | Rampas de 0.25 m/s² y 1.2 rad/s²; giro máximo 0.6 rad/s. |
| Llegada y orientación | Aproximación de 1.5 cm; final dentro de 3 cm estimados. El ángulo adquiere espera en ±0.5° y vuelve a corregir al superar ±1°. |
| Ruta larga | 32 puntos; coordenadas ±100 m por eje; polilínea enseñada de hasta 200 m; cierre directo de hasta 100 m. |
| Tiempo de misión | `max(180 s, 1.25 × distancia_directa / crucero + 40 s)`, redondeado hacia arriba al milisegundo; techo 1800 s. |

Los perfiles anteriores **PATH y giro angular** mantienen **45 revoluciones por minuto y salida del 25 %** en su actuador autónomo; Pure Pursuit conserva su crucero por defecto de **0.08 m/s**. El comando **C1/PATH_CONFIG** de banco conserva 0.02–0.12 m/s, coordenadas ±3 m, ruta de 5 m y contrato de 180 s. La prueba anterior de distancia de un metro conserva sus propios límites de 0.15 m/s y salida del 35 %, sin cambios. El control manual conserva su comportamiento y sus límites anteriores. El perfil rápido no se habilita por observar una referencia alta ni por recibir un comando C1 antiguo: requiere la misión Xbox correspondiente.

La tolerancia angular corresponde a la alineación final de la misión. Después de declarar `COMPLETE`, las referencias quedan en cero; no se mantiene una corrección angular activa indefinidamente.

No cambian los permisos ni las paradas: B, segunda LB, movimiento de palanca, pérdida del mando, vencimiento del enlace, sensor inválido o fallo de motor detienen la misión. Se mantienen la espera de reposo observado de 500 ms, la supervisión de respuesta del motor de un segundo, la falta de avance de cuatro segundos, los límites de tiempo de giro y las guardas Bluetooth/ESP-NOW. No hay reanudación automática.

## Compatibilidad de telemetría

Este conjunto requiere **ESP32 del carrito versión 32**, cuyo formato N1 admite referencias observacionales de ±90000 milirrevoluciones por minuto. N1 no concede permiso de accionamiento; ese permiso continúa ligado a la política y al propietario de la misión en el STM32. Q1 y el protocolo de rutas no cambian. El **receptor USB versión 4** continúa siendo compatible y no necesita una carga nueva. La GUI es compatible con los nuevos valores; sus funciones antiguas C1 no adquieren el perfil rápido.

La carga aún pendiente debe contemplar STM32 y ESP32 del carrito como conjunto. No se presenta la ampliación del parser N1 como un cambio de límites del manejo manual o de las pruebas anteriores.

## Verificación de software completada

Las tres pruebas focales nativas del núcleo pasaron con `-Wall -Wextra -Werror`: geometría Pure Pursuit, fases/presupuesto de misión y navegación integrada. Verifican rechazo de 0.25 m/s o 90 revoluciones por minuto en política legacy, límites y rampas del perfil Xbox, parada al completar y ausencia de reinicio implícito. También pasaron las pruebas focales del actuador y la integración de navegación ejecutadas por el coordinador.

La validación completa terminó: **cuatro perfiles ARM sin advertencias** (`autonomous-imu`, `manual-imu`, `heading-bench` y `pure-pursuit-bench`), ESP32 del carrito **32 compilado y preflight aprobado**, **59 suites nativas**, **311 pruebas Node de GUI** y **11 comprobaciones visuales**. Las capturas a 1280×720 y 1440×900 fueron revisadas por el coordinador, sin desbordamiento ni necesidad de scroll. Las fuentes permanecieron iguales durante las comprobaciones; no se accedió a hardware ni se realizó una carga.

El [resumen de validación y hashes](software-validation.json) referencia los recibos finales de software y conserva su estado histórico `NOT_LOADED`, correspondiente al momento anterior a la carga. No representa el estado actual de despliegue, registrado por separado en `deployment.json`. La fuente STM32 es `6e4bef91a4e9d266b60c3facae0817d2e4a6ff9bc1802101ba669f5678978ede`; HEX autónomo `82067472062eb9f70eb5d71c990eb3539a32f90a78ccf22f4b96ef963b2d02f6`. La aplicación ESP32 32 es `2b95063be4336eff5224c4b7463b3237a859a13daf4f609e81911a78e37f513a`, con bundle de fuentes `5994d064d1f87f1bf2a474067e8f28d1e9c3c6df655eef5186ec9be2e73ee6be` verificado antes/después. El preflight comprobó las 43 fuentes y el alcance de escritura previsto; por sí solo no constituye una lectura de la placa ni prueba de carga.

El retorno **sintético de 10 m** a 0.25 m/s terminó en **51.73 s**, con **0.014 m de error de posición y 0.415° de error angular del modelo**, y referencias en cero al finalizar. El modelo incluye respuesta de motor de 120 ms y un lado 5 % más débil. Estos resultados verifican software; no son una medición del carrito ni una promesa de precisión o velocidad física.

Fuentes de las pruebas: [pure_pursuit_test.c](../../../acar_control/tests/pure_pursuit_test.c), [path_mission_test.c](../../../acar_control/tests/path_mission_test.c) y [fused_path_test.c](../../../acar_control/tests/fused_path_test.c). Ejecutables focales en `build/pure-pursuit/integration/pure-pursuit-fast.exe`, `path-mission-fast.exe` y `fused-path-fast.exe`. Los recibos completos permanecen bajo `build/xbox-route/speed250-verification`; sus rutas y SHA-256 están inventariados en el resumen enlazado.

## Carga y arranque verificados

Se cargó y verificó el HEX STM32 `82067472…`. En el ESP32 se escribió solamente la aplicación en `0x10000`, con hash `2b95063b…` verificado; los SHA-256 de NVS antes y después coinciden exactamente (`8d40e38b…`). El recibo publicado contiene hashes y resultados, sin volcado de memoria ni credenciales.

Después de RESET del ESP32 se observó **versión 32, sesión 2966301825, ESP-NOW listo y manejo desarmado**, con un D1 del STM32 boot **3351522676**. Por separado, la captura COM8 tomada después de cargar el STM32 y **antes de ese RESET del ESP32** contiene 25 tramas de control de la fuente esperada: estado 0, fallos de motor 0, fallos de driver 0, cuatro mediciones válidas y duty cero en las cuatro salidas. Se conservan esos alcances temporales; no se presenta como una captura simultánea de todo el conjunto después de RESET.

Después de restaurar el ESP32 extra como receptor, el [ensayo inalámbrico de arranque](wireless-startup.json) registró **28 envolturas JSON válidas en seis segundos, sin registros inválidos**, con ESP32 32/sesión 2966301825 y STM32 boot 3351522676. Las cuatro velocidades y salidas permanecieron en cero, con fallos y drivers en cero, máscara de medición válida 15 y ruta vacía. Esto comprueba recepción inalámbrica en reposo; no se atribuye una comprobación independiente de CRC.

La velocidad real de 0.25 m/s, las paradas durante movimiento y las repeticiones con distancia externa medida continúan pendientes. Cargar y observar el arranque desarmado no valida todavía ese desempeño físico.

## Resultado físico anterior que continúa abierto

En el [ensayo de unos 9.71 m estimados](../xbox_10m_trial_20261128/README.md), el usuario confirmó que el ángulo coincidió cualitativamente con el inicial, pero reportó **unos 50 cm de desplazamiento longitudinal |X| y aproximadamente cero en Y**. El signo y el método de medición no están confirmados; la distancia de ida no se midió externamente. La GUI declaró la misión completada y mostró una posición estimada cercana a casa, pero esa estimación no sustituye el resultado físico.

El perfil de velocidad no corrige ese error de posición. No se ha cambiado la escala de odometría basándose solo en los 50 cm ni se atribuye el resultado a una causa todavía no comprobada. La precisión física y la repetibilidad siguen pendientes de ensayos medidos.

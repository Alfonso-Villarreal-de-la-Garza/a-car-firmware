# Estabilización de ESP-NOW — candidato 35 / receptor 5

## Estado y alcance

**Seguimiento al 30 de noviembre de 2026: receptor USB 5 y carrito ESP32 35 cargados y verificados. La ventana de un minuto con Xbox conectado e inmóvil aprobó todos los criterios medidos; también se comprobaron entradas durante 30 segundos y la GUI con una orden PID de los mismos valores.** La ventana con Xbox apagado conservó dos pausas de entrega al host y expiraciones, por lo que no se declara una aprobación general del enlace. Quedan calibración IMU y prueba de movimiento larga. Pasaron 63 suites portables, replay grabado, 333 pruebas GUI y los preflight de ambos binarios.

El receptor identificado es `08:d1:f9:a3:95:98`, ahora enumerado por Windows como COM10, a 230400 baudios. COM9 fue el puerto de las capturas previas; el puerto puede cambiar al reconectar. El carrito conserva el STM32 autónomo r3 ya cargado. Este trabajo modifica el transporte y su observación; no modifica PID, navegación, tolerancias ni autorización de motores.

Los recibos locales `build/espnow-stability-20261129/receiver-v5-deployment-20261130.json` y `car-v35-deployment-20261130.json` acreditan las dos escrituras. `off-on-acceptance-20261130.json` registra las ventanas pasivas y su recomputación independiente. El [resumen público con métricas y gráfica](../Tests/evidence/espnow_stability_20261130/README.md) conserva los resultados y sus límites, sin registros crudos, credenciales ni contenidos NVS. El estado de preparación anterior permanece en `session_state.json`; no debe confundirse con una comprobación física posterior.

## Problema medido antes de la corrección

Una captura pasiva de 60 segundos con el carrito detenido recibió 196 sobres completos: 183 cohortes nuevas de ruedas y 13 repeticiones. La medición usa tiempos monotónicos de recepción USB, comprobados contra los offsets de los bytes originales; no usa el reloj del STM32 como sustituto del tiempo de llegada.

| Medida previa | Resultado observado |
| --- | --- |
| Publicaciones completas distintas | 196; aproximadamente 3.314 por segundo. |
| Separación entre publicaciones | Percentil 95: 649.8 ms; máxima: 1464.3 ms. |
| Cobertura del plazo real core/ruedas de 1000 ms | 82.705 %. |
| Cobertura de la retención visual PID de 5000 ms | 100 %. |
| Tiempo cumpliendo el predicado observacional de configuración de 600 ms | 4.604 %. |

Los porcentajes anteriores corresponden a los 58.835 segundos entre el primer y el último sobre aceptados. El inicio y la cola completa de esa captura histórica no quedan certificados. Retener números cinco segundos puede ocultar pausas de recepción; no renueva la vigencia necesaria para configurar el controlador. El predicado de 600 ms no demuestra autorización ni envío de comandos.

Los controles aceptados en esa ventana estaban detenidos, con cuatro encoders válidos y sin fallas de motor o driver. Es una captura distinta de la ventana activa de 20 segundos del ensayo corto, cuya separación máxima entre sobres fue 8.937 segundos. No se combinan ambas como si fueran una sola prueba.

Los contadores de paquetes aumentaban aunque llegaran pocas publicaciones completas. El transporte anterior enviaba todo el JSON junto: unas 11 piezas en el caso observado y hasta 19 en la prueba de tamaño máximo. Si faltaba una pieza o el emisor abandonaba la publicación, el receptor no podía entregar el JSON. Una secuencia posterior reemplazaba la incompleta sin aumentar necesariamente el contador genérico de rechazo. Los contadores disponibles no distinguen por sí solos pérdida de radio y aborto del emisor.

Análisis y fuentes originales locales: `baseline_receiver.json`, `baseline_analysis.json` y `historical_active20.json` dentro de `build/espnow-stability-20261129/`. Los registros USB completos permanecen locales.

## Corrección implementada

El envío de telemetría pasa de difusión a **unicast al receptor identificado**. El callback confirma el resultado MAC, sin demostrar por sí solo que la aplicación reconstruyó el mensaje. Se conserva un único envío pendiente y la cuarentena de un callback tardío: otro paquete no puede apropiarse de su resultado. Los callbacks mantienen trabajo acotado; el formato y la publicación se procesan fuera de ellos. Estas restricciones siguen las recomendaciones de [ESP-IDF 4.4.7 para ESP-NOW](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/network/esp_now.html).

El JSON se divide en publicaciones independientes, conservando `schema: 1`, el framing ACN1 y sus CRC:

| Familia | Contenido |
| --- | --- |
| `core` | Las cuatro ruedas, cuentas/control/PID de la misma muestra, estado manual e identidad de arranque. |
| `navigation` | Pose P1, N1/Q1 coherentes, giro IMU, captura X y confirmaciones de comandos, con sus edades originales. |
| `route` | Ruta completa y metadatos de su revisión, sin reconstruir puntos desde el historial de X. |
| `status` | Diagnóstico, estado de red y contadores observacionales de radio. |

Un selector estructural acotado copia los campos del JSON generado localmente, sin reescribir valores ni tiempos. No es un parser para entradas arbitrarias de red. La prueba de anchos máximos produjo 1101 bytes para core y 964 para una ruta de 32 puntos, como máximo seis fragmentos cada una. Estos tamaños son resultados de fixtures de software, no mediciones de la radio.

El planificador usa ranuras de 100 ms: core ocupa ranuras alternas y navegación las restantes, con sustituciones ocasionales por ruta o estado. El intervalo nominal de core es 200 ms; las sustituciones no son consecutivas y dejan como máximo 400 ms nominales entre intentos de navegación. Un cambio de ruta recibe prioridad; los cambios continuos tampoco pueden excluir indefinidamente el estado. No hay cola de publicaciones históricas ni ráfaga para recuperar ranuras perdidas. Estos plazos describen intentos programados, no garantizan entregas por radio.

## Vigencia y protecciones conservadas

- El presupuesto de envío permanece en 100 ms y el ensamblador receptor en 150 ms. No se amplían para aparentar continuidad.
- Cada familia conserva sesión, secuencia y edades originales. La edad adicional de recepción y serialización sigue contribuyendo a la vigencia de la GUI.
- Solo un core válido y enviado registra un eco utilizable por comandos. Navegación, ruta y diagnóstico no renuevan el core ni su contexto de configuración de 600 ms.
- N1/Q1 se publican juntos únicamente si coinciden arranque, marco, secuencia y tiempo del STM32. No se cambia el tiempo de una trama antigua para fabricar coincidencia.
- Duplicados, sesiones retiradas, datos inválidos y registros vencidos no renuevan plazos. Las lecturas independientes mantienen sus propios validadores.
- El manejo Xbox, las comprobaciones Bluetooth y la cancelación de búsqueda clásica se conservan. El ahorro de energía del carrito no se fuerza a `WIFI_PS_NONE`: ese ajuste provocó un reinicio de coexistencia en la revisión 21, según la evidencia histórica del proyecto.
- El receptor añade contadores de ensambles reemplazados o vencidos, paquetes vencidos en cola y duración del ensamblado. Los contadores por familia y abortos permiten separar problemas antes invisibles.

El STM32 no requiere recarga. Su identidad permanece asociada al binario r3 verificado con fuente `c4d6fb3bbaf9a41d32d6b2a10c78e850aecf07b7d2acdbd5ebfb9f02bb19df37`. El inventario amplio de su builder incluye headers compartidos no usados por ese MCU; modificar el protocolo ESP-NOW puede cambiar el fingerprint del árbol actual sin cambiar el firmware que está ejecutando. El recibo archivado de r3 se conserva como identidad de la imagen cargada.

## Verificación de software y artefactos

Pasaron 63 suites portables, replay y 333 pruebas GUI. Las ocho pruebas GUI nuevas usan los consumidores reales para comprobar familias independientes, expiración del core, comandos de 600 ms, N1/Q1, CRC, sesiones, replays y edades. El lote portátil comprueba selector, límites, planificación, ensamblado y contadores. Esto no acredita continuidad física ni actuación de motores.

Recibos locales, dentro de `build/espnow-stability-20261129/`:

- `host-tests/results.json`: lote completo y estabilidad de sus fuentes.
- `targeted-family-tests.json`: pruebas específicas y hashes de la implementación.
- `car-v35-preflight.json` y `receiver-v5-preflight.json`: compilación, fuentes estables y distribución de memoria.
- `car-v35/manual_drive.ino.bin`: aplicación del carrito; SHA-256 `cfe80baf41eec18829257513891ecb25305585618df5450b69166f616c95880f`.
- `receiver-v5/espnow_receiver.ino.bin`: aplicación del receptor; SHA-256 `afffd036349c8fca5ac1b0ca8c4c62e058c45219f42060252e04f06d2afb1364`.

La política de carga es escribir únicamente la aplicación, después de identificar placa, flash y partición activa. Los contenidos privados de NVS no se incluyen en el repositorio ni en el paquete candidato.

El 30 de noviembre se escribió y verificó la aplicación del receptor en `0x10000`, con SHA-256 `afffd036349c8fca5ac1b0ca8c4c62e058c45219f42060252e04f06d2afb1364`. El log conserva «Hash of data verified» y «Staying in bootloader». No se escribió bootloader, tabla de particiones ni otadata. El rango de escritura de aplicación no se solapa con NVS (`0x9000`–`0xe000`).

La comparación NVS del receptor tiene una limitación: el hash base se leyó el 29 de noviembre, no inmediatamente antes de esta escritura. Ese hash (`4cd702…`) difiere de la lectura posterior del 30 (`dd84ce…`). Sin una base inmediata no puede atribuirse el cambio a esta escritura ni afirmarse conservación byte por byte; pudieron intervenir encendidos o ejecución previa del receptor 4. No se restaura la copia antigua ni se publica su contenido.

El carrito identificado como `8c:8c:29:b2:a0:e8` tiene 8 MB de flash y conservó la distribución de particiones comprobada antes de escribir. Se cargó únicamente su aplicación en `0x10000`, con el SHA-256 `cfe80baf41eec18829257513891ecb25305585618df5450b69166f616c95880f`, y el log confirmó la verificación. En este dispositivo sí se hicieron lecturas inmediatas de NVS antes y después de la misma escritura: ambas tienen SHA-256 `616fe685591d126e0808f108133f84c4d1b60feabeeb8527fac0b651dda4acff`. Esto confirma conservación byte por byte durante esa carga, antes de ejecutar la aplicación nueva; no es una prueba de reconexión del mando. Los contenidos de NVS permanecen privados.

## Arranque observado y aceptación parcial

Tras un reinicio normal del ESP32 extra, la captura breve solicitada de siete segundos contiene JSON real con `esp_version: 35` y las familias core, navegación, ruta y estado. El recibo `startup-runtime-20261130.json` valida 63 sobres. Esa captura no tiene marcas monotónicas de recepción del host: acredita presencia y contenido, sin medir separaciones de llegada ni cobertura de plazos.

Las dos capturas posteriores tienen tiempos monotónicos de finalización de línea en `Serial.Read`, cotejados con bytes, offsets e identidad. La recomputación independiente reproduce los análisis guardados. Los tiempos describen entrega a la aplicación del host, no llegada RF ni latencia extremo a extremo.

| Condición pasiva | Sobres válidos / inválidos | Core: p95 / máximo entre llegadas | Vigencia core de 1000 ms desde el primer core | Resultado |
| --- | ---: | ---: | ---: | --- |
| Xbox apagado, 60.007 s de lectura | 544 / 0 | 247.9 / 925.0 ms | 98.558 % | Conserva fallo por expiración. |
| Xbox conectado e inmóvil, 60.012 s de lectura | 544 / 0 | 246.2 / 252.5 ms | 100 % | Aprobada para esa condición y ventana. |

Con Xbox apagado hubo dos pausas de entrega al host de 833.9 y 818.6 ms. Al reanudarse llegaron publicaciones consecutivas juntas. No hubo nuevos fallos/abortos/timeouts del emisor ni descartes/rechazos del receptor en las ventanas observadas. El patrón respalda buffering en serial/USB/host; estos datos no separan driver USB, planificación del host y colector. Aun así, las expiraciones de producción permanecen registradas: no se excluyen para aprobar el ensayo.

Las ventanas desde el primer core disponible hasta el final real medido fueron 59.773 s y 59.935 s. La retención PID de cinco segundos cubrió ambas ventanas; el predicado observacional de configuración de 600 ms estuvo disponible el 33.544 % y el 40.028 % desde la primera publicación, respectivamente. Son plazos distintos y no acreditan autorización ni ejecución de comandos. Un intervalo de llegada menor de 1000 ms tampoco garantiza vigencia: también cuenta la edad de la fuente.

En las dos ventanas el control permaneció desarmado, con cuatro encoders válidos, cero fallos observados y salidas/velocidades en cero. Pose e IMU pasaron CRC pero no estaban calificadas/calibradas para navegación; su ausencia como lecturas utilizables no se toma como fallo de radio.

La comprobación posterior de entradas Xbox duró 30.008 s: 271 sobres válidos consecutivos, máximo de 169.8 ms entre publicaciones y de 251.0 ms entre core, sin expiración desde el primer core. Los diagnósticos HID recientes y el cambio entre palanca centrada y no centrada acreditan actividad; el registro no incluye ejes analógicos individuales. El contador `rejected` del receptor aumentó en uno, sin sobres entregados inválidos, saltos de publicación, descartes de cola/USB ni fallos nuevos del emisor. La causa de ese rechazo puntual queda sin identificar. El análisis genérico conserva su resultado falso por exigir al menos 45 s: no se cambió ese umbral para aprobar la comprobación intencional de 30 s.

La GUI recibió por COM10 las cuatro ruedas/PID válidos. Su exportación contiene 426 sobres válidos y confirma una orden de los mismos valores LF (`Kp=0.002`, `Ki=0.003`, `Kd=0`): A1 con CRC válido y estado 0, seguido de un core coherente con los bits float32 esperados. Esto comprueba el recorrido GUI → receptor → carrito → STM32 → telemetría en RAM; no acredita ajuste nuevo ni persistencia tras reinicio. La exportación GUI solo tiene tiempos globales, sin llegadas individuales, por lo que no se usa para aceptación temporal. El recibo `GUI-smoke-input-20261130.json` conserva estas comprobaciones y la incidencia de rechazo.

## Comprobaciones pendientes

1. Repetir o aislar las pausas de entrega del host observadas con Xbox apagado, conservando el ensayo original. La retención de cinco segundos no sustituye la vigencia real core/ruedas de 1000 ms. Conservar también el rechazo puntual de la ventana de entradas como incidencia pendiente.
2. Calibrar la IMU con el montaje fijo y comprobar la validez de pose antes de navegar.
3. Solo después, preparar una recta larga despejada y el tramo de regreso, marcar externamente inicio y distancia y probar el perfil autónomo al 80 %. Registrar referencia, velocidad medida, rumbo, fases y parada B. El 80 % representa una referencia máxima de 264 revoluciones por minuto, aproximadamente 0.94 m/s nominales; no demuestra que se alcance ni equivale a duty fijo.

La comprobación de entradas y GUI está documentada con su propio recibo; el resultado de la recta tendrá otro. La figura corta previa confirmó un cierre funcional aproximado, pero no valida velocidad máxima, precisión larga ni evitación de obstáculos.

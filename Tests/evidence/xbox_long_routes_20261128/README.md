# Candidata 31: rutas largas

**Estado actual: imágenes cargadas y verificadas, con arranque confirmado; prueba física de recorridos largos pendiente.** El único cierre físico completado documentado corresponde al conjunto anterior ESP32 30, STM32 fuente `e47654bf89daadab738c0cd2aa12b5019d08f76194389ccc41f79401f1cbaf27` y receptor USB 4. Ese resultado se conserva como evidencia separada; no demuestra navegación física de 50 m.

| Contrato candidato | Valor |
| --- | --- |
| Checkpoints en RAM | 32 |
| Coordenadas por eje | −100 a +100 m |
| Polilínea enseñada | Hasta 200 m |
| Cierre directo último→primero | Hasta 100 m |
| Velocidad de crucero | 0.08 m/s |
| Aporte estático kS | 0.14, solo cierre Xbox, antes del PID/saturación; sin mínimo de duty obligatorio |
| Salida autónoma | Hasta 25 % |
| Presupuesto de tiempo | `distancia / velocidad × 1.25 + 40 s`, redondeado hacia arriba; mínimo 180 s y rechazo sobre 1800 s |

**180 s son 3 minutos; 1800 s son 30 minutos.** Las protecciones de mando/enlace, sensores, respuesta de motores y falta de avance siguen activas. La extensión es del cierre Xbox; C1/PATH y el HomeReturn anterior conservan 3 m por eje, 5 m enseñados y 180 s.

## Carga y arranque verificados

[deployment.json](deployment.json) es una copia exacta del recibo saneado de carga. Confirma el HEX STM32 `18af47e3…` y la aplicación ESP32 31 `e3cd6e97…`, escrita en `0x10000`. Los SHA-256 de NVS antes y después coinciden exactamente; esta carpeta solo contiene los hashes y el resultado, no una imagen NVS.

El arranque observado mostró ESP32 31 en ESP-NOW listo/desarmado, sesión `4070748453`, con respuesta manual del STM32. La identidad STM32 corresponde a la fuente `e7fd42b7…`; sus 24 muestras de control reportaron estado 0, fallos de motor/driver 0, máscara válida 15 y las cuatro salidas en cero. Es una comprobación estática de arranque anterior a la restauración del receptor y al nuevo ciclo de alimentación; no valida navegación física ni movimiento.

El paquete `build/backups/xbox-long-routes-candidate-20261128_104415_315206Z` registra `candidate31_images_flashed_startup_verified`. Conserva las revisiones, imágenes y evidencia, sin reemplazar el respaldo del primer cierre ni la línea funcional del 25 de noviembre.

**El estado `NOT_LOADED` de [software-validation.json](software-validation.json) permanece intacto como recibo histórico de la validación previa a la carga.** La carga real posterior se documenta por separado en `deployment.json`; no se reescribe la historia de las pruebas sin hardware.

## Validación de software

| Comprobación | Resultado y alcance |
| --- | --- |
| Cuatro perfiles ARM | `autonomous-imu`, `heading-bench`, `pure-pursuit-bench` y `manual-imu`: compilan sin advertencias, ninguno cargado durante estas verificaciones |
| Pruebas del host | 59 suites nativas y 310 pruebas Node de GUI aprobadas; 196 huellas de código sin cambios durante la ejecución |
| ESP32 31 | Compilado; preflight local aprobado, con 43 fuentes verificadas antes/después y plan de escritura que excluye NVS `0x9000–0xe000` |
| GUI real en Chrome sin interfaz | 11 comprobaciones con datos sintéticos; 1440×900 y 1280×720 sin scroll general ni interno del visor, sin acceso a hardware |
| Cierre sintético de 50 m | 653.46 s, error estimado simulado de 0.014 m y 0.416°; **no es validación física** |

El preflight ESP32 comprueba archivos, hashes, cabeceras y direcciones previstas. **No abre puertos, no carga la placa ni comprueba el contenido real de NVS o el resultado de una escritura.** El receptor 4 mantiene compatibilidad y no requiere una modificación para esta extensión.

La GUI sigue siendo un visor blanco sin edición/inicio de rutas. Muestra N/32 puntos realmente confirmados, rechazos X específicos y el último diagnóstico observable de LB. Conserva avisos durante pausas de telemetría sin autorizar movimiento. Si falta `boot.esp_version` o es menor que 31, avisa que el firmware está pendiente de actualizar. Ajustar vista incluye al robot reciente; la cámara ampliada de Waypoints no cambia el zoom propio de LiDAR.

Los resultados visuales y capturas permanecen en `build/xbox-route/long-routes-final-verification/gui-browser/`. La leyenda inferior roza ligeramente el marcador de inicio a 1280×720; no se encontraron controles ocultos ni desbordamientos. Las fuentes públicas no se modificaron durante esa comprobación.

## Identificación y respaldo

- STM32 candidato `autonomous-imu`: fuente SHA-256 `e7fd42b77fe2c31d77801aabc1713e0bf2624f97ba7fd88c20a2b6f0a380a71f`.
- HEX candidato: SHA-256 `18af47e35c8be4c1f51f93d125bd8f6af64633cbdb563da2fad8c5b9ef5f294c`.
- Aplicación ESP32 31: SHA-256 `e3cd6e97a3e7d73a897cf7a7475a98799cf9d57784fb6b94d1e7e705afc77d9c`.

La revisión del primer cierre `47a4affa2472fb69d5ce61e547d181a1c5c07599` y `build/backups/xbox-first-return-candidate-20261128_100126Z` se conservan. La línea `backup-functional-2026-11-25` permanece intacta. El Ki = 0.006 del ensayo anterior y la ruta son volátiles; el Ki inicial persistente sigue siendo 0.003.

La carga y el arranque ya se verificaron. Los recorridos físicos de más de 50 m, medición externa de posición/orientación, repeticiones y recuperación R tras fallo real siguen pendientes. Un único cierre corto completado no acredita precisión estadística ni eficacia para todas las rutas.

[software-validation.json](software-validation.json) reúne rutas y SHA-256 de las fuentes de evidencia, recuentos, binarios y alcance de cada comprobación. No se copiaron logs masivos, imágenes NVS ni archivos personales a esta carpeta.

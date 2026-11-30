# Perfil autónomo Xbox: referencia del 80 %

**Seguimiento corto r3 del 29 de noviembre: finalización confirmada por el equipo, telemetría parcial.** La figura nueva de cuatro puntos terminó con un desfase físico reportado de aproximadamente 1–2 pulgadas (2.54–5.08 cm). No se informó el ángulo físico final. La prueba larga, las 264 revoluciones por minuto y 0.94 m/s físicos siguen sin validarse; esos valores son referencias del perfil, no resultados de este ensayo.

La [evidencia del seguimiento corto](physical_short_20261129/README.md) contiene las ventanas observadas `RUNNING` (10 cuadros) y `COMPLETE` (11), sin fallas observadas y con salidas finales cero. Solo se acredita telemétricamente un checkpoint; hay intervalos entre publicaciones de hasta 8.937 segundos, un hueco de grabación de 62.989 segundos y un salto máximo de 63.77 segundos entre muestras STM32. No se demuestra el recorrido completo. La primera estimación `COMPLETE` está a 16.03 mm del origen y −0.212° del ángulo guardado; es un resultado interno, separado de la observación física aproximada del equipo. El primer intento del día, cancelado con B antes de un obstáculo, no tuvo captura GUI y se mantiene separado de esta figura nueva.

La [primera evidencia física](diagnostic_stop_01/README.md) documenta dos peticiones LB que terminaron detenidas durante la alineación. El despacho SysTick aplicó al propietario autónomo Xbox una política USB de diagnóstico incompatible con el límite PID 0.85. Las muestras disponibles no mostraron movimiento ni fallas de driver o motor. La corrección distingue propietarios y aplica el techo real de giro de 0.30 rad/s, manteniendo guardas. Pasó 62 suites portables, replay y 325 pruebas GUI; los cuatro perfiles ARM compilaron sin advertencias. El respaldo aceptado de la figura anterior permanece intacto y no se sustituye con esta captura parcial.

El recibo actual [loaded_verification.json](loaded_verification.json) corresponde a r3 y conserva la relación con r2; [loaded_verification_r2.json](loaded_verification_r2.json) retiene intacto el recibo inicial de carga y reposo. La escritura r3 fue verificada y su captura de 29 cuadros mostró control desarmado, fallas cero, validez 15 y duty cero. El contador UART acumulado se mantuvo en 1, sin fallos de rearmado. No se afirma que ese contador sea cero. ESP34 y receptor 4 no cambiaron. Esos recibos mantienen su alcance anterior al seguimiento físico; no se reescriben como prueba de ruta o velocidad.

La [guía de implementación y prueba](../../../docs/XBOX_ADAPTIVE_SPEED_80.md) describe los límites, alcance y medición externa. Las ganancias, tolerancias y guardas se conservaron. ESP34 y STM32 fueron escritos y verificados; la memoria de emparejamiento permaneció idéntica. Receptor USB 4 conservado.

La validación inicial pasó 61 suites portables, replay grabado y 315 pruebas Node GUI con fuentes estables. Se mantiene además el ensayo histórico de recuperación de integral con su configuración anterior para distinguirlo del perfil nuevo. Los resultados de modelos no sustituyen la prueba sobre el piso.

Los binarios exactos, hashes y archivos de captura se inventarían en los recibos JSON contiguos. Las grabaciones físicas completas y el contenido de NVS permanecen locales; los archivos privados de NVS no se incluyen en repositorios ni paquetes de código.

## Registro y respaldo histórico del primer candidato cargado

Después de añadir el registrador USB, pasaron las 325 pruebas Node completas de la GUI y la comprobación de sintaxis. Esta verificación posterior complementa el lote inicial de 61 suites portables, replay y 315 pruebas GUI; no se recompiló el receptor ni cambió el código de MCU durante este añadido.

La captura comienza al conectar USB y conserva las líneas realmente recibidas del receptor, normalizadas a LF. Se descarga en «Más opciones → Guardar captura de prueba». El máximo es 32 MiB o 250 000 líneas; al alcanzarlo se detiene el registro y la telemetría continúa. Una conexión USB nueva reemplaza la captura anterior: guardar antes de recargar o reconectar. Descargar o desconectar conserva la captura de la sesión.

El recibo inicial `Tests/evidence/xbox_speed80_20261128/loaded_verification_r2.json` relaciona los binarios escritos y el arranque desarmado anteriores al bloqueo. Los recibos originales de compilación conservan «not_loaded» porque preceden a la escritura. La evidencia de carga no acredita operación autónoma ni precisión física.

Respaldo local inmutable histórico: `build/backups/xbox-speed80-loaded-20261129_053438_371258Z`. Se conserva sin sobrescribir como imagen del candidato r2 que luego se detuvo, con fuentes y recibos exactos; no debe tratarse como versión funcional aceptada. Credenciales privadas y contenido NVS excluidos. El respaldo físico anterior sigue intacto.

## Respaldo corregido r3

Respaldo inmutable anterior al seguimiento físico: `build/backups/xbox-speed80-guard-r3-loaded-20261129_054714_789573Z`. Conserva cuatro perfiles ARM r3, ESP34 y receptor 4 sin cambios, 173 entradas exactas ARM, GUI actual y resultados del lote de 62 suites y 325 pruebas GUI. Su estado histórico de repetición pendiente se conserva; el seguimiento corto se archiva aparte y no valida el 80 % en ruta larga. El paquete r2 anterior y su recibo siguen como historia de la parada diagnóstica; no se promueven a respaldo funcional.

# Corrección del giro fino — validación de software

**CIRCUIT_COMPLETED_USER_CONFIRMED.** El STM32 se cargó y verificó por ST-LINK. Después de calibrar, completó una figura de cinco puntos en orden 1→2→3→4→5→1, recuperó el ángulo inicial y terminó con las cuatro salidas en cero, sin fallos reportados. El equipo confirmó el resultado, con desplazamiento aproximado de una pulgada. [Ensayo físico, datos y gráfica](physical_trial_01/README.md). ESP32 33 y receptor USB 4 permanecen sin cambios.

La corrección permite que el PID de rueda libere una integral negativa que estaba cancelando la compensación estática: requiere referencia positiva de hasta 5 revoluciones por minuto, error positivo, Ki/kS activos y al menos 200 ms de observación continua con velocidad medida de magnitud ≤0.1. La primera muestra no acredita el tiempo anterior; huecos mayores de 30 ms y lecturas fuera de condiciones reinician la observación. Se recorta únicamente la integral negativa y se mantienen PID, saturación y antiwindup.

Solo se configura en la misión autónoma Xbox. Manual y bancos anteriores mantienen el mecanismo deshabilitado. No se cambiaron ganancias, kS, referencias máximas, duty máximo, tolerancias angulares ni guardas.

## Comprobaciones

- Cuatro perfiles ARM compilaron sin advertencias y con fuentes estables: `autonomous-imu`, `manual-imu`, `heading-bench` y `pure-pursuit-bench`.
- Pasaron 60 suites nativas y 313 pruebas de GUI. Los 198 hashes de fuentes host/GUI permanecieron estables durante la ejecución final. Los 43 archivos de entrada del ESP32 y su aplicación no cambiaron.
- Se verificó que 13 archivos protegidos de ángulo, misión, fusión, supervisor, salida de motor, arranque de driver y manejo manual conservan su código respecto al ensayo anterior.
- La prueba de rueda acredita la recuperación en la muestra 201 de pasos de 1 ms: 200 ms observados desde la primera muestra, sin activación anticipada. La salida resulta aproximadamente 14.42 %, dentro del límite existente del 45 %.
- La integración enlaza el controlador angular, misión, fusión, actuador, supervisor y PID reales. Sin recuperación reproduce `STALL`; con recuperación completa cuatro puntos, cierre y ángulo en 56.93 s de modelo.
- También completaron variantes hipotéticas de fricción de marcha de 0.08 y 0.04, y realimentación PID cuantizada de una cuenta por 10 ms. La variante cuantizada completa en 55.88 s, con pico de duty 0.3894. Cada caso exige finalización, cuatro puntos y pose dentro de sus tolerancias estimadas.
- STOP, pérdida del permiso, sensor inválido y fallo de driver siguen deteniendo el modelo. Se conservan las pruebas de límites, muestras inválidas, saturación y configuración del banco de par trasero.

## Límites de la evidencia

La fricción estática 0.142, pérdidas de marcha, ganancia de motor 300 y respuesta de 120 ms son **suposiciones del modelo**, no parámetros medidos del carrito. El replay del registro anterior mantiene las mediciones de radio entre publicaciones; no prueba que hubiera 200 ms de reposo real a 100 Hz ni reconstruye con exactitud la integral interna. Restaurar aproximadamente 14.42 % de duty no garantiza superar el umbral físico de arranque. Las protecciones conservadas pueden detener de nuevo la prueba si falta respuesta.

Fuente autónoma: `8e1916bde5e99880816c4cb1e707a15f875fcf212c1583e637e4a017ea6d2c72`. HEX: `2106e89888ff904019d74f0b6eb027f8828e543ba90afc01b282a66552766b58`. ELF: `09d4ca82ba54b23974f4416da45945e5065f1c0292b0cd722a58310be5449d9d`. Memoria: texto 104964, datos 1092 y BSS 15304 bytes; no se midieron pila máxima ni tiempo de ejecución máximo en el procesador.

[Validación previa de software y hashes](software-validation.json) · [Carga y arranque real](deployment.json) · [Lógica y alcance](../../../docs/LOW_RPM_TURN_RECOVERY.md) · [Prueba integrada](../../../acar_control/tests/fine_turn_integration_test.c).

Los logs completos se conservan localmente en `build/xbox-fine-turn-20261128`. El firmware anterior y los datos de su primer ensayo permanecen respaldados.

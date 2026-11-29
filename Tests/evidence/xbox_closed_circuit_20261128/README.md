# Candidato Xbox: figura cerrada completa

**FLASH_AND_IDLE_STARTUP_VERIFIED_PHYSICAL_CIRCUIT_PENDING.** STM32 y ESP32 33 cargados y verificados; no se ordenó movimiento durante la carga. El [recibo de despliegue](deployment.json) registra arranque y recepción inalámbrica. `software-validation.json` conserva el estado histórico `NOT_LOADED` de la verificación previa.

El usuario solicitó iniciar con LB desde el último checkpoint, ir automáticamente al primero y, desde ahí, recorrer toda la figura. El candidato STM32 ejecuta `Pn → P1` como traslado y después `P1 → P2 → ... → Pn → P1`, seguido de la orientación original de P1. No invierte la lista ni omite los puntos intermedios.

## Implementación verificada

- Almacenamiento acotado a 32 puntos. El cierre es una fase adicional, no un punto número 33.
- Un seguidor de dos puntos por tramo, con llegada y 500 ms de reposo antes de pasar al siguiente. Una ruta que ya termina en P1 igualmente ejecuta la vuelta completa.
- Fases Q1 compatibles: traslado 3, circuito 1, alineación de tramo 2 y alineación final 4. Índices hasta 31; distancias observacionales hasta 400 m, sin ampliar comandos C1.
- Crucero solicitado de 0.25 m/s, máximo de 90 revoluciones por minuto y duty del 45 %, sin cambiar ganancias. Se conservan fallos y permisos.
- Presupuesto sobre distancia total `L + 2*d`, más margen por checkpoint, con techo de 1800 s. Permanecen los límites de giro, progreso y sensores.
- ESP32 del carrito **33**; receptor USB **4 compatible sin reprogramación**. La GUI dibuja orden y cierre con flechas y conserva únicamente funciones de visor.

## Resultados de software

Cuatro perfiles ARM compilaron sin advertencias: `autonomous-imu`, `manual-imu`, `heading-bench` y `pure-pursuit-bench`. Pasaron **59 suites nativas**, **313 pruebas Node de GUI** y **14 comprobaciones visuales**. Los 197 hashes de fuentes host/GUI permanecieron estables; el preflight verificó las 43 fuentes ESP. Se inspeccionaron capturas a 1280×720 y 1440×900, sin scroll ni texto sobre el último punto.

Las pruebas nativas incluyen triángulo, cuadrilátero irregular, cruce, ruta ya cerrada, puntos cortos, 32 puntos, límites, presupuesto, reposo, cancelación, pérdida de permiso y sensores. La integración usa encoders cuantizados y giroscopio de un modelo simulado. Verifica orden de visita y parada; **no acredita precisión física**.

El STM32 autónomo tiene fuente `753f7d3694078f5c58bdd5695022571251625a153186e5244d492a406c632c82`, HEX `10403d7af5ba29ddc62e1ae3211d4075a4b2863bae4f9171235e392d27973666` y ELF `611939aa48441a7d8949317aa3ebdcd143413f2760cb1c29b546e2ac50f3d9d2`. Ocupa 104396 bytes de texto, 1044 de datos y 15032 de BSS; no se midió máximo de pila ni tiempo máximo de ejecución en hardware.

ESP32 33: aplicación `98d2f9e1cd451acf00c9bb275be4416faeb89067f792fd2c6a50686c01dccd98`, conjunto de fuentes `f628dbf917b949bbad3788534b1452e42f416210a7cc5fe03ebac1b04f0ac6ce`. El preflight solo verifica imágenes y alcance de escritura propuesto; no equivale a una lectura del dispositivo ni a comprobar NVS después de cargar.

[Resumen y hashes de recibos](software-validation.json). Los logs y binarios locales están bajo `build/xbox-closed-circuit-20261128`; no se presentan como archivos alojados en GitHub.

## Carga y arranque

ST-LINK verificó la escritura del STM32. Esptool verificó el hash de la aplicación ESP32 escrita únicamente en `0x10000`; la memoria NVS antes/después tiene SHA-256 idéntico. No se borró toda la flash ni se reprogramó el receptor v4.

El arranque confirmó ESP32 33/sesión 1849047502 y STM32 boot 1470385484. La captura USB del STM32 contiene 29 controles de la fuente esperada, con estado desarmado, fallos de motor/driver cero, máscara válida 15 y duty cero. El contador UART observado fue 1 y permaneció constante en esa ventana; no se afirma que nunca hubiera un error previo.

Al restaurar el extra como receptor se recibieron 28 instantáneas en seis segundos, sin líneas JSON inválidas. Se verificaron independientemente 112 CRC16 de mensajes I1/P1/N1/Q1. Las cuatro salidas y velocidades permanecieron en cero; ruta vacía y mando apagado. La IMU reportó fallo cero y calibración cero: responde, pero todavía debe calibrarse antes de capturar otra figura.

## Pendiente

El [primer ensayo físico](physical_trial_01/README.md) ya se capturó: se detuvo durante el giro inicial por falta de mejora angular, cerca de 1.15° de error. No llegó a recorrer la figura. Se conservan datos, gráfica y confirmación del usuario; el seguimiento completo sigue pendiente de corregir y repetir.

La calibración y los cuatro puntos de este ensayo siguen conservados. Una futura recarga de la corrección exigirá recalibrar y enseñar de nuevo, porque los checkpoints viven en RAM. Después habrá que medir físicamente el paso por cada punto y el cierre. El error físico anterior de unos 50 cm longitudinales tampoco se considera resuelto.

[Lógica y operación](../../../docs/XBOX_CLOSED_CIRCUIT.md).

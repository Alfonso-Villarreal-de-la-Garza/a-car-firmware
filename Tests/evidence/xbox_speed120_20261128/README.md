# Crucero de regreso Xbox a 0.12 m/s

Estado inicial: candidato compilado y probado en software; todavía no cargado.

El usuario pidió aumentar la velocidad después del cierre de 9.71 m estimados.
Ese ensayo recuperó el ángulo, pero el usuario reportó una separación física
longitudinal de unos 50 cm, con Y aproximadamente cero. La escala de odometría
permanece sin cambios: todavía no hay datos que identifiquen su causa.

El cierre iniciado con LB usa ahora 0.12 m/s, frente a 0.08 m/s. Los metadatos
de ruta indican 120 mm/s y el checksum se calcula con ese valor. Los demás
perfiles mantienen su configuración. Se conservan 45 RPM por rueda, salida
autónoma máxima de 25 %, aporte estático de 0.14, rampas, ganancias y protecciones.
El crucero puede reducirse en curvas por los límites existentes.

Dos perfiles ARM compilaron sin advertencias: autonomous-imu y manual-imu.
La prueba integrada nativa pasó con -Wall -Wextra -Werror; el retorno sintético
de 10 m a 0.12 m/s terminó en 97.06 s. Ese resultado es del modelo, no del carrito.

Fuente STM32: `098a9ff12a464dbb39061495cc483f267af9de89eaaf392c2cb86a4b937391f6`.
HEX autónomo: `454501abd00ab54f36b94ce1ba5722b38d5a30ea32419b75e6518f48bb420bce`.

El recibo de compilación se conserva en [verification_results.json](verification_results.json).
La carga, el seguimiento real de velocidad y otra medición física quedan pendientes.

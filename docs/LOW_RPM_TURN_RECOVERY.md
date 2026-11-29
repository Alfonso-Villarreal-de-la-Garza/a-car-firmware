# Recuperación del giro fino a bajas revoluciones

**Estado: circuito de cinco puntos completado y confirmado por el equipo.** Parte del [primer ensayo de circuito](../Tests/evidence/xbox_closed_circuit_20261128/physical_trial_01/README.md), que se detuvo en la alineación inicial cerca de 1.15° de error. Se conservan la adquisición de ±0.5°, la liberación de ±1° y todas las protecciones.

## Problema observado

La orden angular bajó a unas ±0.84 revoluciones por minuto por lado. Las cuatro ruedas publicaron velocidad cero durante la corrección final, mientras el duty estaba aproximadamente entre 8 y 14 %. El controlador no adquirió la banda angular y se detuvo por falta de mejora.

Con los términos publicados, esos duties son compatibles con una integral negativa de la desaceleración que cancela parte de la compensación estática de 0.14. Es una inferencia desde el código y la telemetría: la integral interna no se transmitió y el umbral físico de arranque no se midió.

## Corrección

Se añade una recuperación opcional al PID de velocidad. Solo está habilitada en la configuración de la misión autónoma Xbox. Cada rueda debe cumplir simultáneamente:

- Referencia positiva de hasta 5 revoluciones por minuto.
- Error positivo: la medición es menor que la referencia.
- Ki y compensación estática mayores que cero, con integral negativa.
- Magnitud de velocidad medida de hasta 0.1 revoluciones por minuto.
- Observación continua de reposo durante al menos 200 ms, con pasos válidos de hasta 30 ms.

La primera muestra quieta inicia la observación en cero; no acredita el intervalo anterior. Una lectura fuera de reposo, referencia cero/fuera del rango, error no positivo o hueco de tiempo reinicia el contador. Esto evita interpretar una sola muestra cero entre pulsos del encoder como reposo prolongado.

Después de esa observación se recorta únicamente la integral negativa a cero. La salida se calcula con el PID, la alimentación anticipada, kS y la saturación existentes. Se mantiene la integración condicional frente a saturación. No se impone un piso permanente de duty; una medición de sobrevelocidad todavía puede reducir o cancelar la salida.

Los tres campos de configuración en cero deshabilitan la recuperación. Manual y bancos anteriores conservan ese valor. La configuración activa del Xbox es `5.0 / 0.1 / 0.2` para referencia máxima, banda de reposo y segundos de observación, respectivamente. Los valores deben ser finitos y completos. La igualdad de configuración del banco de par trasero también compara estos campos.

## Límites conservados

| Parámetro | Valor conservado |
| --- | --- |
| Ganancias de rueda | Kp 0.002, Ki 0.003, Kd 0 iniciales; se siguen heredando los ajustes admitidos. |
| Compensación estática / anticipación | kS 0.14 / kFF 0.003. |
| Ganancias angulares | Kp 1.5, Ki 0, Kd 0.15. |
| Adquisición / liberación angular | ±0.5° con velocidad angular de hasta 3°/s / ±1°. |
| Reposo entre fases | 500 ms observados. |
| Giro / aceleración angular | 0.6 rad/s / 1.2 rad/s². |
| Salida y referencia autónomas Xbox | Hasta 45 % de duty y 90 revoluciones por minuto por rueda. |
| Falta de mejora angular | 0.5° en cuatro segundos; plazo de 20 s por fase de giro. |
| Respuesta de motores | Guarda existente de un segundo según sus umbrales. |
| Sensores, permiso y parada | Se conservan las validaciones de IMU/encoders, los plazos del Xbox y B/segunda LB/palanca para cancelar. |

Si el comando restaurado todavía no produce movimiento físico, las guardas siguen deteniendo la misión. Esta corrección no convierte el duty en medición de corriente ni acredita un nuevo umbral de fricción.

## Verificación y carga

Se comprueba el caso de desaceleración que deja integral negativa, la recuperación después del reposo y los casos donde no debe activarse: movimiento, sobrevelocidad, cuantización del encoder, tiempo inválido, configuración deshabilitada, Ki/kS cero y saturación. Los modelos de fricción usados en pruebas son supuestos explícitos, no parámetros identificados del carrito.

La [validación de software](../Tests/evidence/xbox_fine_turn_20261128/README.md) pasó cuatro compilaciones ARM sin advertencias, 60 suites nativas y 313 pruebas de GUI, con fuentes estables. Incluye el circuito completo con PID de rueda y una variante de encoder cuantizado; esos resultados todavía no validan el movimiento físico.

Solo hace falta actualizar el **STM32**. El protocolo no cambia; ESP32 del carrito 33, receptor USB 4 y GUI permanecen compatibles. No se necesita conectar el extra como puente ni programar el ESP32.

La recarga reinicia el STM32 y pierde calibración y checkpoints en RAM. Después hay que calibrar con Menu y enseñar de nuevo una figura con X antes de repetir LB. La repetición se registrará sin órdenes de movimiento desde la computadora y distinguirá traslado, visita de cada punto, cierre y ángulo final.

La [carga real](../Tests/evidence/xbox_fine_turn_20261128/deployment.json) verificó la imagen y la identidad `8e1916bd…` en la NUCLEO-H753ZI. Durante seis segundos de lectura pasiva se observaron 29 reportes, máscara de encoders 15, fallos de motor y driver en cero y cuatro salidas en cero. La IMU responde sin fallo, pero todavía requiere calibración tras el reinicio. El contador UART se mantuvo en un error de arranque, sin incremento en esa ventana. Este resultado acredita carga y reposo, no el recorrido físico.

## Resultado físico

Después de calibrar con Menu y guardar cinco puntos con X, el [nuevo ensayo con LB](../Tests/evidence/xbox_fine_turn_20261128/physical_trial_01/README.md) completó el traslado al inicio, la figura 1→2→3→4→5→1 y el ángulo de casa. Se verificaron seis llegadas mediante transiciones y N1/Q1 coherentes. No hubo fallos reportados y las cuatro salidas terminaron en cero.

La ejecución observada duró 68.66 s. La estimación final fue X=0.001 m, Y=0.017 m y una diferencia angular de −0.389°. El equipo confirmó el recorrido y la orientación con un desplazamiento físico aproximado de una pulgada, unos 2.5 cm. La observación física y la pose interna se documentan separadamente; este único ensayo no caracteriza repetibilidad ni precisión absoluta.

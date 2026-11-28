# Modo manual al 100 %

Configuración: ESP32 del carrito **versión 26** y STM32 con perfil
**`autonomous-imu`**. El botón **Y** alterna los siguientes límites:

| Modo | Referencia máxima de velocidad | Salida máxima del controlador |
| --- | ---: | ---: |
| Normal | ±80 revoluciones por minuto | 25 % |
| Alto | ±330 revoluciones por minuto | 100 % |

La palanca determina la referencia dentro de estos límites. El modo alto permite
alcanzar el 100 % de salida; no garantiza que el motor alcance 330 revoluciones
por minuto.

## Comportamiento conservado

- Las ganancias del controlador proporcional, integral y derivativo permanecen
  iguales. La referencia conserva la rampa de **200 revoluciones por minuto por
  segundo**. Cambiar de modo reinicia el estado acumulado del controlador y
  aplica inmediatamente una reducción del límite de salida.
- El arranque mantiene la salida en cero durante **dos ticks de milisegundo** desde la
  activación física del driver. Las fallas persistentes y las detectadas durante
  el funcionamiento siguen provocando una parada enclavada.
- Mantener **RB** y pulsar **A** solicita la habilitación; la palanca puede estar
  inclinada. El movimiento comienza después de la confirmación del STM32.
  Soltar RB, pulsar **B** o perder el enlace detiene el accionamiento y exige
  habilitarlo nuevamente.
- El receptor ESP32 permanece en **versión 3** y no necesita otra carga.

## Verificación y prueba de banco

Pasaron **46 conjuntos de pruebas portables**, **9 casos de integración del
arranque** y la reproducción de registros previamente capturados. Ambas
compilaciones y sus verificaciones previas a la carga pasaron; se comprobó que
las fuentes permanecieran estables durante la compilación.

Ambas imágenes se cargaron y verificaron. El ESP32 confirmó versión 26,
referencia máxima de 330 revoluciones por minuto y límite de salida del 100 %.
Su memoria de emparejamiento Bluetooth permaneció idéntica antes y después.

El usuario confirmó que las cuatro ruedas giraron y pararon al soltar RB.
La captura inalámbrica de unos 90 segundos incluyó varios movimientos:
382 grupos de medición distintos y coherentes, todos con los cuatro encoders
válidos, sin fallas de supervisor ni de drivers. Los cuatro motores alcanzaron
100 % de salida; 32 grupos mostraron referencia de 330 revoluciones por minuto
en las cuatro ruedas. Las velocidades máximas observadas fueron:

| Rueda | Máximo observado, revoluciones por minuto |
| --- | ---: |
| Delantera izquierda | 312.714 |
| Delantera derecha | 323.974 |
| Trasera izquierda | 318.663 |
| Trasera derecha | 323.301 |

Al finalizar, referencia, rampa, velocidad y salida estaban en cero. Las sesiones
del carrito, STM32 y receptor permanecieron estables en el registro. La conexión
USB del STM32 ya no estaba presente durante el movimiento; esta evidencia llegó
por ESP-NOW y el receptor USB. No incluye los contadores UART directos del STM32.

La prueba se hizo con las ruedas levantadas. Estos máximos no certifican una
velocidad estabilizada, corriente, temperatura o funcionamiento sostenido bajo
carga. Evidencia y hashes: [validation.json](../Tests/evidence/full_power_100_20261127/validation.json).

## Restauración del respaldo al 80 %

El manifiesto `build/backups/working_80pct_pair_20261127.json` identifica la pareja
funcional al 80 %: STM32 con la corrección de arranque y ESP32 del carrito
versión 25. Para restaurarla, cargar **ambos firmwares juntos**, siguiendo los
archivos y las huellas del manifiesto. El receptor conserva su versión 3.

La pareja al 100 % probada quedó guardada por separado en
`build/backups/working_100pct_pair_20261127.json`. El respaldo anterior no se
sobrescribió. Los binarios y las capturas permanecen locales; el repositorio
incluye las fuentes, pruebas y evidencia resumida.

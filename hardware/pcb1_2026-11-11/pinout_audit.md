# PCB1 final del 11 de noviembre de 2026

El archivo original queda conservado junto a este informe con su SHA-256 en `pinout_audit.json`. El contorno mide 55 x 130 mm. El ZIP contiene 14 archivos, incluidas dos capas de cobre, serigrafias, mascara, pasta, contorno, taladros y metadatos de prueba.

## Conectividad comprobada

Los Gerber graficos no incluyen atributos X2 de red. El archivo `FlyingProbeTesting.json` incluido en el mismo ZIP contiene 1165 registros de pads con nombre de red. Se comprobo la igualdad exacta de red entre cada entrada o salida del driver y su pin de la NUCLEO, y entre cada canal del encoder y su conector de motor.

| Rueda | PWM | Direccion | Falla | Corriente | Encoder A | Encoder B |
|---|---|---|---|---|---|---|
| LF | PE9 / CN10 pin 4 | PG14 / CN10 pin 12 | PD7 / CN9 pin 2 | PA3 / CN9 pin 1 | PC6 / CN7 pin 1 | PC7 / CN7 pin 11 |
| RF | PE11 / CN10 pin 6 | PG12 / CN10 pin 2 | PD3 / CN9 pin 10 | PC0 / CN9 pin 3 | PB4 / CN7 pin 19 | PB5 / CN7 pin 13 |
| LB | PE13 / CN10 pin 10 | PF3 / CN7 pin 20 | PE4 / CN9 pin 16 | PC3_C / CN9 pin 5 | PD12 / CN10 pin 21 | PD13 / CN10 pin 19 |
| RB | PE14 / CN10 pin 8 | PD14 / CN7 pin 16 | PE5 / CN9 pin 18 | PB1 / CN9 pin 7 | PB10 / CN10 pin 32 | PD11 / CN10 pin 23 |

La habilitacion comun es PE0 en CN10 pin 33, conectado a nSLEEP de U3, U4, U5 y U6. Las 24 conexiones de señales de las cuatro ruedas y esta habilitacion coinciden con el handoff del 9 de noviembre. Las conexiones de OUT1/OUT2, tierra del encoder y alimentacion de 3.3 V tambien coinciden.

El orden fisico de cada conector LF/RF/LB/RB es 1 OUT1, 2 GND, 3 encoder A, 4 encoder B, 5 +3.3 V, 6 OUT2.

## Conector LiDAR

La revision del 25 de noviembre de 2026 confirma por igualdad exacta de
`NET_NAME` las siguientes conexiones del conector identificado como `LIDAR`:

| Pad del conector | Red | Pad de NUCLEO / GPIO | Funcion UART4 |
|---|---|---|---|
| `LIDAR_1` | `+5V` | Alimentacion | VCC del sensor |
| `LIDAR_2` | `LIDAR_TX` | `CN8_NUCLEO_8` / PC11 | RX del STM32, AF8 |
| `LIDAR_3` | `LIDAR_RX` | `CN8_NUCLEO_6` / PC10 | TX del STM32, AF8 |
| `LIDAR_4` | `GND` | Tierra comun | GND |
| `LIDAR_5` | `NET_67` | Sin otro miembro de red en el exportado | Sin control implementado |

TX/RX en los nombres de red se refieren al sensor. Los alias `PAD271_2`
y `PAD4_8` comparten `LIDAR_TX`; `PAD272_3` y `PAD6_6` comparten `LIDAR_RX`.
La numeracion y los GPIO se contrastaron con
[UM2407, tabla 19](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-board-stmicroelectronics.pdf),
y AF8/UART4 con la
[hoja de datos del STM32H753](https://www.st.com/resource/en/datasheet/stm32h753zi.pdf).
El SHA-256 del JSON local coincide con su contenido en el ZIP original;
el SHA-256 del ZIP coincide con `pinout_audit.json`.

El usuario confirmo un RPLIDAR C1 conectado en este conector. Esa
confirmacion identifica el equipo previsto para banco, pero el auditado
de redes no acredita continuidad de soldaduras, alimentacion medida ni
comunicacion funcional. La preparacion y los resultados pendientes se
documentan en [el diagnostico del C1](../../docs/LIDAR_C1_DIAGNOSTIC.md).

## Alcance de la revision

La igualdad de redes confirma la conectividad declarada por el exportador de fabricacion. La continuidad de la PCB ensamblada y las soldaduras requieren medicion en banco.

Los nombres GPIO y perifericos corresponden al mapa de conectores de la NUCLEO MB1364 utilizado en el handoff. No aparecen como nombres GPIO dentro del ZIP.

PMODE de los cuatro drivers esta conectado directamente a GND. La BOM
`BOM_Board1_PCB1_2026-11-11.xlsx`, recibida el 27 de noviembre, declara
R6/R8/R9/R10 de 0 ohm entre IMODE y GND. Segun la tabla 6 de TI, esto
selecciona regulacion de tiempo apagado fijo y reintento automatico. La
regulacion normal de corriente no se indica por nFAULT en ese modo; las
protecciones de sobrecorriente, subtension y temperatura siguen aplicando.

La misma BOM declara RIPROPI R1/R2/R3/R7 de 1.8 kohm, R4 superior de
16 kohm desde +3.3 V a VREF y R5 inferior de 50 kohm desde VREF a GND.
La conectividad Gerber confirma el divisor y VREF comun a U3/U4/U5/U6.
Con valores nominales: VREF = 2.5 V e ITRIP = 2.5/(450e-6*1800) =
3.09 A por driver. Es el umbral de regulacion, no el umbral OCP ni una
corriente continua garantizada. Los valores realmente montados y sus
tensiones siguen pendientes de medicion. Celdas, hashes y calculos:
[bom_driver_values.json](bom_driver_values.json). Fuente de modos y
ecuacion: [TI DRV8874, tabla 6 y ecuacion 3](https://www.ti.com/lit/ds/symlink/drv8874.pdf).

El directorio CAD local de A-Car contiene modelos mecanicos STEP y SolidWorks. No se encontro alli un esquema electrico nativo o una lista de materiales correspondiente a este exportado.

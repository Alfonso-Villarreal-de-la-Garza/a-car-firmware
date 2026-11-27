# Ensayo de mapa offline

Abrir **`index.html`** con doble clic. El visor funciona sin servidor, internet
ni conexión al carrito. El mapa y las nubes están incluidos en el archivo.

- El fondo es una referencia fija construida con las primeras 64 nubes reales.
- Los puntos superpuestos son las 64 nubes posteriores, reservadas para comparar.
- Reproducir cambia la nube grabada; no inicia un escaneo físico.
- Los controles de desplazamiento y giro simulan una desalineación. Restablecerlos
  devuelve únicamente este ensayo a su pose original.
- Revisar cobertura y soporte total juntos; una coincidencia alta con cobertura
  muy baja no demuestra buena alineación.

La cuadrícula tiene celdas de 10 cm y tolerancia de comparación de 20 cm,
provisionales. Gris representa espacio desconocido/incierto; blanco, libre;
oscuro, ocupado. La leyenda distingue retornos coincidentes, distintos y sin
referencia. Es un mapa local de una sesión estática, no un mapa global ni SLAM.

Archivos:

| Archivo | Uso |
| --- | --- |
| `index.html` | Visor interactivo autocontenido |
| `map_test.json` | Cuadrícula, marco, procedencia y nubes reservadas |
| `map_test.pgm` / `map_test.yaml` | Exportación de cuadrícula con resolución/origen |
| `metrics.json` | Comprobaciones de entrada, separación temporal y resultados |
| `preview.png` | Captura del visor durante su verificación |

Regenerar desde la raíz del repositorio, con Python 3 sin dependencias adicionales:

```powershell
python tools/build_lidar_map_test.py
python -m unittest discover -s Tests -p test_lidar_map_test.py -v
```

La verificación visual usa Chrome y Playwright ya instalados:
`node tools/check_lidar_map_headless.cjs`. Si Playwright no está en la ruta de
Node, indicar su carpeta con `ACAR_PLAYWRIGHT_MODULE`; `ACAR_CHROME_PATH` permite
seleccionar otro ejecutable de Chrome. El visor por sí mismo no requiere ninguno
de esos paquetes para abrirse.

Metodología y pendientes:
[`docs/MAPEO_OFFLINE_Y_COMPARACION.md`](../../docs/MAPEO_OFFLINE_Y_COMPARACION.md).
El formato PGM/YAML no implica que el mapa esté alineado al carrito ni que haya
sido probado en ROS. El reset de la GUI principal y los waypoints no se modifican.

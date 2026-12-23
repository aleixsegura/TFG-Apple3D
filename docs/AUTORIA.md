# Autoría: qué se hizo sin IA y qué con IA

Este repositorio tiene dos etapas. La frontera es la etiqueta [`v1.0-tfg`](https://github.com/aleixsegura/TFG-Apple3D/tree/v1.0-tfg) (commit `ae02cbc`, 1 de octubre de 2025).

| | Etapa 1: el TFG | Etapa 2: ampliación |
|---|---|---|
| Fechas | 2025 | Desde el 19 de septiembre de 2026 |
| Autor | Aleix Segura | Aleix Segura, con asistencia de IA (Claude Code) |
| ¿IA? | **No** | **Sí** |
| Código | `python/src/`, `c++/` | `python/apple3d/`, `python/tests/`, `web/`, y arreglos en `python/src/` y `c++/` |
| Versión | `v1.0-tfg` | Todo lo posterior |

Los commits de la etapa 2 no llevan línea de coautoría. Esta página es la declaración de uso de IA.

## Etapa 1: TFG, sin IA (2025)

Trabajo propio de Aleix, tal como se presentó:

- Exportación de los datos de LiDAR, IMU y GNSS desde los rosbag.
- Georreferenciación directa: conversión a UTM, interpolación temporal, corrección del rumbo y transformación de cada punto.
- La versión en C++ con CUDA y su comparación de tiempos con Python.
- El análisis de métricas frente a Viametris y la memoria.

Es la base de todo lo demás. Sin los datos sincronizados, el pipeline y las métricas de referencia no habría nada que ampliar.

## Etapa 2: con IA (desde septiembre de 2026)

| Qué | Quién lo propuso o decidió | Qué hizo la IA |
|---|---|---|
| Arreglos de septiembre: rutas, CLI, PROJ, tests | Recogidos en las issues 1 a 8 | Asistencia en el código |
| Corregir la geometría y las nubes | Aleix | Diagnóstico, código y comprobaciones |
| Ver los árboles en su sitio real | Aleix, que indicó la finca y pidió la opción de más calidad | Localización de la parcela, datos del ICGC y SIGPAC, y visor, sobre el motor de otro proyecto propio de Aleix |
| Gemelo digital | Aleix marcó la dirección | Simulación de luz, esqueletos y esquema por campañas |
| World Labs y otras herramientas de IA 3D | Aleix pidió explorarlas | Búsqueda y descarte razonado |
| Separar las dos etapas en la documentación | Aleix | Redacción |

### Qué hizo posible la IA

- **Encontrar errores que habían pasado desapercibidos.** La nube reflejada no altera anchuras ni alturas, así que las métricas no la delataban.
- **Automatizar un paso manual.** La separación en árboles se hacía a mano en CloudCompare.
- **Abarcar más campos en poco tiempo:** registro de nubes, segmentación, cartografía pública, WebGPU y simulación solar.

Son cosas que se podían hacer sin IA, con más tiempo. No se ha medido cuánto.

### Qué no hizo la IA

- Capturar los datos ni medir la referencia: son del proyecto DIGIFRUIT (GRAP e IRTA).
- Validar en campo. Las conclusiones salen de los datos y falta contrastarlas con quien hizo la captura.
- Mejorarlo todo. Las alturas siguen siendo peores que en el TFG; está en [HALLAZGOS.md](HALLAZGOS.md).

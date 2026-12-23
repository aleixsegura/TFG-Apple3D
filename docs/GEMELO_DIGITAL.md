# Gemelo digital de la parcela

El visor de `web/` es el primer paso: cada árbol tiene identificador, posición real, geometría y medidas con fecha.

## Qué hay

- **Parcela real:** finca experimental del IRTA en Gimenells, recinto SIGPAC 25:321:0:0:8:106:41, con terreno y ortofoto del ICGC. De la nube solo se muestra la hilera medida.
- **Tres idiomas:** inglés por defecto, español y catalán.
- **Ficha por árbol:** ocho características, comparación con Viametris y volumen de copa.
- **Esqueleto por árbol:** experimental, sin validar contra medidas de campo.
- **Luz directa por árbol,** según día y hora.
- **Splats:** página aparte con [Spark](https://sparkjs.dev), código abierto con licencia MIT.

### Límites de la simulación de luz

Supone cielo despejado y copa opaca, y solo da sombra la fila medida. Usa la copa escaneada en noviembre para todas las fechas. Sirve para comparar árboles entre sí, no como balance de radiación.

## Añadir otra campaña

`web/public/data/trees.json` guarda las medidas por fecha y el `id` del árbol no cambia:

```json
{
  "campaigns": [
    { "id": "2024-11-14", "date": "2024-11-14", "sensor": "Ouster OS0-128",
      "values": { "1": { "AmpleMax": 1.11, "canopy_volume": 1.66 } } }
  ]
}
```

Hoy solo hay una campaña. Riego, nutrición, cosecha o floración pueden entrar como valores nuevos de cada árbol. El visor aún no dibuja la evolución: hará falta una segunda fecha.

## Herramientas de IA 3D exploradas

| Herramienta | Decisión | Motivo |
|---|---|---|
| World Labs: Marble y World API | Descartada | [Cierra el 8 de enero de 2027](https://docs.worldlabs.ai/discontinuation.md) y no admite cuentas nuevas |
| Spark, el visor de splats de World Labs | Usada | Es código abierto y no depende de ese servicio |
| 3D Builds de Claude | Para más adelante | Diseña objetos físicos. Útil para imprimir una maqueta de un árbol o del vehículo, no para reconstruir la nube |
| Gaussian splatting con cámara, como AgriGS-SLAM | Para la próxima captura | Necesita imágenes y este escaneo no tiene |

**Recomendación para la próxima captura:** añadir al menos una cámara sincronizada y calibrada con el LiDAR. Daría color real y permitiría reconstrucción fotorrealista.

## Siguientes pasos

1. Fusionar `go` y `back` para cubrir las dos caras de la copa.
2. Medir la deriva con `loop`.
3. Escanear en otra fecha para ver crecimiento.
4. Usar el volumen de copa para estimar dosis de tratamiento, validado con el GRAP.

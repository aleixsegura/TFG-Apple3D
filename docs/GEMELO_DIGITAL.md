# Gemelo digital de la parcela

El visor de `web/` es el primer paso: cada árbol tiene identificador, posición real, geometría y medidas con fecha.

## Qué hay

- **Parcela real:** finca experimental del IRTA en Gimenells, con terreno y ortofoto del ICGC. De la nube solo se muestra la hilera medida: 5,5 millones de puntos a 1 cm (0,9 millones en móvil). Las medidas de los árboles se calculan aparte, con la nube de 2 cm, y no cambian.
- **Suelo con detalle:** se puede desactivar en Capas para ver solo la fotografía. Abajo se explica qué es medido y qué es ilustrativo.
- **Tres idiomas:** inglés por defecto, español y catalán.
- **Ficha por árbol:** ocho características, comparación con Viametris y volumen de copa.
- **Esqueleto por árbol:** experimental, sin validar contra medidas de campo.
- **Luz directa por árbol,** según día y hora.

### De dónde sale el suelo

La mejor ortofoto pública de la zona es de 25 cm por píxel (ICGC y PNOA). Las de 10 cm no la cubren. A ras de suelo eso siempre se ve borroso, así que el visor combina varias fuentes:

| Capa | Fuente | ¿Medido? |
|---|---|---|
| Color general | Ortofoto ICGC de 2024, el año del escaneo | Sí, 25 cm |
| Dónde hay hierba y dónde tierra | Infrarrojo ICGC de 2024 | Sí, 25 cm |
| Relieve y rodadas junto a la hilera | Escaneo propio | Sí, 2,5 cm |
| Sombra de la hilera | Calculada con la copa escaneada y un sol fijo, solo para dar volumen | Forma sí, hora no |
| Grano de la tierra y la hierba | Texturas CC0 de [Poly Haven](https://polyhaven.com/a/brown_mud_dry) y [ambientCG](https://ambientcg.com/a/Grass004) | No, ilustrativo |
| Briznas de hierba | Generadas donde el infrarrojo indica vegetación | No, ilustrativo |

La vista en plano usa las mismas capas. Sin la casilla «Suelo con detalle» queda la fotografía original.

Cerca de la hilera se borran las copas y sombras que la foto lleva pintadas en el suelo, y en 3D se aclaran las sombras. El terreno solo se dibuja hasta 40 m de la hilera y se funde con el fondo. Las demás hileras no se dibujan como árboles.

La hilera medida cae a 0, 0,25 y 0,5 m de la fila visible en las ortofotos de 2023, 2024 y 2025.

Para tener una foto real de más resolución haría falta un vuelo de dron: a 1 o 2 cm por píxel sustituiría a las capas ilustrativas.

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
| [Spark](https://sparkjs.dev), el visor de splats de World Labs | Probada y retirada | Funciona, pero sin fotos solo redibuja los mismos puntos LiDAR: ni más detalle ni color real. Tendrá sentido cuando haya imágenes |
| 3D Builds de Claude | Para más adelante | Diseña objetos físicos. Útil para imprimir una maqueta de un árbol o del vehículo, no para reconstruir la nube |
| Gaussian splatting con cámara, como AgriGS-SLAM | Para la próxima captura | Necesita imágenes y este escaneo no tiene |

**Recomendación para la próxima captura:** añadir al menos una cámara sincronizada y calibrada con el LiDAR. Daría color real y permitiría reconstrucción fotorrealista.

## Siguientes pasos

1. Fusionar `go` y `back` para cubrir las dos caras de la copa.
2. Medir la deriva con `loop`.
3. Escanear en otra fecha para ver crecimiento.
4. Usar el volumen de copa para estimar dosis de tratamiento, validado con el GRAP.

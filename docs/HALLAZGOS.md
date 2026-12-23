# Hallazgos y mejoras logradas con IA

Resultados de la [etapa 2](AUTORIA.md) sobre la pasada `go` del Ouster (14-11-2024, 105 millones de puntos). Es la única pasada disponible hasta ahora.

## Resumen

| Aspecto | TFG (2025, sin IA) | Etapa 2 (con IA) | ¿Mejora? |
|---|---|---|---|
| Orientación de la nube | Reflejada: las dos filas intercambiadas | Correcta | Sí |
| Distancia lateral a la fila de Viametris | Unos 4,3 m, al otro lado del vehículo | Menos de 0,05 m | Sí |
| Separación en árboles | Manual, en CloudCompare | Automática | Sí |
| Sección ocupada (`S_reticula005`), MAPE | 44,88 % | 9,6 % | Sí |
| Anchura máxima, MAPE | 22,95 % | 8,6 % | Sí |
| **Altura máxima, MAPE** | **1,92 %** | 3,7 % | **No, empeora** |
| **Altura p95, MAPE** | **2,52 %** | 17,7 % | **No, empeora** |
| Visualización | CloudCompare | Web, sobre terreno y ortofoto reales | Sí |

## Errores encontrados

### 1. La nube estaba reflejada

La fórmula del TFG combina un rumbo horario con un sensor cuyo eje Y apunta a la izquierda. El resultado no es un giro, sino un espejo: intercambia izquierda y derecha.

Pruebas:

- El determinante de la matriz es −1 con cualquier rumbo. Un giro siempre da +1.
- El movimiento calculado solo con el LiDAR coincide en signo con el giróscopo en los tres ejes (r = 0,99, 0,94 y 0,96).
- Al corregirlo, la fila cae a menos de 0,05 m de la de Viametris. Antes, a unos 4,3 m.
- En la ortofoto, la fila de Viametris está sobre los árboles y la del TFG, en mitad de la calle.

Las anchuras y alturas no cambian con un espejo, así que **esto no invalida las métricas de la memoria**. Podría influir en el desdoblamiento de filas de las pasadas `loop`, pero no se ha podido comprobar sin esos datos.

### 2. Latitud y longitud cruzadas

Los ficheros GNSS locales traen `lat, lon` y el código leía `lon, lat`. La nube salía a miles de kilómetros, y el test de integración había guardado ese resultado como correcto. Ahora se detecta el orden. Las coordenadas de la memoria son correctas.

### 3. Otros efectos corregidos

| Efecto | Magnitud | Corrección |
|---|---|---|
| Rumbo del IMU desalineado en el fichero local | 36° | Fusión continua con la trayectoria GNSS |
| Balanceo lateral ignorado | Media −2,2°, hasta −7,8° | Rotación completa |
| Todos los puntos de un barrido con el mismo instante | 4 a 5 cm de arrastre | Tiempo por punto según el acimut |
| Desfase del reloj del LiDAR respecto al IMU | 0,16 s | Compensado |

### 4. Las cañas contaban como árbol

Cada árbol está atado a una caña que sobresale de la copa, y el programa la medía como parte del árbol. Ahora se quitan las columnas finas y verticales que asoman por encima del follaje. El error de la altura máxima baja del 8,8 al 3,7 %.

También se eliminan la hierba y los grupos de puntos sueltos, que no son de la hilera.

### Nitidez de la nube

En conjunto, sin contar el registro entre barridos, la nube ocupa un 9 % menos de vóxeles de 5 cm (de 321.805 a 294.026), es decir, está más definida.

## Métricas por árbol

59 árboles frente a Viametris. En cada celda, MAPE (%) / R².

| Característica | Memoria, tabla 6 (Ouster) | Memoria, tabla 8 (SLAM) | Etapa 2 sin registro | **Etapa 2 con registro** |
|---|---|---|---|---|
| AmpleMax | 22,95 / 0,60 | 9,26 / 0,71 | 8,6 / 0,73 | **8,6 / 0,71** |
| Ample95 | 11,98 / 0,60 | 8,42 / 0,84 | 7,7 / 0,86 | **5,8 / 0,87** |
| AltMax | 1,92 / 0,95 | 1,93 / 0,94 | 5,0 / 0,70 | **3,7 / 0,80** |
| Alt95 | 2,52 / 0,91 | 7,11 / 0,85 | 19,5 / 0,78 | **17,7 / 0,75** |
| S_CHULL | 31,34 / 0,77 | 10,54 / 0,94 | 9,6 / 0,83 | **8,6 / 0,88** |
| S_AmpleMax | 24,26 / 0,79 | 9,26 / 0,71 | 12,4 / 0,81 | **10,1 / 0,84** |
| S_Ample90 | 14,14 / 0,70 | 8,42 / 0,84 | 26,6 / 0,89 | **20,6 / 0,88** |
| S_reticula005 | 44,88 / 0,75 | 11,61 / 0,98 | 16,0 / 0,83 | **9,6 / 0,87** |

### Cómo leer esta tabla

- **No es una comparación en igualdad de condiciones.** El TFG separó los árboles a mano y aquí es automático. Ambas columnas de la memoria se copian tal cual; no se han podido reproducir. El fichero local `Ouster_anada.txt` da cifras distintas a las de la tabla 6.
- **La referencia ayuda.** Los límites de cada árbol salen de las posiciones de Viametris, con el desplazamiento que mejor correlaciona. Solo con los troncos detectados por el programa se emparejan 54 de los 59 árboles, la correlación media baja de 0,910 a 0,864, el error de `S_reticula005` sube del 9,6 al 13,0 % y el de la altura máxima, del 3,7 al 4,9 %.
- **Los filtros se ajustaron con árboles de esta misma fila.** El de cañas se ajustó con los impares y se validó con los pares: el error de la altura máxima quedó en 2,3 y 4,6 %, frente a 6,7 y 10,9 % sin él. No se ha probado en otra fila.

## Qué no mejoró o sigue abierto

1. **Altura p95.** Sale 0,33 m por encima de la referencia de forma casi constante. Ninguna de las definiciones de percentil probadas da los valores de Viametris, así que lo más probable es que se calcule de otra manera. Hace falta el script original para saberlo. `S_Ample90` depende de ella y arrastra el mismo error.
2. **Altura máxima.** Queda en 3,7 %, frente al 1,92 % de la separación manual. Aún hay restos de postes y alambres en algunos puntos.
3. **1,8 m de desfase a lo largo de la fila** con Viametris. Es real: sin compensarlo no hay correlación entre árboles (r = −0,02). La causa no se conoce. La ortofoto apoya la posición de nuestro GNSS, así que la nube no se ha movido. Comparar `go` y `back` lo aclararía.
4. **1 m de desfase vertical** con el terreno del ICGC, casi constante (desviación de 2 cm). El visor lo compensa. Puede ser el brazo de palanca o el geoide; falta confirmarlo.
5. **CUDA sin probar.** El lector GNSS corregido (`c++/src/gnss.cpp`) se ha probado por separado con los dos órdenes de columnas. El programa completo no se ha compilado ni ejecutado: requiere una GPU NVIDIA. El espejo sigue en `python/src` y `c++`, que se conservan como línea base del TFG.
6. **Pendiente de datos:** fusión `go` + `back`, deriva en `loop` y las pasadas del Livox.

## Nombre de `S_Ample90`

En los datos de Viametris esta columna es igual a `Ample95 × Alt95`. El percentil es el 95, como dice la memoria. El código mantiene `S_Ample90` porque es el nombre de la columna en los ficheros.

## Reproducir

```bash
PYTHONPATH=python python -m apple3d.reconstruct ouster go --refine --step 2 --range 1 4 --laz
PYTHONPATH=python python -m apple3d.trees results/apple3d/ouster_go_refined.npz --reference Viametris.txt
```

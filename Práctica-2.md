PRÁCTICA 2: DRONE RESCUE

El objetivo principal consiste en programar la lógica autónoma de un dron para buscar a náufragos perdidos en el mar, detectar sus rostros mediante visión artificial, almacenar sus coordenadas espaciales y gestionar un sistema de batería con retorno a base y recarga.


## Conversión de Coordenadas GPS a Metros Locales

Posiciones en grados, minutos y segundos (DMS):
* **Barco de rescate (punto de partida del dron):** `40º16’48.2” N, 3º49’03.5” W`
* **Supervivientes (área estimada):** `40º16’47.23” N, 3º49’01.78” W`[cite: 1]

Dado que la API del dron opera con un marco local en metros relativo al punto de despegue inicial `(0, 0, 0)`, convertí ambas coordenadas a formato estándar **UTM (Zona 30T)**[cite: 1]:
* **Barco:** Northing = `4459162 m`, Easting = `430492 m`
* **Supervivientes:** Northing = `4459132 m`, Easting = `430532 m`[cite: 1]

En el marco del dron, $+X$ representa el eje Norte y $+Y$ el eje Oeste. La posición relativa de destino se calcula como:

```python
TARGET_X = NORTHING_BOAT - NORTHING_SURVIVORS  # 4459162 - 4459132 = 30.0 m
TARGET_Y = EASTING_BOAT - EASTING_SURVIVORS    # 430492 - 430532 = -40.0 m
```


**Grado:** Ingeniería de Robótica Software

**Alumna:** María Yagüe Llamas

# Práctica 5: Localización con AMCL (Adaptive Monte Carlo Localization)

El objetivo de esta práctica es programar un robot de servicio para que **se localice de forma autónoma** en una casa usando solo el mapa de la casa, su sensor láser y su odometría. Para ello se implementa el algoritmo **AMCL**, un filtro de partículas con su modelo de movimiento, su modelo de observación, remuestreo por ruleta, número de partículas variable y reseteo de la población cuando el robot está perdido.


## Librerías

- **Frequency:** regula la frecuencia del bucle con `Frequency.tick()`.
- **HAL:** interfaz con el robot en Gazebo. Se usan:
  - `HAL.getLaserData()`: 180 distancias, una por grado, desde la derecha del robot (índice 0) hasta la izquierda (índice 179). El índice 90 es el frente.
  - `HAL.getOdom()`: odometría con ruido. Solo se usa cuánto cambia entre dos lecturas, nunca su valor absoluto.
  - `HAL.setV()` / `HAL.setW()`: velocidad lineal y angular.
- **WebGUI:** `getMap()` carga el mapa, `mapToPose()` convierte de píxel a mundo, `showParticles()` dibuja la nube y `showPosition()` dibuja la estimación.
- **NumPy:** todo el filtro está vectorizado (partículas × rayos), porque en Python puro sería demasiado lento.

## Idea del algoritmo

Cada partícula es una hipótesis de dónde está el robot: `[x, y, yaw, peso]`. Al empezar no se sabe nada, así que las partículas se reparten por toda la casa. En cada actualización:

```
MOVIMIENTO -> LÁSER TEÓRICO Y PESOS -> ESTIMACIÓN -> ¿PERDIDO? -> RULETA
```

La actualización no se hace en cada iteración del bucle, sino solo cuando la odometría indica que el robot ha avanzado **10 cm** o ha girado **10°**. Así se ahorra mucho cómputo.

## Paso 1: el mapa y las coordenadas

El mapa es una imagen de 1012 × 1012 píxeles en la que el suelo es blanco y las paredes, los muebles y el exterior son negros. Se guarda en una matriz booleana `free`.

### Transformación mundo ↔ píxel

`WebGUI.poseToMap` convierte un solo punto por llamada, lo que sería muy lento con miles de partículas por rayo. En su lugar se calibra una transformación lineal una sola vez con tres puntos de `mapToPose`:

$$\begin{pmatrix} x \\ y \end{pmatrix} = A \begin{pmatrix} p_x \\ p_y \end{pmatrix} + b$$

y se usa su inversa para pasar de mundo a píxel. Con ella se convierten arrays enteros de puntos de una vez. La calibración dio una escala de aproximadamente 1 cm por píxel, y mostró que los ejes del mapa están intercambiados respecto al mundo (la matriz `A` lo recoge, así que no hay que tenerlo en cuenta a mano). La función `es_libre(xy)` dice, para un array de puntos del mundo, cuáles caen en suelo.

### Partículas iniciales

Se reparten `N_MAX = 1000` partículas de forma uniforme por el suelo: se eligen píxeles libres al azar, se coloca la partícula en un punto aleatorio dentro de su píxel, con orientación aleatoria y todas con el mismo peso.

### Problemas y soluciones

| Problema | Solución |
|---|---|
| Las partículas no se veían en el mapa | `showParticles` usa el cuarto valor como **opacidad**, no como peso. Con pesos de `1/N` quedaban casi transparentes. Se envía el peso dividido por el máximo, con un mínimo de 0,2. |
| El filtro convergía a un sitio equivocado, con error de unos 10 m y las partículas sobre zonas negras | `WebGUI.getMap` devuelve la matriz indexada como `[px, py]`. Se usa `free = gray.T > 0.5` para indexar como `[fila, columna]`. |

## Paso 2: modelo de movimiento

Cuando el robot se ha movido lo suficiente, el incremento de odometría se expresa **respecto al robot** (cuánto avanzó, cuánto se desplazó hacia un lado y cuánto giró). Cada partícula lo aplica según su propia orientación, con ruido gaussiano proporcional al movimiento:

- avance: 10 % del avance
- desplazamiento lateral: 5 % del desplazamiento
- giro: 20 % del giro, más 0,1 rad por metro avanzado

Así cada partícula prueba una versión algo distinta del movimiento. Las partículas que acaban dentro de una pared o fuera del mapa reciben peso 0.

Para validarlo, se colocaron todas las partículas sobre el robot y se movieron solo con la odometría, sin láser. La nube seguía al robot y se iba ensanchando poco a poco. Sin el láser, las partículas sin información se van perdiendo en las paredes, que es lo esperado.

## Paso 3: modelo de observación

Para cada partícula se calcula el láser teórico, es decir, lo que mediría el láser si el robot estuviera en esa pose. Desde la posición del láser se avanza por cada rayo de 2 en 2 cm hasta tocar un píxel negro o llegar a 10 m. En vez de los 180 rayos se usan **18**, uno cada 10°. Todo se calcula a la vez para todas las partículas, y cada paso solo procesa los rayos que aún no han chocado.

Después se compara con el láser real. El error de cada rayo se limita a `ERROR_MAX = 0,5 m`, y la verosimilitud de cada partícula es

$$L = e^{-\frac{\overline{e^2}}{2\sigma^2}}, \qquad \sigma = 0{,}15\text{ m}$$

El peso nuevo es el anterior por `L`, normalizado para que todos sumen 1. Se usa la media del error y no la suma para que el exponente no se dispare, y el tope por rayo evita que un solo rayo anómalo (por ejemplo, un mueble que el láser ve y el mapa no tiene) hunda el peso de una partícula buena.

### Calibración y diagnóstico

Con el filtro funcionando, el error con la pose real seguía siendo grande. Para encontrar el fallo se comparó, con el robot parado y colocando una partícula en su pose real, el láser teórico con el real. Se probaron 16 combinaciones (mapa tal cual o transpuesto, láser normal o invertido, y cuatro desfases de yaw), y se comparó la **mediana** del error, que ignora los rayos anómalos.

| Hipótesis | Mediana del error |
|---|---|
| Mapa `gray.T`, láser normal, yaw sin desfase | **0,137 m** |
| La siguiente mejor | 0,629 m |
| El resto | más de 0,8 m |

Con esto quedaron validados el mapa, el orden de los rayos y el yaw. La mediana de 0,137 m con la pose exacta se explicaba por el **desfase del láser**, que no está en el centro del robot sino adelantado. Se midió probando valores de offset:

| `LASER_OFFSET` | 0,00 | 0,06 | 0,12 | **0,15** | 0,18 | 0,24 | 0,30 |
|---|---|---|---|---|---|---|---|
| Mediana (m) | 0,137 | 0,077 | 0,039 | **0,022** | 0,032 | 0,084 | 0,144 |

El mínimo está en **0,15 m**, tanto en la mediana como en la media (0,158 m).

### Problemas y soluciones

| Problema | Solución |
|---|---|
| Error sistemático aun con la pose perfecta | Medir el desfase del láser y fijarlo en `LASER_OFFSET = 0,15` |
| Rayos que no encajan con el mapa (muebles) | Limitar el error por rayo a 0,5 m |

## Paso 4: remuestreo por ruleta y estimación

Después de pesar se crea una nueva generación con el **algoritmo de la ruleta**. Cada partícula ocupa un trozo de la ruleta proporcional a su peso, y se lanzan tantas bolas al azar como hijos se quieren: cada bola que cae en un trozo le da un hijo a esa partícula. Las más probables tienen más hijos y las improbables ninguno. Para que los hijos no sean copias exactas, se les añade un pequeño ruido (5 cm y 3°). Todos empiezan con el mismo peso, y los que caen en una pared tienen peso 0.

**Estimación de la pose:** se toma la partícula de mayor peso, y se hace antes de la ruleta, porque después todos los pesos son iguales. Es siempre una posición posible, a diferencia de una media ponderada que, con la nube partida en varios grupos, podría caer entre ellos o dentro de una pared. Se dibuja con `WebGUI.showPosition` (robot verde); el robot rojo es el real.

## Paso 5: número de partículas variable y relocalización

Esta es la parte **adaptativa** del AMCL.

**Número de partículas.** En cada actualización se mide la dispersión de la nube, la distancia media de las partículas a su centro. Si la nube está junta se usan `N_MIN = 200` partículas, si la dispersión llega a `DISP_MAX = 1 m` se usan `N_MAX = 1000`, y entre medias un número proporcional. La ruleta genera esa cantidad de hijos.

**Robot perdido.** Si la nube está en un sitio equivocado, ni la mejor partícula encaja con el láser y su verosimilitud es baja. Se mantiene una media suavizada de la verosimilitud máxima:

$$v_{media} \leftarrow 0{,}9\, v_{media} + 0{,}1\, v_{max}$$

Si baja de `UMBRAL_PERDIDO = 0,35`, se da por perdido: se descartan todas las partículas y se reparten de nuevo `N_MAX` por toda la casa. Después `v_media` vuelve a 1 para dar tiempo a localizarse otra vez. Se usa la media suavizada y no una sola lectura para que un valor malo suelto no provoque un reseteo.

**Elección del umbral.** Con el robot localizado, `v_media` se mantiene casi siempre entre 0,7 y 0,8 y el mínimo observado fue 0,55. Se eligió 0,35, que deja margen contra falsos reseteos y detecta la pérdida con rapidez: con `v_max` cercano a 0, bajan de 0,35 en unas 7 actualizaciones (con 0,2 serían unas 13).

## Navegación

Para que el robot recorra la casa y el filtro tenga información nueva, se usa un choca-gira sencillo: avanza a 0,3 m/s y, si algún rayo del frente ve algo a menos de 0,5 m, gira sobre sí mismo a 0,5 rad/s hasta tener el frente libre. `[COMPLETAR si usas la versión con giro aleatorio: describe aquí el sentido y el ángulo aleatorios.]`

## Resultados y ejecución

**Funcionamiento normal (sin secuestro).** Al empezar hay 1000 partículas repartidas por toda la casa. En pocos segundos convergen sobre el robot, `n` baja a unas 310-325 partículas, la dispersión a 0,13-0,16 m y el robot verde queda encima del rojo. Con la pose real, usada solo para evaluar, el error de posición se mantuvo en unos 2-15 cm. `[COMPLETAR: tiempo aproximado de convergencia y número de ejecuciones probadas.]`

`[VÍDEO 1: funcionamiento sin secuestro]`

**Prueba de secuestro (relocalización).** El robot no se pierde solo con la navegación normal, así que para probar el reseteo se provoca una pérdida: tras 150 actualizaciones se desplaza la nube 3 m y se gira 90°, de modo que queda en un sitio y una orientación equivocados mientras el robot real sigue donde estaba. `[COMPLETAR: describe lo que se ve en el vídeo (si salió el mensaje de "Robot perdido", cuántas actualizaciones tardó, cuánto tardó en volver a converger).]`

`[VÍDEO 2: prueba de secuestro]`

## Conclusión

- **El mapa y las coordenadas deben estar bien antes que nada.** Un error en la indexación del mapa (la matriz transpuesta) hacía que el filtro pareciera funcionar y convergiera a un sitio que no era. Comparar el láser real con el teórico en una pose conocida fue lo que permitió encontrarlo.
- **Medir antes de ajustar.** El desfase del láser, que se midió probando offsets, redujo la mediana del error de 0,137 a 0,022 m con la pose real.
- **Un tope por rayo hace el filtro mucho más robusto**, porque los muebles que el mapa no tiene no hunden las mejores partículas.
- **La parte adaptativa tiene sentido:** al empezar hacen falta muchas partículas, pero una vez localizado bastan unas 300, y el reseteo permite recuperarse cuando el filtro converge a un sitio equivocado.

---

- **Autora:** *María Yagüe*
- **Grado:** *Ingeniería robótica*
- **Asignatura:** *Robótica de Servicio*
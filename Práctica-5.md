# Práctica 5: Localización con AMCL (Adaptive Monte Carlo Localization)

El objetivo de esta práctica es programar un robot para que se localice de forma autónoma en una casa usando solo el mapa de la casa, su sensor láser y su odometría. Para ello se implementa el algoritmo AMCL, un filtro de partículas con su modelo de movimiento, su modelo de observación, remuestreo por ruleta, número de partículas variable y reseteo de la población cuando el robot está perdido.


## Librerías

- **Frequency:** regula la frecuencia del bucle con `Frequency.tick()`.
- **HAL:** interfaz con el robot en Gazebo. Se usan:
  - `HAL.getLaserData()`: 180 distancias, una por grado, desde la derecha del robot (índice 0) hasta la izquierda (índice 179). 
  - `HAL.getOdom()`: odometría con ruido. Solo se usa cuánto cambia entre dos lecturas.
  - `HAL.setV()` / `HAL.setW()`: velocidad lineal y angular.
- **WebGUI:** `getMap()` carga el mapa, `mapToPose()` convierte de píxel a mundo, `showParticles()` dibuja la nube y `showPosition()` dibuja la estimación.


## Algoritmo

Cada partícula es una hipótesis de dónde está el robot: `[x, y, yaw, peso]`. Al empezar no se sabe nada, así que las partículas se reparten por toda la casa. En cada actualización:

```
MOVIMIENTO -> LÁSER TEÓRICO Y PESOS -> ESTIMACIÓN -> ¿PERDIDO? -> RULETA
```

La actualización no se hace en cada iteración del bucle, sino solo cuando la odometría indica que el robot ha avanzado **10 cm** o ha girado **10°**. Así se ahorra mucho cómputo.

## Paso 1: el mapa y las coordenadas

El mapa es una imagen de 1012 × 1012 píxeles en la que el suelo es blanco y las paredes, los muebles y el exterior son negros. Se guarda en una matriz booleana `free`.

### Transformación mundo ↔ píxel

`WebGUI.poseToMap` convierte un solo punto por llamada, lo que es muy lento con miles de partículas por rayo. Entonces se calibra una transformación lineal una sola vez con tres puntos de `mapToPose`:

$$\begin{pmatrix} x \\ y \end{pmatrix} = A \begin{pmatrix} p_x \\ p_y \end{pmatrix} + b$$

y se usa su inversa para pasar de mundo a píxel. Con ella se convierten arrays enteros de puntos de una vez. La calibración dio una escala de aproximadamente 1 cm por píxel, y mostró que los ejes del mapa están intercambiados respecto al mundo. La función `is_free(xy)` dice, para un array de puntos del mundo, cuáles caen en suelo.

### Partículas iniciales

Se reparten `N_MAX = 1000` partículas de forma uniforme por el suelo: se eligen píxeles libres al azar, se coloca la partícula en un punto aleatorio dentro de su píxel, con orientación aleatoria y todas con el mismo peso.

## Paso 2: modelo de movimiento

Cuando el robot se ha movido lo suficiente, el incremento de odometría se expresa **respecto al robot** (cuánto avanzó, cuánto se desplazó hacia un lado y cuánto giró). Cada partícula lo aplica según su propia orientación, con ruido gaussiano proporcional al movimiento:

- avance: 10 % del avance
- desplazamiento lateral: 5 % del desplazamiento
- giro: 20 % del giro
Las partículas que acaban dentro de una pared o fuera del mapa reciben peso 0 y desaparecen.

## Paso 3: modelo de observación

Para cada partícula se calcula el láser teórico, es decir, lo que mediría el láser si el robot estuviera en esa pose. Desde la posición del láser se avanza por cada rayo de 2 en 2 cm hasta tocar un píxel negro o llegar a 10 m. En vez de los 180 rayos se usan **18**, uno cada 10°. Todo se calcula a la vez para todas las partículas, y cada paso solo procesa los rayos que aún no han chocado.

Después se compara con el láser real. El error de cada rayo se limita a `ERROR_MAX = 0,5 m`. El peso nuevo es el anterior por su verosimilitud, normalizado para que todos sumen 1.

### Calibración y diagnóstico

Con el filtro funcionando, el error con la pose real seguía siendo grande. Para encontrar el fallo se comparó, con el robot parado y colocando una partícula en su pose real, el láser teórico con el real. Con esto quedaron validados el mapa, el orden de los rayos y el yaw. La mediana de 0,137 m con la pose exacta se explicaba por el **desfase del láser**, que no está en el centro del robot sino adelantado. Se midió probando valores de offset:

| `LASER_OFFSET` | 0,00 | 0,06 | 0,12 | **0,15** | 0,18 | 0,24 | 0,30 |
|---|---|---|---|---|---|---|---|
| Mediana (m) | 0,137 | 0,077 | 0,039 | **0,022** | 0,032 | 0,084 | 0,144 |

El mínimo está en **0,15 m**, tanto en la mediana como en la media (0,158 m).


## Paso 4: remuestreo por ruleta y estimación

Después de pesar se crea una nueva generación con el algoritmo de la ruleta. Cada partícula ocupa un trozo de la ruleta proporcional a su peso, y se lanzan tantas bolas al azar como hijos se quieren: cada bola que cae en un trozo le da un hijo a esa partícula. Las más probables tienen más hijos y las menos probables ninguno. Para que los hijos no sean copias exactas, se les añade un pequeño ruido (5 cm y 3°). Todos empiezan con el mismo peso, y los que caen en una pared tienen peso 0.

**Estimación de la pose:** se toma la partícula de mayor peso, y se hace antes de la ruleta, porque después todos los pesos son iguales. Es siempre una posición posible, a diferencia de una media ponderada que, con la nube partida en varios grupos, podría caer entre ellos o dentro de una pared. Se dibuja con `WebGUI.showPosition` (robot verde); el robot rojo es el real.

## Paso 5: número de partículas variable y relocalización

**Número de partículas.** En cada actualización se mide la dispersión de la nube, la distancia media de las partículas a su centro. Si la nube está junta se usan `N_MIN = 200` partículas, si la dispersión llega a `DISP_MAX = 1 m` se usan `N_MAX = 1000`, y entre medias un número proporcional. La ruleta genera esa cantidad de hijos.

**Robot perdido.** Si la nube está en un sitio equivocado, ni la mejor partícula encaja con el láser y su verosimilitud es baja. Se mantiene una media suavizada de la verosimilitud máxima.
Si baja de `UMBRAL_PERDIDO = 0,35`, se da por perdido: se descartan todas las partículas y se reparten de nuevo `N_MAX` por toda la casa. Después `v_media` vuelve a 1 para dar tiempo a localizarse otra vez. Se usa la media suavizada y no una sola lectura para que un valor malo suelto no provoque un reseteo.

**Elección del umbral.** Con el robot localizado, `v_media` se mantiene casi siempre entre 0,7 y 0,8. Se eligió 0,35, que deja margen contra falsos reseteos y detecta la pérdida con rapidez: con `v_max` cercano a 0, bajan de 0,35 en unas 7 actualizaciones.

## Navegación

Para que el robot recorra la casa y el filtro tenga información nueva, se usa un algoritmo sencillo: avanza a 0,3 m/s y, si algún rayo del frente ve algo a menos de 0,5 m, gira sobre sí mismo a 0,5 rad/s hasta tener el frente libre.

## Resultados y ejecución

**Funcionamiento normal (sin secuestro).** Al empezar hay 1000 partículas repartidas por toda la casa. En pocos segundos convergen sobre el robot, `n` baja a unas 310-325 partículas, la dispersión a 0,13-0,16 m y el robot verde queda encima del rojo. Con la pose real, usada solo para evaluar, el error de posición se mentiene en unos 2-15 cm. 


https://github.com/user-attachments/assets/bf522600-f275-4711-9a93-f4229ace7347



**Prueba de secuestro (relocalización).** El robot no se pierde solo con la navegación normal, así que para probar el reseteo se provoca una pérdida: tras 150 actualizaciones se desplaza la nube 3 m y se gira 90°, de modo que queda en un sitio y una orientación equivocados mientras el robot real sigue donde estaba.

https://github.com/user-attachments/assets/03740f84-fa88-4395-81d2-9aeadb5c0cd8




## Conclusión

- **El mapa y las coordenadas deben estar bien antes que nada.** Un error en la indexación del mapa (la matriz transpuesta) hacía que el filtro pareciera funcionar y convergiera a un sitio que no era. Comparar el láser real con el teórico en una pose conocida fue lo que permitió encontrarlo.
- **Medir antes de ajustar.** El desfase del láser, que se midió probando offsets, redujo la mediana del error de 0,137 a 0,022 m con la pose real.
- **Un tope por rayo hace el filtro mucho más robusto**, porque los muebles que el mapa no tiene no hunden las mejores partículas.
- **La parte adaptativa tiene sentido:** al empezar hacen falta muchas partículas, pero una vez localizado bastan unas 300, y el reseteo permite recuperarse cuando el filtro converge a un sitio equivocado.

---

- **Autora:** *María Yagüe*
- **Grado:** *Ingeniería robótica*
- **Asignatura:** *Robótica de Servicio*
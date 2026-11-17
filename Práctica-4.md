# Práctica 4: Amazon Warehouse con OMPL

El objetivo de esta práctica es programar la lógica de navegación de un robot de servicio en logística para que mueva **de forma autónoma** las 6 estanterías del almacén `Warehouse 1`, usando la biblioteca de planificación de caminos **OMPL** y un pilotaje reactivo basado solo en la posición del robot.

La práctica se resuelve en tres apartados:

- **(a)** Planificación puntual con el robot cuadrado holonómico y obstáculos engordados.
- **(b)** Sin engordar los obstáculos, pero con geometrías distintas en el trayecto de ida (robot solo) y en el de vuelta (robot con la estantería cargada).
- **(c)** Navegación con el robot rectangular con dinámica Ackermann, con restricciones de movimiento.

En todos los casos hay que actualizar el mapa cuando se traslada una estantería, porque deja de estar en su posición original.

## Librerías

- **Frequency:** regula la frecuencia del bucle con `Frequency.tick()`.
- **HAL (Hardware Abstraction Layer):** interfaz con el robot en Gazebo. Se usan:
  - `HAL.getPose3d()`: posición (`x`, `y`) y orientación (`yaw`) del robot.
  - `HAL.getSimTime()`: tiempo de simulación (para los temporizadores y timeouts).
  - `HAL.setV()` / `HAL.setW()`: velocidad lineal y angular.
  - `HAL.lift()`, `HAL.putdown()` y `HAL.getLiftState()`: plataforma elevadora.
- **WebGUI:** visualización en el navegador. `WebGUI.getMap()` carga el mapa, `WebGUI.showPath()` dibuja la ruta planificada y `WebGUI.showNumpy()` muestra el mapa de ocupación que usa el algoritmo, lo que fue clave para depurar.
- **OMPL (`base` y `geometric`):** espacios de estados, comprobación de validez, planificadores y objetivo de optimización.
- **OpenCV y NumPy:** operaciones morfológicas sobre el mapa, componentes conexas y cálculo vectorizado.
- **math:** trigonometría y normalización de ángulos.

## Mapa

### Transformación mundo ↔ píxel

El planificador trabaja sobre la imagen del almacén, así que hace falta pasar de metros a píxeles y al revés. En este mapa los ejes están intercambiados: la **columna** depende de $-y$ y la **fila** de $-x$:

$$\text{col} = -\text{PPM}\cdot y + \frac{\text{COLS}}{2} \qquad \text{fila} = -\text{PPM}\cdot x + \frac{\text{ROWS}}{2}$$

con $\text{PPM} = \text{COLS} / 20.62$ píxeles por metro (el almacén mide 20.62 m de largo). 

### Mapa de ocupación

Se binariza la imagen (`255` = libre, `0` = obstáculo) con un umbral de gris de $0.5$ y se marcan como obstáculo los bordes del mapa.

### Detectar y medir las estanterías

Las estanterías aparecen en el mapa marcadas por puntos negros que representan sus patas. Para tratarlas como obstáculos dinámicos hay que saber qué píxeles son de cada una:

1. Se calculan las componentes conexas de los píxeles negros (agrupar todos los píxeles negros que están pegados entre sí formando un mismo bloque continuo).
2. Se descartan las componentes conexas que sean muy grandes (más de $2\text{ m}$), que son paredes y estructuras.
3. Cada componente se asigna a la estantería cuyo centro conocido esté más cerca (a menos de $1.4\text{ m}$).
4. Se dilata un poco cada máscara para no dejar píxeles sueltos.

Con la máscara de cada estantería se mide su extensión real $(e_x, e_y)$ en metros a partir del rectángulo que ocupan sus patas (restando lo que añadió la dilatación). Si la medida es mínima ($<0.5\text{ m}$), se usa un valor de respaldo de $1.5 \times 1.5\text{ m}$.

### Actualizar el mapa al mover una estantería

- **Al levantarla** (`erase_shelf`): se borran del mapa sus píxeles, porque ya no es un obstáculo fijo, va con el robot.
- **Al soltarla** (`paint_shelf`): se pinta su huella rectangular en el sitio nuevo. Si el robot ha girado mientras la llevaba, la estantería ha girado con él, así que el rectángulo se pinta girado el mismo ángulo $\delta$:

$$\delta = \text{yaw}_{\text{al soltar}} - \text{yaw}_{\text{al levantar}}$$

Esto fue un problema que tuve porque al principio el mapa dibujaba siempre la estantería sin girar y no cuadraba con lo que se veía en Gazebo. Tras aplicar esa transformación ya se pintaba de manera correcta.

## Secuencia de maniobra

Los tres apartados siguen la misma secuencia para cada estantería:

1. Ir a un **punto de acceso** junto a la estantería, con el robot solo.
2. Alinearse y entrar despacio hasta el centro, entre las patas.
3. Levantar la estantería y borrarla del mapa.
4. Llevarla al destino con la estantería a bordo (más lento).
5. Soltarla y pintarla en el mapa en su nueva posición.
6. Salir de debajo de ella y pasar a la siguiente.



---

## Apartado (a): robot puntual y obstáculos engordados

Se trata el robot como un punto y se engordan los obstáculos. El engordado se hace con una erosión de la zona libre:

```python
kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*r + 1, 2*r + 1))
inflated = cv2.erode(mapa, kernel)   # encoge lo blanco = engorda lo negro
```

Con un radio de $6$ píxeles, tanto sin carga como con ella (`RADIUS_ROBOT_PX`, `RADIUS_SHELF_PX`).

### Planificación con OMPL

- **Espacio de estados:** `RealVectorStateSpace(2)` en píxeles.
- **Validez:** el estado es válido si el píxel del mapa engordado es libre.
- **Planificador:** `RRTstar` con `PathLengthOptimizationObjective`, y después `PathSimplifier` para acortar la ruta con atajos.
- **Inicio y meta no libres:** si caen dentro de un obstáculo engordado, se busca la celda libre más cercana (`snap_to_free`).

Al llevar la estantería, esta se excluye del mapa: ya no es obstáculo, es parte del robot.

### Control reactivo: girar y avanzar

El robot holonómico gira en el sitio, así que el pilotaje se descompone en dos fases por cada punto de la ruta:

- **TURN** (`align_to`): gira en el sitio hasta orientarse hacia el siguiente punto.
- **DRIVE** (`drive_to`): avanza en línea recta con un punto de mira a $0.4\text{ m}$, corrigiendo el rumbo con un control proporcional. Si el error de rumbo supera $0.4\text{ rad}$ no avanza.


### Problemas y soluciones

| Problema | Solución |
|---|---|
| El robot rozaba las patas al entrar | Girar **antes** de entrar, en el punto de acceso, y entrar a $0.2\text{ m/s}$ |
| El mapa no reflejaba la estantería soltada | `erase_shelf` al levantar y `paint_shelf` al soltar |
| El destino caía dentro de un obstáculo engordado | `snap_to_free` mueve el objetivo a la celda libre más cercana |

---

## Apartado (b): sin engordar, con geometrías distintas

Engordar los obstáculos sirve cuando el robot es siempre igual, pero ahora la geometría cambia: de ida el robot es pequeño y de vuelta el conjunto robot + estantería es un rectángulo más grande. Por eso se deja el mapa sin engordar** y se comprueba la huella real del cuerpo en cada estado.

| Trayecto | Huella | Referencia de giro |
|---|---|---|
| Ida | `ROBOT_SIZE` | `yaw_ref = 0` |
| Vuelta | `SHELF_EXTENT[i]` (medida con las patas) | `yaw_ref =` yaw del robot al levantar |


### Validar con el modelo del controlador

Una ruta puede ser válida para OMPL y no serlo para el robot, porque el controlador gira en el sitio y avanza recto, no sigue la curva suave que supone el planificador. La solución fue `validate_motion`, que re-comprueba la ruta con el mismo modelo que usa el controlador:

- Cada giro en el sitio se discretiza en pasos de $0.1\text{ rad}$.
- Cada tramo recto, en pasos de $5\text{ cm}$.

Si falla, se vuelve a planificar (hasta 8 intentos). Si ninguna pasa, se usa la primera con un aviso.

### Problemas y soluciones

| Problema | Solución |
|---|---|
| Ruta válida en OMPL pero que choca al ejecutarla | `validate_motion` con el modelo "girar y avanzar" |
| La estantería gira con el robot y barre más espacio | Huella rotada con $\text{yaw} - \text{yaw}_{\text{ref}}$ |
| El punto de acceso quedaba dentro de la estantería | Se comprueba la huella del robot orientada hacia la estantería |

---

## Apartado (c): robot Ackermann

El robot rectangular mide $0.72 \times 0.32\text{ m}$ y se comporta como un coche: no gira en el sitio, no se mueve de lado y tiene un radio de giro mínimo.

Secuencia:

1. OMPL lleva al robot al punto de aproximación $(3.0,\ y)$, orientado hacia $+x$.
2. Entra en línea recta y despacio hasta el centro $(3.728,\ y)$ y levanta la estantería.
3. Retrocede en línea recta ($4.5\text{ m}$ y $3.5\text{ m}$ en las estanterías 5 y 6) y la ahí la deja.
4. Sale de frente, atravesando las patas.
5. OMPL lo lleva al punto de aproximación de la siguiente.


### Problemas y soluciones
| Problema | Solución |
|---|---|
| El robot daba vueltas sin parar al seguir las curvas | Planificar con radio mayor (`MIN_TURN_RADIUS × 1.4`), medir el *lookahead* sobre la ruta, detectar bloqueo (`TrackingStalled` tras $6\text{ s}$) para replanificar con más radio y exigir llegar con menos de $12\text{ cm}$ y $0.12\text{ rad}$ de error |
| La marcha atrás se torcía | Retroceder alineado sobre el eje de la estantería (rumbo $0$) en lugar del rumbo de entrada, y calibrar automáticamente al inicio el signo de $W$ en marcha atrás (`REVERSE_W_SIGN`) |
| La estantería quedaba en diagonal al soltarla (vaivén) | Controlador en cascada (`reverse_axis`) que regula tanto el desvío lateral ($e$) como el rumbo final ($\varepsilon$), dejando el error angular por debajo de $1^\circ$ |
| Al pintar la estantería soltada, el robot quedaba atrapado dentro del obstáculo | Soltarla, **salir de frente** hasta librarla ($\frac{\text{largo estantería}}{2} + \frac{\text{largo robot}}{2} + 0.15\text{ m}$) y **solo entonces** pintarla en el mapa |

---


## Resultados y ejecución

**APARTADO (a): ROBOT PUNTUAL Y OBSTÁCULOS ENGORDADOS**

https://github.com/user-attachments/assets/03c9f267-f99b-449c-8289-e945c598bd1e




**APARTADO (b): GEOMETRÍAS DISTINTAS CON CARGA Y LIBRE**

https://github.com/user-attachments/assets/230b1501-bd0d-48b0-9824-a63db485a4cf




**APARTADO (c): ROBOT ACKERMANN**

https://github.com/user-attachments/assets/523c4a87-a616-470b-82a0-f0f24101c6d2




## Conclusión

Esta práctica integra la planificación de caminos con OMPL con el pilotaje de un robot logístico. Lo más importante de la práctica es:

- **Calibrar bien el mapa:** una transformación mundo-píxel mal ajustada hace que todo lo demás parezca fallar. Pintar la información sobre el mapa fue lo que me permitió comprobarla.
- **El mapa debe cambiar con el mundo:** borrar la estantería al levantarla y pintarla, girada, al soltarla evita planificar sobre un almacén que ya no existe.
- **Un camino válido para el planificador puede no serlo para el robot:** hay que validarlo con el mismo modelo de movimiento que usa el controlador.
- **Un Ackermann no se comporta como un robot holonómico:** hay que tener en cuenta su radio de giro mínimo.

---

- **Autora:** *María Yagüe Llamas*
- **Grado:** *Ingeniería de Robótica Software*
- **Asignatura:** *Robótica de Servicio*
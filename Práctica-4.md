# Práctica 4: Amazon Warehouse con OMPL

El objetivo de esta práctica es programar la lógica de navegación de un robot de servicio en logística para que mueva **de forma autónoma** las 6 estanterías del almacén `Warehouse 1`, usando la biblioteca de planificación de caminos **OMPL** y un pilotaje reactivo basado solo en la posición del robot (odometría).

La práctica se resuelve en tres apartados, cada uno más realista que el anterior:

- **(a)** Planificación puramente puntual con el robot cuadrado holonómico y **obstáculos engordados**.
- **(b)** Sin engordar los obstáculos, pero con **geometrías distintas** en el trayecto de ida (robot solo) y en el de vuelta (robot con la estantería a bordo).
- **(c)** Navegación con el **robot rectangular con dinámica Ackermann**, con sus restricciones de movimiento (no gira en el sitio, radio de giro mínimo, marcha atrás).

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

## Del mundo al mapa (común a los tres apartados)

### Transformación mundo ↔ píxel

El planificador trabaja sobre la imagen del almacén, así que hace falta pasar de metros a píxeles y al revés. En este mapa los ejes están intercambiados: la **columna** depende de $-y$ y la **fila** de $-x$:

$$\text{col} = -\text{PPM}\cdot y + \frac{\text{COLS}}{2} \qquad \text{fila} = -\text{PPM}\cdot x + \frac{\text{ROWS}}{2}$$

con $\text{PPM} = \text{COLS} / 20.62$ píxeles por metro (el almacén mide 20.62 m de largo). Acertar con esta calibración costó: pinté sobre el mapa los puntos naranjas de las estanterías y el robot, y no fue hasta que coincidieron con los bloques de la imagen cuando di la transformación por buena.

### Mapa de ocupación

Se binariza la imagen (`255` = libre, `0` = obstáculo) con un umbral de gris de $0.5$ y se marcan como obstáculo los bordes del mapa.

### Detectar y medir las estanterías

Las estanterías aparecen en el mapa como las manchas negras de sus patas. Para tratarlas como obstáculos **dinámicos** hay que saber qué píxeles son de cada una:

1. Se calculan las **componentes conexas** de los píxeles negros.
2. Se descartan las muy grandes (más de $2\text{ m}$), que son paredes y estructuras.
3. Cada componente se asigna a la estantería cuyo centro conocido esté más cerca (a menos de $1.4\text{ m}$).
4. Se dilata un poco cada máscara para no dejar píxeles sueltos.

Con la máscara de cada estantería se mide su **extensión real** $(e_x, e_y)$ en metros a partir del rectángulo que ocupan sus patas (restando lo que añadió la dilatación). Si la medida sale absurda ($<0.5\text{ m}$), se usa un valor de respaldo de $1.5 \times 1.5\text{ m}$.

### Actualizar el mapa al mover una estantería

- **Al levantarla** (`erase_shelf`): se borran del mapa sus píxeles, porque ya no es un obstáculo fijo, va con el robot.
- **Al soltarla** (`paint_shelf`): se pinta su huella **rectangular** en el sitio nuevo. Si el robot ha girado mientras la llevaba, la estantería ha girado con él, así que el rectángulo se pinta girado el mismo ángulo $\delta$:

$$\delta = \text{yaw}_{\text{al soltar}} - \text{yaw}_{\text{al levantar}}$$

Esto resolvió un problema visible: al principio el mapa dibujaba siempre la estantería sin girar y no cuadraba con lo que se veía en Gazebo.

## Esquema de la maniobra

Los tres apartados siguen la misma secuencia para cada estantería:

1. Ir a un **punto de acceso** junto a la estantería, con el robot solo.
2. Alinearse y entrar despacio hasta el centro, entre las patas.
3. Levantar la estantería y borrarla del mapa.
4. Llevarla al destino con la estantería a bordo (más lento).
5. Soltarla y pintarla en el mapa en su nueva posición.
6. Salir de debajo de ella y pasar a la siguiente.

Las velocidades son las de la especificación: $0.5\text{ m/s}$ sin carga, $0.3\text{ m/s}$ con la estantería y $0.2\text{ m/s}$ en el tramo final entre patas.

---

## Apartado (a): robot puntual y obstáculos engordados

### La idea

Se trata el robot como un **punto** y se compensa su tamaño **engordando los obstáculos**. Así el planificador solo comprueba un píxel por estado. El engordado se hace con una erosión de la zona libre:

```python
kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*r + 1, 2*r + 1))
inflated = cv2.erode(mapa, kernel)   # encoge lo blanco = engorda lo negro
```

Con un radio de $6$ píxeles, tanto sin carga como con ella (`RADIUS_ROBOT_PX`, `RADIUS_SHELF_PX`).

### Planificación con OMPL

- **Espacio de estados:** `RealVectorStateSpace(2)` en píxeles.
- **Validez:** el estado es válido si el píxel del mapa engordado es libre.
- **Planificador:** `RRTstar` con `PathLengthOptimizationObjective`, y después `PathSimplifier` para acortar la ruta con atajos.
- **Inicio y meta no libres:** si caen dentro de un obstáculo engordado (por ejemplo, el centro de una estantería), se busca la celda libre más cercana (`snap_to_free`).

Al llevar la estantería, esta se excluye del mapa (`exclude=i`): ya no es obstáculo, es parte del robot.

### Control reactivo: girar y avanzar

El robot holonómico gira en el sitio, así que el pilotaje se descompone en dos fases por cada punto de la ruta:

- **TURN** (`align_to`): gira en el sitio hasta orientarse hacia el siguiente punto.
- **DRIVE** (`drive_to`): avanza en línea recta con un punto de mira a $0.4\text{ m}$, corrigiendo el rumbo con un control proporcional. Si el error de rumbo supera $0.4\text{ rad}$ no avanza.

### Punto de acceso

La estantería se puede abordar por cuatro lados (el rumbo de la estantería más $k\cdot 90^\circ$). Para cada lado se busca el primer punto libre a partir de la mitad de la estantería más el radio del robot, y se elige el **más cercano al robot**.

### Problemas y soluciones

| Problema | Solución |
|---|---|
| El robot rozaba las patas al entrar | Girar **antes** de entrar, en el punto de acceso, y entrar a $0.2\text{ m/s}$ |
| El mapa no reflejaba la estantería soltada | `erase_shelf` al levantar y `paint_shelf` al soltar |
| Al salir de la primera estantería se quedaba mal orientado | Giro previo de $90^\circ$ antes de retroceder, solo para la estantería 1 |
| El destino caía dentro de un obstáculo engordado | `snap_to_free` mueve el objetivo a la celda libre más cercana |

---

## Apartado (b): sin engordar, con geometrías distintas

### La idea

Engordar los obstáculos sirve cuando el robot es siempre igual, pero aquí **la geometría cambia**: de ida el robot es pequeño y de vuelta el conjunto robot + estantería es un rectángulo bastante mayor. Por eso se deja el mapa **sin engordar** y se comprueba la **huella real** del cuerpo en cada estado.

| Trayecto | Huella | Referencia de giro |
|---|---|---|
| Ida | `ROBOT_SIZE` | `yaw_ref = 0` |
| Vuelta | `SHELF_EXTENT[i]` (medida con las patas) | `yaw_ref =` yaw del robot al levantar |

### Huella exacta

La huella es un rectángulo muestreado con un punto por píxel. Dado un estado $(x, y, \varphi)$, cada punto local $(p_x, p_y)$ pasa al mundo con:

$$x_w = x + p_x\cos\varphi - p_y\sin\varphi \qquad y_w = y + p_x\sin\varphi + p_y\cos\varphi$$

y el estado es válido si todos los píxeles correspondientes son libres. En la vuelta se usa $\varphi = \text{yaw} - \text{yaw}_{\text{ref}}$, porque la estantería está fija respecto al robot y gira con él. A cada semilado se le resta $0.04\text{ m}$ por la discretización del mapa.

### Planificación en SE(2)

El espacio de estados pasa a ser `SE2StateSpace`, con $(x, y, \text{yaw})$, porque ahora la orientación importa. El planificador es el mismo (`RRTstar` + `PathSimplifier`), con resolución de comprobación de $0.003$.

### Validar con el modelo del controlador

Aquí apareció el problema más sutil: una ruta puede ser válida para OMPL y no serlo para el robot, porque el controlador **gira en el sitio y avanza recto**, no sigue la curva suave que supone el planificador. La solución fue `validate_motion`, que re-comprueba la ruta con el mismo modelo que usa el controlador:

- Cada giro en el sitio se discretiza en pasos de $0.1\text{ rad}$.
- Cada tramo recto, en pasos de $5\text{ cm}$.

Si falla, se vuelve a planificar (hasta 4 intentos). Si ninguna pasa, se usa la primera con un aviso.

### Problemas y soluciones

| Problema | Solución |
|---|---|
| Ruta válida en OMPL pero que choca al ejecutarla | `validate_motion` con el modelo "girar y avanzar" |
| La estantería gira con el robot y barre más espacio | Huella rotada con $\text{yaw} - \text{yaw}_{\text{ref}}$ |
| El punto de acceso quedaba dentro de la estantería | Se comprueba la huella del robot orientada hacia la estantería |
| Mapa desactualizado al soltar | Se pinta el rectángulo girado $\delta$ |

---

## Apartado (c): robot Ackermann

El robot rectangular mide $0.72 \times 0.32\text{ m}$ y se comporta como un coche: **no gira en el sitio**, no se mueve de lado y tiene un radio de giro mínimo. Esto obligó a rehacer la planificación y el control.

### La secuencia

1. OMPL lleva al robot al **punto de aproximación** $(3.0,\ y)$, orientado hacia $+x$.
2. Entra en línea recta y despacio hasta el centro $(3.728,\ y)$ y levanta la estantería.
3. **Retrocede** en línea recta ($4.5\text{ m}$; $3.5\text{ m}$ en las estanterías 5 y 6): ahí la deja.
4. Sale **de frente**, atravesando las patas, hasta librarla.
5. OMPL lo lleva al punto de aproximación de la siguiente.

### Planificar con marcha atrás: Reeds-Shepp

Para un Ackermann el espacio de estados es `ReedsSheppStateSpace(radio)`, cuyas curvas respetan el radio mínimo y **permiten marcha atrás**. La ruta que devuelve el planificador es muy esparcida, así que se interpola (`path.interpolate`) para obtener poses cada $5\text{ cm}$ que siguen las curvas reales.

### Seguir la ruta: tramos y cambios de marcha

OMPL no dice qué tramos son hacia delante y cuáles hacia atrás. Se deduce comparando, en cada pose, el desplazamiento con el rumbo:

$$\text{dirección} = \text{signo}\big(\Delta x\cos\theta + \Delta y\sin\theta\big)$$

La ruta se divide en **tramos de dirección constante** y el robot se para en cada cambio de marcha.

### Control: pure pursuit con curvatura limitada

Cada tramo se sigue con **pure pursuit**: se toma un punto de mira a una distancia $L_d$ **medida sobre la ruta** y se calcula la curvatura necesaria:

$$\kappa = \frac{2\sin\alpha}{L_d}$$

donde $\alpha$ es el ángulo entre el rumbo y el punto de mira. La curvatura se limita a $1/R_{\min}$ y se reduce la velocidad en las curvas cerradas. En marcha atrás el rumbo de referencia es $\text{yaw}+\pi$.

### Problemas y soluciones

#### 1. El robot daba vueltas sin parar

Al ir a por la segunda estantería, el robot orbitaba sin llegar. Lo reproduje con un simulador cinemático propio (con retardo en la dirección y un radio de giro real algo mayor que el supuesto): las curvas de Reeds-Shepp van **exactamente** al límite de curvatura, así que el control no tenía margen para corregir. En el simulador, la versión anterior acumulaba unas cinco vueltas sin llegar; la nueva llega en $17\text{ s}$. Tres cambios:

- El planificador usa un radio **mayor** que el mínimo: `MIN_TURN_RADIUS × PLAN_RADIUS_FACTOR` ($1.0 \times 1.4$).
- El punto de mira se mide **sobre la ruta** y no en línea recta desde el robot.
- Un **detector de bloqueo**: si en $6\text{ s}$ no se acerca al final del tramo, se aborta (`TrackingStalled`) y `go_to_pose` **replanifica** desde donde esté con un radio mayor. Además exige llegar al punto de aproximación con menos de $12\text{ cm}$ y $0.12\text{ rad}$ de error.

#### 2. La marcha atrás se torcía

Había dos causas:

- **Retrocedía según el rumbo con el que había entrado**, no según el eje de la estantería, así que cualquier error de rumbo se arrastraba. Ahora retrocede sobre la recta del eje de la estantería, que pasa por su centro con rumbo $0$, y el robot converge a ella.
- **El signo de $W$ en marcha atrás depende de cómo interprete la HAL el comando.** En lugar de suponerlo, el robot hace una **calibración automática** al empezar: un tramo corto hacia atrás con $W>0$, mide hacia dónde gira y fija `REVERSE_W_SIGN`.

#### 3. La estantería quedaba en diagonal

Al soltarla, la estantería quedaba ligeramente girada, y con $3.5\text{ m}$ hacia el otro lado que con $4.5\text{ m}$. Eso indica que el robot **llegaba en pleno vaivén**: nada controlaba el rumbo final, solo la posición. En el simulador con una dirección lenta, el rumbo final con pure pursuit cambiaba de signo según la distancia ($-1.3^\circ$, $+1.0^\circ$, $-0.7^\circ$ tras $2.5$, $3.5$ y $4.5\text{ m}$).

La solución fue un **controlador en cascada** para la marcha atrás sobre el eje (`reverse_axis`):

$$\varepsilon_{\text{ref}} = \text{clip}(-K_E\, e,\ \pm 0.15) \qquad \kappa = -K_H\,(\varepsilon - \varepsilon_{\text{ref}})$$

donde $e$ es el desvío lateral respecto al eje y $\varepsilon$ el error de rumbo. El desvío lateral solo fija un rumbo de referencia pequeño (corrige despacio) y el rumbo se corrige más rápido. Con $K_H = 1.5$ y $K_E = 0.5$ el rumbo final decrece de forma monótona con la distancia y queda por debajo de $1^\circ$ en el simulador (con una zona muerta en la dirección sube a $2.4^\circ$ en el caso peor, frente a $6^\circ$ antes).

#### 4. Salir de debajo de la estantería soltada

Tras soltarla, el robot está dentro de la huella que se va a pintar. Si se pintara en ese momento, el robot quedaría dentro de un obstáculo y el siguiente plan arrancaría en un estado no válido. Por eso el orden es: soltar, **salir de frente** hasta librarla (la mitad de su largo más la mitad del robot más $0.15\text{ m}$) y **solo entonces** pintarla en el mapa.


---


## Resultados y ejecución

**APARTADO (a): ROBOT PUNTUAL Y OBSTÁCULOS ENGORDADOS**

https://github.com/user-attachments/assets/03c9f267-f99b-449c-8289-e945c598bd1e




**APARTADO (b): GEOMETRÍAS DISTINTAS CON CARGA Y LIBRE**

https://github.com/user-attachments/assets/230b1501-bd0d-48b0-9824-a63db485a4cf




**APARTADO (c): ROBOT ACKERMANN**

https://github.com/user-attachments/assets/523c4a87-a616-470b-82a0-f0f24101c6d2




## Conclusión

Esta práctica integra la planificación de caminos con OMPL con el pilotaje de un robot logístico, y cada apartado añadió una dificultad nueva. Lo más importante que me llevo:

- **Calibrar bien el mapa:** una transformación mundo-píxel mal ajustada hace que todo lo demás parezca fallar. Pintar la información sobre el mapa fue lo que me permitió comprobarla.
- **El mapa debe cambiar con el mundo:** borrar la estantería al levantarla y pintarla, girada, al soltarla evita planificar sobre un almacén que ya no existe.
- **El tamaño del robot es una decisión de diseño:** engordar los obstáculos es sencillo y válido con una geometría fija, pero cuando la geometría cambia hay que comprobar la huella real.
- **Un camino válido para el planificador puede no serlo para el robot:** hay que validarlo con el mismo modelo de movimiento que usa el controlador.
- **Un Ackermann no se comporta como un robot holonómico:** hay que planificar con curvas (Reeds-Shepp), dejar **margen** respecto a su radio de giro mínimo y detectar cuándo el robot no progresa en vez de insistir.
- **Controlar la posición no basta:** controlar también el rumbo final fue lo que dejó las estanterías rectas.
- **Reproducir los fallos en un simulador sencillo** permitió probar las soluciones antes de volver a Gazebo.

---

- **Autora:** *María Yagüe Llamas*
- **Grado:** *Ingeniería de Robótica Software*
- **Asignatura:** *Robótica de Servicio*
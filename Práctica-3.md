# Práctica: Autoparking con LiDAR 3D
 
El objetivo de esta práctica es programar la lógica de navegación de un coche autónomo para que **encuentre por sí solo una plaza de aparcamiento libre y aparque en ella correctamente**, usando únicamente la información de un LiDAR 3D montado en el techo del vehículo y su odometría (`HAL.getPose3d()`).
 
El coche circula por una calle con una fila de coches aparcados a su derecha. Debe avanzar pegado a ellos, detectar un hueco lo bastante grande, adelantarlo hasta una posición de partida y meterse marcha atrás en **aparcamiento en línea** (el coche acaba paralelo a la calle, en el hueco), sin tocar a los coches de delante ni de atrás. La solución funciona tanto si hay coche delante y detrás del hueco como si falta alguno de los dos.
 
## Librerías
 
- **Frequency:** regula la frecuencia del bucle de ejecución con `Frequency.tick()` (por defecto $50\text{ Hz}$), para que el control sea estable y esté sincronizado con el simulador.
- **HAL (Hardware Abstraction Layer):** interfaz con los sensores y actuadores del coche en Gazebo. Se usan cuatro funciones:
  - `HAL.getPose3d()`: posición (`x`, `y`) y orientación (`yaw`) del coche respecto al mapa.
  - `HAL.getLidarData()`: nube de puntos 3D del LiDAR (`points`, una lista de `(x, y, z)` en metros).
  - `HAL.setV()`: velocidad lineal (negativa = marcha atrás).
  - `HAL.setW()`: velocidad angular. Hace de "volante": el signo decide hacia qué lado gira el coche.
  Además, `HAL.print` se sustituye por una función vacía para silenciar los mensajes internos y que en consola solo salgan los del programa.
- **WebGUI:** visualización en el navegador. Con `WebGUI.showLidar(points)` se dibuja la nube de puntos del LiDAR, lo que ha sido clave para depurar.
- **math:** trigonometría para cambiar de sistema de referencia y normalizar ángulos.
## Qué mide el LiDAR y cómo se interpreta
 
`HAL.getLidarData().points` devuelve una lista de puntos $(x, y, z)$ en metros, pero en los ejes del propio sensor. En este coche el LiDAR está **girado 90°**: su eje $x$ apunta a la **derecha** del coche, su eje $y$ hacia **delante** y $z$ es la altura respecto al sensor. Para trabajar cómodamente se convierte cada punto a un sistema con origen en el centro del coche:
 
$$\text{forward} = y - 1.25 \qquad \text{right} = x \qquad \text{altura} = z + 1.62$$
 
donde $1.25\text{ m}$ es el desfase longitudinal del sensor respecto al centro del coche y $1.62\text{ m}$ su altura de montaje.
 
### Filtrado de la nube (`filter_points`)
 
No todos los puntos sirven, así que antes de usarlos se filtran:
 
1. **Por altura:** solo se conservan los puntos cuya altura está entre $0.3\text{ m}$ y $1.5\text{ m}$, que es donde están las carrocerías de los coches. Así se descartan el suelo y todo lo que está por encima.
2. **Propio coche:** el LiDAR también ve partes del vehículo donde va montado. Se eliminan los puntos que caen dentro de la caja del coche más un pequeño margen ($0.1\text{ m}$ en longitudinal y $0.15\text{ m}$ en lateral), usando sus medidas: $2.19\text{ m}$ del centro al morro, $2.43\text{ m}$ del centro a la trasera y $0.92\text{ m}$ de semiancho.
Esta función la usan tanto el algoritmo como el visor, así que el visor dibuja los puntos que superan **el mismo filtro** que usa el algoritmo.
 
### Submuestreo y conversión a 2D (`lidar_points`)
 
Para el control, `lidar_points()` toma la nube, se queda con uno de cada dos puntos (`points[::2]`) para reducir el coste de cálculo, aplica el filtro anterior y devuelve parejas `(forward, right)` en 2D, ignorando la altura. Puede devolverlas en dos sistemas de ejes distintos:
 
- **Ejes del coche** (`street_frame=False`): se usan para las comprobaciones de seguridad, que dependen de lo que hay delante y detrás del propio vehículo.
- **Ejes de la calle** (`street_frame=True`): se usan para detectar la fila de coches y el hueco (ver siguiente apartado).
> El visor no usa el submuestreo: muestra toda la nube filtrada (o la nube completa, según la configuración).
 
## Marco de referencia de la calle
 
La calle discurre paralela a uno de los ejes del mundo. Al arrancar se toma como dirección de la calle el múltiplo de $90^\circ$ más cercano a la orientación inicial del coche:
 
```python
street_yaw = round(yaw / (pi / 2)) * (pi / 2)
```
 
A partir de ahí, `street_pose()` devuelve la pose del coche **respecto a la calle**:
 
- `along`: posición a lo largo de la calle.
- `lateral`: posición perpendicular a la calle (positivo = izquierda).
- `rel_yaw`: giro del coche respecto a la calle, normalizado a $[-\pi, \pi]$ (positivo = morro hacia la izquierda).
Los puntos del LiDAR se **giran** el ángulo `rel_yaw` para expresarlos en los ejes de la calle y no en los del coche:
 
$$\text{forward}_{calle} = \text{forward}\cdot\cos(\text{rel\_yaw}) + \text{right}\cdot\sin(\text{rel\_yaw})$$
 
$$\text{right}_{calle} = \text{right}\cdot\cos(\text{rel\_yaw}) - \text{forward}\cdot\sin(\text{rel\_yaw})$$
 
Así, cuando el coche está inclinado durante la maniobra, el rectángulo con el que se detecta el hueco no se tuerce con él. El origen sigue estando en el coche, así que `forward_calle` y `right_calle` son distancias medidas desde el coche pero en la dirección de la calle.
 
## Máquina de estados
 
El programa es una máquina de estados que se ejecuta dentro de un bucle infinito. En cada iteración se lee la pose (`along`, `lateral`, `rel_yaw`), se ejecuta el estado actual y se llama a `Frequency.tick()`.
 
```mermaid
stateDiagram-v2
    [*] --> ALIGN
    ALIGN --> SEARCH: error lateral menor de 0.1 m
    SEARCH --> ADVANCE: rectángulo libre
    ADVANCE --> ENTER: avance previo completado
    ENTER --> STRAIGHTEN: ángulo de giro alcanzado o sin sitio atrás
    STRAIGHTEN --> FINISH: coche paralelo
    STRAIGHTEN --> CORRECT: sin sitio atrás, muy torcido y con sitio delante
    STRAIGHTEN --> FINISH: sin sitio atrás en el resto de casos
    CORRECT --> FINISH: sin sitio delante o coche paralelo
    FINISH --> STOPPED
```
 
| Estado | Qué hace | Condición de salida |
|---|---|---|
| `ALIGN` | Avanza a $0.7\text{ m/s}$ con el controlador lateral. | Error lateral menor de $0.1\text{ m}$ → `SEARCH` (imprime `Searching for a place`). |
| `SEARCH` | Sigue avanzando igual y, en cada iteración, comprueba si hay un rectángulo libre a la derecha. | Rectángulo libre → guarda dónde empieza el hueco y cuánto hay que avanzar → `ADVANCE` (imprime `Parking space found`). |
| `ADVANCE` | Sigue avanzando con el mismo controlador hasta la posición de partida. | `along` supera el inicio del hueco más el avance previo → calcula el fondo máximo del hueco → `ENTER` (imprime `Start parking`). |
| `ENTER` | Marcha atrás a $0.31\text{ m/s}$ girando a la izquierda (`setW` positivo): la trasera entra en el hueco. | `rel_yaw` mayor de $32^\circ$ o sin sitio atrás → `STRAIGHTEN`. |
| `STRAIGHTEN` | Marcha atrás a $0.31\text{ m/s}$ girando en sentido contrario (`setW` negativo): el coche se endereza. | `rel_yaw` menor de $2^\circ$ → `FINISH`. Si no, y no hay sitio atrás: → `CORRECT` si la corrección está activada, `rel_yaw` es mayor de $8^\circ$ y hay sitio delante; en caso contrario → `FINISH`. |
| `CORRECT` | Una única corrección hacia delante a $0.2\text{ m/s}$ con `setW` negativo. | Sin sitio delante o `rel_yaw` menor de $2^\circ$ → `FINISH`. |
| `FINISH` | Detiene el coche e imprime `Car parked correctly`. | → `STOPPED`. |
| `STOPPED` | Mantiene velocidad lineal y angular a 0. | — |
 
## Algoritmo
 
### 1. Seguimiento de la fila de coches
 
Al iniciar, se buscan los puntos (en ejes de la calle) que están a la derecha, a menos de $4.5\text{ m}$ del coche, y a menos de $15\text{ m}$ por delante o por detrás. El más cercano marca el lateral de los coches aparcados. El coche calcula entonces su lateral objetivo para quedar a **$1.5\text{ m}$** de ellos:
 
$$\text{lateral}_{\text{objetivo}} = \text{lateral} - (d_{\text{fila}} - 1.5)$$
 
Si no se ve ninguna fila (o solo una pared lejana, a más de $4.5\text{ m}$), se asume que el coche ya está bien colocado y se mantiene el lateral actual. En ese caso no se imprime `Approaching to cars`.
 
Para avanzar paralelo a la calle manteniendo esa distancia se usa un control proporcional (`drive_along_street`), siempre a $0.7\text{ m/s}$:
 
$$\text{error} = \text{lateral} - \text{lateral}_{\text{objetivo}}$$
 
$$\text{giro} = \text{clamp}(K_{\text{lat}} \cdot \text{error},\ \pm 22^\circ) \qquad \omega = K_{\text{yaw}} \cdot \text{normalizar}(\text{yaw}_{\text{calle}} - \text{giro} - \text{yaw})$$
 
con $K_{\text{lat}} = 0.6$ y $K_{\text{yaw}} = 1.5$. Se limita el ángulo para que las correcciones sean suaves y el coche no se cruce en la calle. Este mismo controlador se usa en `ALIGN`, `SEARCH` y `ADVANCE`.
 
### 2. Detección geométrica del hueco (`check_slot`)
 
En lugar de buscar "dos coches y el espacio entre ellos", se comprueba si hay un **rectángulo libre** a la derecha del coche, en los ejes de la calle:
 
- **Longitud:** $5.5\text{ m}$, centrada en el coche ($\pm 2.75\text{ m}$). El coche mide $4.62\text{ m}$ ($2.19 + 2.43$), así que queda algo menos de $1\text{ m}$ de holgura.
- **Anchura:** desde $1.0\text{ m}$ hasta $3.5\text{ m}$ a la derecha, que es la franja donde estarían los coches aparcados.
Si ningún punto del LiDAR cae dentro del rectángulo, hay hueco. Lo interesante de este enfoque es que **da igual lo que haya fuera del rectángulo**: coche delante, coche detrás, los dos, ninguno o una pared al fondo. Basta con que haya espacio libre suficiente. La comprobación se hace en cada iteración de `SEARCH`, sin ningún filtrado temporal.
 
Para saber dónde empieza el hueco (`slot_start`, una posición `along`):
 
- Si se ve un coche detrás (puntos de la franja con `forward_calle` negativo), el inicio es **el morro de ese coche**, es decir, el punto más cercano al coche de entre ellos.
- Si no se ve ninguno, el inicio es el borde trasero del propio rectángulo libre ($\text{along} - 2.75\text{ m}$) y se anota que no hay coche de referencia.
### 3. Colocación previa a la maniobra
 
El inicio del hueco se guarda en el momento de la detección y ya no se actualiza.
 
- **Con un coche detrás como referencia**, el coche sigue avanzando hasta que su centro está **$12\text{ m}$** más adelante del morro de ese coche (`along > slot_start + 12`). Esa distancia deja el espacio necesario para que el giro marcha atrás entre bien en el hueco.
- **Sin coche detrás** no hay referencia: el avance previo es $0\text{ m}$ y, como `slot_start` queda $2.75\text{ m}$ por detrás del coche, la maniobra empieza inmediatamente. Una consecuencia es que, si al arrancar no se ve ninguna fila de coches, el rectángulo está libre desde el primer momento y el coche se pone a aparcar enseguida.
Justo al terminar el avance se calcula el **fondo máximo del hueco**, que se usa después como límite de seguridad al ir marcha atrás:
 
$$\text{fondo} = \text{lateral} - (1.5 + 2.2)$$
 
es decir, $2.2\text{ m}$ más allá de la fila de coches.
 
### 4. La maniobra de aparcamiento
 
Todo se hace a baja velocidad ($0.31\text{ m/s}$ marcha atrás) y con velocidad angular de $\pm 1\text{ rad/s}$:
 
1. **`ENTER`:** marcha atrás con `setW` positivo. El morro gira hacia la izquierda y la trasera entra en el hueco. Termina cuando `rel_yaw` supera **$32^\circ$** o cuando no puede seguir yendo atrás.
2. **`STRAIGHTEN`:** marcha atrás con `setW` negativo. El coche se endereza hasta quedar paralelo (`rel_yaw` menor de $2^\circ$).
3. **`CORRECT` (solo si es necesario):** si durante `STRAIGHTEN` se acaba el sitio detrás, el coche sigue más torcido de $8^\circ$ y hay espacio delante, hace **una única** corrección hacia delante a $0.2\text{ m/s}$. Después se da por aparcado, sin más rectificaciones. Esta corrección se puede desactivar con `CORRECTION_ENABLED`.
### 5. Comprobaciones de seguridad (`no_room`)
 
Para no chocar se miden las **holguras** de cada parachoques: la distancia libre entre cada extremo del coche y lo más cercano que haya en el pasillo que ocupa el vehículo. Se calculan con los puntos en **ejes del coche**, de modo que el pasillo gira con él, y si no hay nada se considera una holgura de $15\text{ m}$.
 
- **Hacia atrás:** el pasillo mide el semiancho del coche más $0.1\text{ m}$ por cada lado. Se considera bloqueado si queda menos de $0.5\text{ m}$ hasta el parachoques trasero **o** si la esquina trasera derecha llega al fondo del hueco calculado antes. Esa esquina se obtiene con la geometría del coche y su ángulo:
$$\text{esquina trasera} = \text{lateral} - 2.43 \cdot \sin(\text{rel\_yaw}) - 0.92 \cdot \cos(\text{rel\_yaw})$$
 
- **Hacia delante:** al corregir con el giro al máximo, el morro barre una zona más ancha que el propio coche. Por eso la comprobación usa un pasillo de semiancho más $0.35\text{ m}$ por cada lado y exige al menos $0.9\text{ m}$ libres delante. Si no se cumple, simplemente no se corrige (o se interrumpe la corrección).
### 6. Visualización del LiDAR
 
Cada tres iteraciones del bucle se envía la nube de puntos a la interfaz web con `WebGUI.showLidar()`. Con constantes al principio del código se puede configurar:
 
- `SHOW_LIDAR`: activar o desactivar el visor.
- `ONLY_FILTERED`: mostrar solo los puntos filtrados que usa el algoritmo (sin suelo, techo ni el propio coche) o toda la nube.
- `VIEWER_EVERY`: cada cuántas iteraciones se refresca.
## Parámetros
 
| Parámetro | Valor | Significado |
|---|---|---|
| `SEARCH_SPEED` | $0.7\text{ m/s}$ | Velocidad al avanzar por la calle |
| `ROW_DISTANCE` | $1.5\text{ m}$ | Distancia lateral deseada a la fila de coches |
| `ROW_MAX_DIST` | $4.5\text{ m}$ | Más allá de esta distancia, los puntos no se consideran fila |
| `SLOT_LENGTH` | $5.5\text{ m}$ | Longitud del rectángulo libre |
| `SLOT_WIDTH` | $2.0\text{ m}$ | Anchura del rectángulo (desde `ROW_DISTANCE - 0.5` hasta `ROW_DISTANCE + SLOT_WIDTH`) |
| `LATERAL_GAIN` | $0.6$ | Ganancia proporcional del error lateral (rad por metro) |
| `YAW_GAIN` | $1.5$ | Ganancia proporcional del error de orientación |
| `STEER_LIMIT` | $22^\circ$ | Límite del ángulo de corrección lateral |
| `APPROACH_ADVANCE` | $12\text{ m}$ | Avance desde el morro del coche de atrás antes de maniobrar |
| `ADVANCE_NO_REAR_CAR` | $0\text{ m}$ | Avance extra si no se ve coche detrás |
| `MANEUVER_SPEED` | $0.31\text{ m/s}$ | Velocidad en marcha atrás |
| `CORRECTION_SPEED` | $0.2\text{ m/s}$ | Velocidad de la corrección hacia delante |
| `STEERING` | $1.0\text{ rad/s}$ | Velocidad angular durante la maniobra |
| `TURN_ANGLE` | $32^\circ$ | Ángulo con la calle que termina `ENTER` |
| `STRAIGHT_TOLERANCE` | $2^\circ$ | Ángulo por debajo del cual el coche se considera paralelo |
| `FINAL_TOLERANCE` | $8^\circ$ | Ángulo por encima del cual se intenta la corrección hacia delante |
| `REAR_MARGIN` | $0.5\text{ m}$ | Distancia mínima al parachoques trasero |
| `FRONT_MARGIN` | $0.9\text{ m}$ | Distancia mínima al parachoques delantero |
| `EXTRA_SWEEP` | $0.35\text{ m}$ | Semiancho extra del pasillo al mirar hacia delante |
| `MAX_DEPTH` | $2.2\text{ m}$ | Fondo máximo de la esquina trasera, contado desde la fila de coches |
| `CORRECTION_ENABLED` | `True` | Permite o no la corrección hacia delante |
 
## Resultados y ejecución
 
Durante la ejecución, el programa imprime por consola los hitos de la maniobra:
 
```text
Approaching to cars
Searching for a place
Parking space found
Start parking
Car parked correctly
```
 
`Approaching to cars` solo aparece si al arrancar se ha detectado una fila de coches a la derecha.
 
https://github.com/user-attachments/assets/bb350ad2-4fc7-40d2-a11b-47e804e18e98
 
https://github.com/user-attachments/assets/04aac752-db5e-4ac7-a909-aa31bde06a55
 
https://github.com/user-attachments/assets/16493b00-39b1-4b3b-b868-4ef771a94fa3
 
## Limitaciones
 
- La calle debe ir alineada con un eje del mundo, porque su dirección se redondea al múltiplo de $90^\circ$ más cercano.
- Los coches aparcados deben estar a la derecha: el algoritmo solo mira ese lado.
- El lateral objetivo se calcula una sola vez, al arrancar, y no se vuelve a ajustar con la fila.
- Parámetros como el avance previo de $12\text{ m}$ o el ángulo de $32^\circ$ se afinaron probando en este mundo y con este coche, por lo que pueden necesitar reajuste en otros.
- Solo se permite una corrección hacia delante, así que si el coche acaba más torcido del límite y no hay sitio delante, se da por terminado igualmente.
## Conclusión
 
En esta práctica se integra la percepción con un sensor 3D con la navegación y la toma de decisiones de un vehículo autónomo. Los mayores retos fueron:
 
- **Interpretar bien el LiDAR:** entender sus ejes girados, filtrar por altura y quitar los puntos del propio coche para que no se "vea a sí mismo".
- **Detectar el hueco de forma geométrica**, con un rectángulo libre, para que funcione tanto si hay coches delante y detrás como si no.
- **Ajustar la maniobra:** el espacio disponible detrás es muy justo, así que el ángulo de entrada, el avance previo y los márgenes de seguridad se fueron afinando probando. Además, rectificar mucho al final provocaba choques, por lo que se limitó a una única corrección lenta con una comprobación de seguridad más conservadora hacia delante.
- **Depurar con el visor:** ver en pantalla la nube de puntos que usa el algoritmo ayudó a entender por qué fallaban unas detecciones y otras no.
---
 
- **Autora:** *María Yagüe*
- **Grado:** *Ingeniería Robótica Software*
- **Asignatura:** *Robótica de Servicio*
 

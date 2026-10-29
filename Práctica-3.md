# Práctica: Autoparking con LiDAR 3D
 
El objetivo principal de esta práctica consiste en programar la lógica de navegación de un coche autónomo para que **encuentre por sí solo una plaza de aparcamiento libre y aparque en ella correctamente**, usando únicamente la información de un LiDAR 3D montado en el techo del vehículo y su odometría (`HAL.getPose3d()`).
 
El coche circula por una calle con una fila de coches aparcados a su derecha. Debe avanzar pegado a ellos, detectar un hueco lo bastante grande, colocarse por delante de él y meterse marcha atrás en batería lateral (aparcamiento en línea), sin tocar a los coches de delante ni de atrás.
 
## Librerías
 
- **Frequency:** Regula la frecuencia del bucle de ejecución con `Frequency.tick()` (por defecto $50\text{ Hz}$), para que el control sea estable y esté sincronizado con el simulador.
- **HAL (Hardware Abstraction Layer):** Interfaz con los sensores y actuadores del coche en Gazebo. Se usan cuatro funciones:
  - `HAL.getPose3d()`: posición (`x`, `y`) y orientación (`yaw`) del coche respecto al mapa.
  - `HAL.getLidarData()`: nube de puntos 3D del LiDAR (`points`, una lista de `(x, y, z)` en metros).
  - `HAL.setV()`: velocidad lineal.
  - `HAL.setW()`: velocidad angular (hace de "volante").
- **WebGUI:** Visualización en el navegador. Con `WebGUI.showLidar(points)` se dibuja la nube de puntos que "ve" el coche, lo que ha sido clave para depurar.
- **math:** Trigonometría para cambiar de sistema de referencia y normalizar ángulos.
## Qué mide el LiDAR y cómo se interpreta
 
`HAL.getLidarData().points` devuelve una lista de puntos $(x, y, z)$ en metros, pero en los ejes del propio sensor. En este coche el LiDAR está **girado 90°**: su eje $x$ apunta a la **derecha** del coche, su eje $y$ hacia **delante** y $z$ es la altura respecto al sensor. Para trabajar cómodamente se convierte cada punto a un sistema con origen en el centro del coche:
 
$$\text{adelante} = y - 1.25 \qquad \text{derecha} = x \qquad \text{altura} = z + 1.62$$
 
donde $1.25\text{ m}$ es el desfase longitudinal del sensor respecto al centro del coche y $1.62\text{ m}$ su altura de montaje.
 
### Filtrado de la nube
 
No todos los puntos sirven, así que antes de usarlos se filtran:
 
1. **Por altura:** solo se conservan los puntos entre $0.3\text{ m}$ y $1.5\text{ m}$, es decir, la altura a la que están las carrocerías de los coches. Así se descartan el suelo y todo lo que está por encima.
2. **Propio coche:** el LiDAR también ve partes del vehículo donde va montado. Se eliminan los puntos que caen dentro de la caja del coche (con un pequeño margen), usando sus medidas: $2.19\text{ m}$ del centro al morro, $2.43\text{ m}$ del centro a la trasera y $0.92\text{ m}$ de semiancho.
3. **Submuestreo:** para las operaciones de control se usa uno de cada dos puntos (`points[::2]`), lo que reduce el coste de cálculo sin perder información útil.
El resultado de esta función se usa tanto en el algoritmo como en el visor, de modo que **lo que se dibuja es exactamente lo que el algoritmo está viendo**.
 
## Marco de referencia de la calle
 
La calle discurre paralela a uno de los ejes del mundo. Al arrancar, se toma como dirección de la calle el múltiplo de $90^\circ$ más cercano a la orientación inicial del coche:
 
```python
street_yaw = round(yaw / (pi / 2)) * (pi / 2)
```
 
A partir de ahí se define la pose del coche **respecto a la calle**:
 
- `along`: posición a lo largo de la calle.
- `lateral`: posición perpendicular a la calle (positivo = izquierda).
- `heading`: giro del coche respecto a la calle (positivo = morro hacia la izquierda).
Además, los puntos del LiDAR se **giran** un ángulo `heading` para expresarlos en los ejes de la calle y no en los del coche. Así, cuando el coche está inclinado durante la maniobra, el rectángulo con el que se detecta el hueco no se tuerce con él.
 
## Detalles de la práctica
 
El comportamiento está coordinado por una máquina de estados con siete estados:
 
```mermaid
stateDiagram-v2
    [*] --> ALIGN
    ALIGN --> SEARCH: lateral error < 0.1 m
    SEARCH --> ADVANCE: gap is free
    ADVANCE --> ENTER: enough room behind
    ENTER --> STRAIGHTEN: angle > 32° or blocked behind
    STRAIGHTEN --> DONE: straight
    STRAIGHTEN --> CORRECT: blocked behind, crooked and room ahead
    STRAIGHTEN --> DONE: blocked behind otherwise
    CORRECT --> DONE: straight or blocked ahead
    DONE --> [*]
```
 
1. **Alinearse con la fila de coches (`ALIGN`).** Se mide la distancia a los coches aparcados y se avanza hasta quedar paralelo a ellos a una distancia lateral fija.
2. **Buscar un hueco (`SEARCH`).** Se avanza por la calle comprobando continuamente si hay un rectángulo libre a la derecha.
3. **Colocarse (`ADVANCE`).** Una vez encontrado el hueco, se sigue avanzando hasta dejar atrás el espacio que necesita la maniobra.
4. **Aparcar (`ENTER`, `STRAIGHTEN`, `CORRECT`).** Marcha atrás con el volante a un lado para meter la trasera, luego al otro lado para enderezar y, solo si hace falta, una única corrección hacia delante.
5. **Fin (`DONE`).** El coche se detiene.
## Algoritmo
 
### 1. Seguimiento de la fila de coches
 
Al iniciar, se buscan los puntos que están a la derecha y a menos de $15\text{ m}$ por delante o por detrás. El más cercano marca el lateral de los coches aparcados. El coche calcula entonces cuánto debe desplazarse para quedar a una distancia de **$1.5\text{ m}$** de ellos. Si no se ve ninguna fila (o solo una pared lejana, a más de $4.5\text{ m}$), se asume que ya está bien colocado y se mantiene el lateral actual.
 
Para avanzar paralelo a la calle manteniendo esa distancia se usa un control proporcional:
 
$$\text{error} = \text{lateral} - \text{lateral}_{\text{objetivo}}$$
 
$$\text{giro} = \text{clamp}(K_{\text{lat}} \cdot \text{error},\ \pm 22^\circ) \qquad \omega = K_{\text{yaw}} \cdot \text{normalizar}(\text{yaw}_{\text{calle}} - \text{giro} - \text{yaw})$$
 
con $K_{\text{lat}} = 0.6$ y $K_{\text{yaw}} = 1.5$. Se limita el ángulo para que las correcciones sean suaves y el coche no se cruce en la calle.
 
### 2. Detección geométrica del hueco
 
En lugar de buscar "dos coches y el espacio entre ellos", se comprueba si hay un **rectángulo libre** a la derecha del coche, en los ejes de la calle:
 
- **Longitud:** $5.5\text{ m}$, centrada en el coche ($\pm 2.75\text{ m}$).
- **Anchura:** desde $1.0\text{ m}$ hasta $3.5\text{ m}$ a la derecha, que es la franja donde estarían los coches aparcados.
Si ningún punto del LiDAR cae dentro del rectángulo, hay hueco. Lo interesante de este enfoque es que **da igual lo que haya fuera del rectángulo**: coche delante, coche detrás, los dos, ninguno o una pared al fondo. Basta con que haya espacio libre suficiente.
 
Para saber dónde empieza el hueco:
 
- Si se ve un coche detrás, el inicio es **el morro de ese coche** (el punto más cercano de la franja con la parte de atrás).
- Si no se ve ninguno, el inicio es el comienzo del propio rectángulo libre.
### 3. Colocación previa a la maniobra
 
Con un coche detrás como referencia, el coche sigue avanzando hasta estar **$11.8\text{ m}$** más adelante del morro de ese coche. Esa distancia deja el espacio necesario para que el giro marcha atrás entre bien en el hueco. Si no se ha visto ningún coche detrás, no hay referencia que guardar y la maniobra empieza enseguida.
 
### 4. La maniobra de aparcamiento
 
Todo se hace a baja velocidad ($0.3\text{ m/s}$) y con el volante a tope:
 
1. **`ENTER`:** marcha atrás con giro a la derecha. La trasera entra en el hueco. Termina cuando el coche forma un ángulo de **$32^\circ$** con la calle o cuando no puede seguir yendo atrás.
2. **`STRAIGHTEN`:** marcha atrás con giro a la izquierda. El coche se endereza hasta quedar paralelo (menos de $2^\circ$ de error).
3. **`CORRECT` (solo si es necesario):** si no ha podido enderezarse del todo porque se acabó el sitio detrás (queda a más de $8^\circ$) y hay espacio delante, hace **una única** corrección hacia delante a $0.2\text{ m/s}$. Después se da por aparcado, sin más rectificaciones.
### 5. Comprobaciones de seguridad
 
Para no chocar se miden las **holguras** de cada parachoques: la distancia libre entre cada extremo del coche y lo más cercano que haya en el pasillo que ocupa el vehículo.
 
- **Hacia atrás:** se considera bloqueado si queda menos de $0.5\text{ m}$ hasta el parachoques trasero **o** si la esquina trasera derecha llega al fondo del hueco ($2.2\text{ m}$ más allá de la fila de coches). Esa esquina se calcula con la geometría del coche y su ángulo:
$$\text{esquina trasera} = \text{lateral} - 2.43 \cdot \sin(\text{heading}) - 0.92 \cdot \cos(\text{heading})$$
 
- **Hacia delante:** al corregir con el volante a tope, el morro barre una zona más ancha que el propio coche. Por eso la comprobación usa un pasillo $0.35\text{ m}$ más ancho por cada lado y exige $0.9\text{ m}$ libres. Si no se cumple, simplemente no corrige.
### 6. Visualización del LiDAR
 
Cada tres iteraciones del bucle se envía la nube de puntos a la interfaz web con `WebGUI.showLidar()`. Se pueden activar o desactivar tres cosas con constantes al principio del código: mostrar o no el visor, mostrar toda la nube o solo los puntos filtrados que usa el algoritmo, y cada cuántas iteraciones se refresca.
 
## Parámetros principales
 
| Parámetro | Valor | Qué hace |
|---|---|---|
| `SEARCH_SPEED` | $0.7\text{ m/s}$ | Velocidad mientras busca hueco |
| `ROW_DISTANCE` | $1.5\text{ m}$ | Distancia lateral a los coches aparcados |
| `GAP_LENGTH` / `GAP_WIDTH` | $5.5\text{ m}$ / $2.0\text{ m}$ | Tamaño del rectángulo libre |
| `K_LATERAL` / `K_YAW` | $0.6$ / $1.5$ | Ganancias del control de avance |
| `ADVANCE_PAST_REAR_CAR` | $11.8\text{ m}$ | Avance desde el morro del coche de atrás |
| `ENTRY_ANGLE` | $32^\circ$ | Ángulo al que termina el primer giro atrás |
| `MANEUVER_SPEED` | $0.3\text{ m/s}$ | Velocidad de la maniobra |
| `REAR_MARGIN` / `FRONT_MARGIN` | $0.5\text{ m}$ / $0.9\text{ m}$ | Distancia mínima a los parachoques |
| `MAX_DEPTH` | $2.2\text{ m}$ | Profundidad máxima de la esquina trasera |
| `STRAIGHT_TOL` / `CORRECTION_TOL` | $2^\circ$ / $8^\circ$ | Cuándo está recto y cuándo hace falta corregir |
 
## Resultados y ejecución
 
Durante la ejecución, el programa imprime por consola los hitos de la maniobra:
 
```text
Approaching to cars
Searching for a place
Parking space found
Start parking
Car parked correctly
```
 
<!-- Añade aquí tu vídeo o GIF de la ejecución -->
 
## Conclusión
 
En esta práctica se integra la percepción con un sensor 3D con la navegación y la toma de decisiones de un vehículo autónomo. Los mayores retos fueron:
 
- **Interpretar bien el LiDAR:** entender sus ejes girados, filtrar por altura y quitar los puntos del propio coche para que no se "vea a sí mismo".
- **Detectar el hueco de forma geométrica**, con un rectángulo libre, para que funcione tanto si hay coches delante y detrás como si no.
- **Ajustar la maniobra:** el espacio disponible detrás es muy justo, así que el ángulo de entrada, el avance previo y los márgenes de seguridad se fueron afinando probando. Además, rectificar mucho al final provocaba choques, por lo que se limitó a una única corrección lenta con una comprobación de seguridad más conservadora hacia delante.
- **Depurar con el visor:** ver en pantalla la nube de puntos que usa el algoritmo ayudó a entender por qué fallaban unas detecciones y otras no.
---
- **Autor/a:** *María Yagüe*
- **Grado:** *Ingeniería Robótica Software*
- **Asignatura:** *Robótica de Servicio*
 

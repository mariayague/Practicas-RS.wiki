# Práctica 1: Localized Vacuum Cleaner

El objetivo de esta práctica es implementar la lógica de navegación y cobertura sistemática para una aspiradora autónoma en un entorno doméstico simulado en Gazebo (`mapgrannyannie.png`). A diferencia de los métodos puramente reactivos (espirales o rebotes aleatorios), se aprovecha el conocimiento continuo de la localización del robot y el plano del entorno para maximizar la superficie barrida mediante calibración afín, discretización métrica y planificación de cobertura en rejilla (BSA).



## Calibración Afín y Espacio de Coordenadas (Gazebo $\leftrightarrow$ Píxeles)

En lugar de estimar escalas y desfases visuales de manera empírica, la correspondencia entre las coordenadas continuas de Gazebo (x, y) y los píxeles de la imagen se formula como una transformación afín bidimensional ajustada por **Mínimos Cuadrados Ordinarios (OLS)**:

$$\begin{pmatrix} \text{columna} \\ \text{fila} \end{pmatrix} = \begin{pmatrix} a & b & c \\ d & e & f \end{pmatrix} \begin{pmatrix} x \\ y \\ 1 \end{pmatrix}$$

**Pasos para calibrar**
1. Se registran puntos de calibración (`CALIBRATION_POINTS`) donde se relaciona la métrica del robot con su posición en la imagen.
2. Se resuelve el sistema lineal usando `np.linalg.lstsq(design_matrix, measured_targets)`.
3. Se aplica un ajuste residual para compensar el descentrado de la cámara/origen.


## Discretización Métrica del Entorno
Cada celda tiene un tamaño de 35 x 35 ya que es la dimensión de la aspiradora. El origen de la rejilla está en la esquina inferior izqueirda (x = -4.43, y = -3.55) generando una matriz de 33 filas y 32 columnas.
Para evitar que el robot choque con alguna de las paredes se añade una franja de seguridad (`SAFETY_MARGIN = 5`). 
Si la región contiene al menos 15 píxeles negros (`OBSTACLE_THRESHOLD = 15`), se clasifica como obstáculo real (`STATE_REAL_OBSTACLE`), en algunos casos se han añadido celdas concretas como obstáculos para evitar que chocase en zonas concretas, estas celdas se almacenan en `BLOCK_CELL`.


## Arquitectura y Lógica de la Solución

El algoritmo se divide en dos etapas:

### 1. Planificación Global Sistemática (BSA)
La trayectoria completa se planifica celda a celda antes de mover el robot físico:

1. **Prioridades fijas:**
   - Norte (`DIR_NORTH = (0, -1)`) --> máxima prioridad 
   - Este (`DIR_EAST = (-1, 0)`)
   - Sur (`DIR_SOUTH = (0, 1)`)
   - Oeste (`DIR_WEST = (1, 0)`) --> mínima prioridad

2. **Inercia de Línea Recta:** El robot mantiene su dirección activa (`dir_actual`) mientras la casilla frontal adyacente este libre y no haya sido visitada (`STATE_FREE_WHITE`).

3. **Giro por choque:** Si el robot llega a un obstáculo real o una celda ya recorrida (obstáculo virtual), evalúa las 4 direcciones respetando el orden estricto de prioridades (Norte primero, luego Este, Sur y Oeste).

4. **Puntos Críticos:** Cuando todas las celdas adyacentes están ocupadas, la celda pasa a ser **Punto Crítico**. Se seleccionan las celdas libres adyacentes a zonas ya limpiadas (`candidate_point`), se elige la más cercana por distancia euclídea (color granate) y se calcula una ruta para ir a ella mediante **BFS** (`bfs_path`). Al llegar al destino, se restablece la prioridad de avance hacia el Norte.


### 2. Navegación, Control Cinemático y Seguridad Reactiva
Una vez completada la planificación (`complete_path`), el robot recorre la secuencia en Gazebo:

1. Antes de comenzar a avanzar, el robot gira sobre su propio centro hasta alinear su orientación con el primer objetivo hacia el Norte con un error de 6º.

2. **Control angular:**
   - Se normaliza el error angular entre [-\pi, \pi] mediante `normalize_angle()`.
   - Si está orientado, avanza modulando su velocidad lineal hasta 0.35 m/s con radio de aceptación de celda `RADIO_WAYPOINT = 0.22 m`, es decir, que a 0.22 m del centro de la celda ya se puede considerar que está en ella.

3. **Control reactivo con láser:** Si la odometría acumula error y láser detecta una pared a menos de 0.22 m, el robot frena en seco y valida el *waypoint* de inmediato, evitando colisiones mecánicas y reanudando el siguiente tramo.


## Codificación Colores

| Elemento | Color | Valores | Significado |
| :--- | :--- | :--- | :--- |
| **Obstáculo Real** | Negro | `[0, 0, 0]` | Obstáculos reales detectados en el plano. |
| **Zona Libre** | Blanco | `[255, 255, 255]` | Celdas pendientes de cobertura. |
| **Obstáculo Virtual** | Cian | `[255, 255, 0]` | Celdas ya planificadas en la fase de barrido. |
| **Punto Crítico** | Rosa | `[255, 105, 180]` | Celdas donde el robot se queda sin salidas contiguas. |
| **Retorno Activo** | Granate | `[0, 0, 160]` | Celda objetivo seleccionada. |
| **Limpieza** | Verde | `[50, 205, 50]` | Celdas limpiadas durante el movimiento en Gazebo. |
| **Robot / Cabezal** | Azul | `[255, 0, 0]` | Posición real del robot. |
| **Rejilla** | Gris | `[60, 60, 60]` | Líneas de división de las celdas|

---

## Vídeo de la Implementación


https://github.com/user-attachments/assets/4d85fe30-08ea-443a-b5d1-e43fef1d4d18



## Resultado final

<img width="550" height="500" alt="resultado_final" src="https://github.com/user-attachments/assets/695ee353-d002-4f0f-b554-f9b2884b8098" />


---

## Conclusiones

- Calibración: Reemplazar factores de escala fijos por una transformación matricial elimina los errores de desalineación entre la simulación y el mapa en píxeles.
- Algoritmo BSA: La política de prioridades maximiza pasadas y reduce las maniobras de giro redundantes.
- La combinación de una rejilla métrica con márgenes de seguridad junto con la supervisión en tiempo real del láser evita bloqueos por deriva odometría o rozamiento en esquinas.
- Se ha conseguido una limpieza bastante eficiente de prácticamente todo el espacio sin choques y sin generar ningún imprevisto.

---

- **Autora:** María Yagüe Llamas  
- **Asignatura:** Robótica de Servicio
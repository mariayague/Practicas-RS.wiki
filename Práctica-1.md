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

La división del espacio no se realiza de forma arbitraria en píxeles de imagen, sino en **unidades métricas del mundo real**:
- **Resolución de Celda (`CELL_SIDE`):** $0.30\text{ m} \times 0.30\text{ m}$, dimensión proporcional a la huella circular de la aspiradora.
- **Origen de la Rejilla:** Esquina inferior izquierda en Gazebo fijada en $X_{\min} = -4.43\text{ m}$ e $Y_{\min} = -3.55\text{ m}$, abarcando una matriz de $33 \times 32$ celdas (`GRID_ROWS` $\times$ `GRID_COLS`).
- **Detección de Obstáculos con Margen de Seguridad:** Cada celda métrica proyecta sus cuatro vértices en la imagen mediante `cell_pixel(r, c)`. Para evitar que el robot roce las paredes al girar, se expande una franja de seguridad (`SAFETY_MARGIN = 8\text{ px}`). Si la región contiene al menos 20 píxeles negros (`OBSTACLE_THRESHOLD = 20`) o pertenece a exclusiones manuales (`BLOCK_CELL`), se clasifica como `STATE_REAL_OBSTACLE`.

---

## Arquitectura y Lógica de la Solución

El algoritmo se articula en dos etapas claramente diferenciadas:

### 1. Planificación Global Sistemática (BSA + BFS)
La trayectoria completa se planifica celda a celda antes de mover la base física, renderizando paso a paso la animación en la WebGUI:

1. **Prioridad Cardinal Fija (Norte $\rightarrow$ Este $\rightarrow$ Sur $\rightarrow$ Oeste):**
   - **Norte (`DIR_NORTH = (0, -1)`):** Decrece en $Y$ de Gazebo (sube en la imagen verticalmente).
   - **Este (`DIR_EAST = (-1, 0)`):** Decrece en $X$ de Gazebo (avanza hacia la derecha en la imagen).
   - **Sur (`DIR_SOUTH = (0, 1)`):** Aumenta en $Y$ de Gazebo (desciende en la imagen).
   - **Oeste (`DIR_WEST = (1, 0)`):** Aumenta en $X$ de Gazebo (avanza hacia la izquierda en la imagen).
2. **Inercia de Línea Recta:** El robot mantiene su dirección activa (`dir_actual`) mientras la casilla frontal inmediata sea transitable y no haya sido visitada (`STATE_FREE_WHITE`).
3. **Giro por Contacto:** Al toparse frontalmente con un muro real o una celda ya recorrida (obstáculo virtual), evalúa las 4 direcciones respetando el orden estricto de prioridades (Norte primero, luego Este, Sur y Oeste).
4. **Puntos Críticos y Reconexión BFS:** Cuando todas las celdas adyacentes están ocupadas, la celda se cataloga como **Punto Crítico**. Se seleccionan las celdas libres adyacentes a zonas ya limpiadas (`candidate_point`), se elige la más cercana por distancia euclídea y se calcula una ruta de escape garantizada mediante **BFS** (`bfs_path`). Al llegar al destino, se restablece la prioridad de avance hacia el Norte.

### 2. Navegación, Control Cinemático y Seguridad Reactiva
Una vez completado el plan (`complete_path`), el robot recorre la secuencia de *waypoints* en Gazebo:

1. **Alineación Previa In-Situ:** Antes de comenzar la marcha hacia adelante, el robot gira sobre su propio centro hasta alinear su orientación con el primer objetivo hacia el Norte con un margen inferior a 6° ($\vert{}\text{error}\vert{} < 0.10\text{ rad}$).
2. **Control P Angular con Umbral de Fricción:**
   - Se normaliza el error angular $\Delta\theta \in [-\pi, \pi]$ mediante `normalize_angle()`.
   - Si $\vert{}\Delta\theta\vert{} > 18^\circ$, se anula la velocidad lineal ($v = 0.0\text{ m/s}$) y se aplica giro puro asegurando una velocidad angular mínima (`GIRO_MINIMO = 0.35\text{ rad/s}`) para vencer la fricción estática del simulador.
   - Si está orientado, avanza modulando su velocidad lineal hasta $0.35\text{ m/s}$ con radio de aceptación de celda `RADIO_WAYPOINT = 0.22 m`.
3. **Corte Reactivo con Telémetro Láser:** Si la odometría acumula deriva y el haz central (`values[90]`) detecta una pared a menos de $0.22\text{ m}$, el robot frena en seco y valida el *waypoint* de inmediato, evitando colisiones mecánicas y reanudando el siguiente tramo.

---

## Codificación de Estados y Colores en WebGUI

| Elemento | Color | Valores RGB | Significado en la Ejecución |
| :--- | :--- | :--- | :--- |
| **Obstáculo Real** | Negro | `[0, 0, 0]` | Paredes y muebles detectados en el plano. |
| **Zona Libre** | Blanco | `[255, 255, 255]` | Celdas pendientes de cobertura. |
| **Obstáculo Virtual** | Cian | `[255, 255, 0]` | Celdas ya planificadas en la fase de barrido. |
| **Punto Crítico** | Rosa | `[255, 105, 180]` | Celdas donde el robot se queda sin salidas contiguas. |
| **Retorno Activo** | Granate | `[0, 0, 160]` | Celda objetivo seleccionada para reconectar con BFS. |
| **Limpieza Física** | Verde | `[50, 205, 50]` | Celdas visitadas con éxito durante el movimiento en Gazebo. |
| **Robot / Cabezal** | Azul | `[255, 0, 0]` | Posición instantánea del robot en la rejilla. |
| **Rejilla** | Gris | `[60, 60, 60]` | Líneas de división de las celdas de $0.30\text{ m}$. |

---

## Vídeo de la Implementación


https://github.com/user-attachments/assets/4d85fe30-08ea-443a-b5d1-e43fef1d4d18



---

## Resultado final



---

## Conclusiones

- **Robustez de la Calibración por Mínimos Cuadrados:** Reemplazar factores de escala fijos por una transformación matricial ajustada elimina los errores de desalineación entre el marco de simulación y el plano en píxeles.
- **Efectividad del Barrido Determinista (BSA):** La política de persistencia recta complementada con prioridad fija (Norte $\rightarrow$ Este $\rightarrow$ Sur $\rightarrow$ Oeste) maximiza pasadas paralelas uniformes y reduce las maniobras de giro redundantes.
- **Seguridad Híbrida (Global + Reactiva):** La combinación de una rejilla métrica inflada por márgenes de seguridad junto con la supervisión en tiempo real del telémetro láser previene bloqueos por deriva odometría o rozamiento en esquinas.

---

- **Autora:** María Yagüe Llamas  
- **Asignatura:** Robótica de Servicio
# Práctica 1: Localized Vacuum Cleaner

El objetivo de esta práctica es implementar la lógica de navegación y cobertura sistemática para una aspiradora autónoma aprovechando que el robot conoce en todo momento su localización en el entorno simulado y dispone del mapa de la vivienda (`mapgrannyannie.png`). 
Además, se busca maximizar el porcentaje de área barrida mediante descomposición en celdas, planificación en rejilla y control reactivo de trayectoria.

---

## Librerías y APIs Utilizadas

* **Frequency:** Controla la frecuencia de ejecución del bucle (`Frequency.tick()`) para asegurar un ciclo regular de lectura y actuación.
* **HAL (Hardware Abstraction Layer):** Proporciona la interfaz de comunicación con los sensores y actuadores del robot:
  * `HAL.getPose3d()`: Obtiene la posición en el mundo ($x$, $y$) y la orientación ($\text{yaw}$).
  * `HAL.setV(v)` / `HAL.setW(w)`: Envía los comandos de velocidad lineal y angular.
* **WebGUI:** Permite cargar la imagen del entorno (`WebGUI.getMap()`) y renderizar la matriz visual de seguimiento y depuración en tiempo real (`WebGUI.showNumpy()`).
* **NumPy:** Utilizada para binarizar el mapa, gestionar la matriz de estados de la rejilla y operar sobre las imágenes.
* **Collections (deque):** Empleada para implementar una cola eficiente en el algoritmo BFS (*Breadth-First Search*).

---

## Arquitectura y Lógica de la Solución

A diferencia de una aproximación reactiva ciega (como espirales simples o rebotes con bumper), la solución se divide en dos fases estructuradas:

### 1. Planificación Global en Rejilla (BSA / Descomposición Celular)
1. **Discretización del entorno:** Se toma el mapa binarizado de la casa y se discretiza en una rejilla con celdas de $35 \times 35$ píxeles (equivalente al diámetro real del robot). Si cualquier pixel dentro de la celda contiene un obstáculo, toda la celda se marca como obstáculo real.
2. **Generación de ruta por prioridades:** Se define un orden de movimiento preferente (Norte, Este, Sur, Oeste). El algoritmo avanza celda a celda marcando las zonas visitadas como obstáculos virtuales para no regresar sobre ellas innecesariamente.
3. **Detección de puntos críticos y retorno (BFS):** Cuando el robot se queda encerrado entre paredes y celdas ya visitadas, registra la posición actual como **Punto Crítico**. A continuación, busca la celda libre no visitada más cercana (**Punto de Retorno**) y calcula el camino más corto hacia ella usando BFS antes de continuar la cobertura.

### 2. Ejecución Física y Control Cinemático
1. Una vez planificada la secuencia completa de *waypoints*, el robot en Gazebo ejecuta la trayectoria celda a celda.
2. Se implementa un controlador angular:
   * Si la diferencia angular entre la orientación actual y el objetivo supera los 20°, el robot detiene su avance lineal ($v = 0.0\text{ m/s}$) y rota sobre su eje para encarar la celda destino.
   * Una vez orientado, avanza a velocidad lineal ($v = 0.22\text{ m/s}$) corrigiendo la orientación de forma proporcional.
3. Conforme el robot alcanza físicamente el radio de aceptación de cada celda ($0.6\text{ m}$), esta se marca visualmente como limpiada en tiempo real.

---

## Transformación de Coordenadas (Gazebo 3D $\leftrightarrow$ Rejilla 2D)

Para mapear de manera bidireccional las coordenadas métricas del simulador con los índices de fila y columna de la rejilla, se aplica una transformación afín ajustada a la escala y el centro del mapa:

### Mundo a Rejilla (`world_to_grid`)
$$\text{px} = C_X - (x + 0.6) \cdot S$$
$$\text{py} = C_Y + (y - 1.0) \cdot S$$

$$\text{col} = \lfloor \text{px} / \text{tam\_celda} \rfloor, \qquad \text{row} = \lfloor \text{py} / \text{tam\_celda} \rfloor$$

### Rejilla a Mundo (`grid_to_world`)
$$x = \frac{C_X - \text{px}}{S} - 0.6$$
$$y = \frac{\text{py} - C_Y}{S} + 1.0$$

Donde:
* $S = 25.0\text{ px/m}$ (factor de escala).
* $C_X = \frac{\text{ancho}}{2} + 105.0$
* $C_Y = \frac{\text{alto}}{2} + 50.0$

---

## Codificación de Estados y Colores (WebGUI)

Para la depuración visual en la interfaz web se implementó una codificación por colores en la rejilla:

| Elemento | Color | Descripción |
| :--- | :--- | :--- |
| **Obstáculo Real** | Negro (`0, 0, 0`) | Muros y mobiliario detectados en el mapa original. |
| **Zona Libre** | Blanco (`255, 255, 255`) | Celdas transitables pendientes de limpieza. |
| **Obstáculo Virtual** | Amarillo (`255, 255, 0`) | Celdas marcadas durante la fase de planificación teórica. |
| **Punto Crítico** | Rosa (`255, 105, 180`) | Celdas donde el robot no encuentra camino libre directo adyacente. |
| **Retorno Seleccionado** | Azul Oscuro (`0, 0, 160`) | Punto de retorno elegido para reconectar con BFS. |
| **Limpieza Real** | Verde (`50, 205, 50`) | Celdas alcanzadas y limpiadas físicamente por el robot en Gazebo. |
| **Cabezal / Robot** | Rojo (`255, 0, 0`) | Posición instantánea del robot en la rejilla. |

---

## Vídeo de la Implementación



---

## Imágenes de la Implementación



---

## Conclusiones

* **Cobertura sistemática vs. reactiva:** El uso de una rejilla de ocupación junto con la localización del robot permite alcanzar porcentajes de cobertura cercanos al 100%, eliminando la aleatoriedad e ineficiencia de métodos ciegos como espirales o rebotes.
* **Resolución determinista de trampas:** La combinación de puntos críticos y búsqueda BFS garantiza que el robot nunca quede bloqueado en habitaciones cerradas o callejones sin salida.
* **Importancia de la calibración de marcos:** La correcta sincronización matemática entre el marco continuo de Gazebo y la matriz discreta del mapa es crucial para que el control de velocidad persiga con exactitud los puntos planificados sin acumular deriva.

---

* **Autora:** María Yagüe Llamas  
* **Asignatura:** Robótica de Servicio
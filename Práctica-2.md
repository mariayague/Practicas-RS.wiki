# Práctica 2: Drone Rescue (Rescue People)

El objetivo principal de esta práctica consiste en programar la lógica de navegación autónoma y percepción de un dron cuadricóptero para localizar y reconocer los rostros de náufragos o supervivientes perdidos en el mar, almacenar sus coordenadas espaciales relativas y gestionar de forma eficiente una batería simulada que incluye maniobras de retorno a base, aterrizaje, recarga y reanudación de la misión.

---

## Librerías
- **Frequency:** Utilizada para regular y estabilizar la frecuencia del bucle de ejecución a una tasa específica ($15\text{ Hz}$), garantizando un consumo predecible y sincronización con el simulador.
- **HAL (Hardware Abstraction Layer):** Contiene la interfaz de comunicación con los actuadores y sensores del robot en el simulador (Gazebo). Permite enviar órdenes de posición/velocidad (`set_cmd_pos`, `takeoff`, `land`) y recibir la telemetría del dron (`get_position`, cámaras ventral y frontal).
- **WebGUI:** Proporciona funciones de visualización gráfica en el navegador para depurar en tiempo real las imágenes de las cámaras del dron, superponiendo marcas de detección y el estado de la batería.
- **cv2 (OpenCV):** Empleada para el procesamiento visual, conversión a escala de grises, rotaciones afines multinivel de los fotogramas y la ejecución del clasificador en cascada (*Haar Cascades*) para la detección de rostros.
- **time:** Permite gestionar pausas temporales críticas durante maniobras bloqueantes (despegue, aterrizaje y tiempo de recarga).
- **math:** Utilizada para el cálculo de distancias euclidianas tridimensionales y euclidianas planas entre el dron, los *waypoints* y la base.

---

## Conversión de Coordenadas GPS a Metros Locales

Dado que la API del dron no procesa directamente coordenadas geográficas (latitud y longitud), es necesario transformar los puntos GPS a un marco de referencia cartesiano en metros:

- **Posiciones DMS originales:**
  - Barco de rescate (punto de partida / base `[0, 0, 0]`): `40º16’48.2” N, 3º49’03.5” W`
  - Supervivientes (área estimada inicial): `40º16’47.23” N, 3º49’01.78” W`

Mediante el conversor de [Montana State University (RCN)](https://rcn.montana.edu/Resources/Converter.aspx), se proyectaron las coordenadas al sistema **UTM (Zona 30T)**:
- **Barco:** Northing = $4459162\text{ m}$, Easting = $430492\text{ m}$
- **Supervivientes:** Northing = $4459132\text{ m}$, Easting = $430532\text{ m}$

### Marcos de referencia y traslación
- Marco UTM: Easting ($+X$), North ($+Y$).
- Marco local del dron: North ($+X$), West ($+Y$), Altura ($+Z$).

Tomando el barco como origen local $(0,0)$, el desplazamiento relativo en metros hacia la zona de supervivientes se calcula como:

$$\text{TARGET\_X} = \text{Northing}_{\text{barco}} - \text{Northing}_{\text{supervivientes}} = 4459162 - 4459132 = 30.0\text{ m}$$
$$\text{TARGET\_Y} = \text{Easting}_{\text{barco}} - \text{Easting}_{\text{supervivientes}} = 430492 - 430532 = -40.0\text{ m}$$

---

## Detalles de la práctica

La misión se divide en tres fases principales coordinadas por una máquina de estados implícita y monitorización continua:

1. **Despegue y aproximación inicial:** El dron despega a una altitud de crucero constante de $3.0\text{ m}$ y navega hacia el punto central calculado del área de náufragos (`TARGET_X`, `TARGET_Y`).
2. **Barrido de Waypoints y Percepción:** Sigue una trayectoria estructurada de puntos clave cubriendo el radio estimado de dispersión. Durante esta fase se procesa activamente la cámara ventral en busca de náufragos.
3. **Gestión energética de retorno (RTH):** Si el nivel de batería cae por debajo del umbral del $45\%$, el dron interrumpe la exploración, regresa al origen `(0, 0)`, aterriza, recarga al $100\%$ y vuela de nuevo hacia el último punto pendiente desactivando la visión durante el trayecto de tránsito para optimizar recursos.

---

## Algoritmo

### 1. Detección Facial Invariante a la Rotación
Para la detección se hace uso del clasificador entrenado `haarcascade_frontalface_default.xml`. Dado que los náufragos en el agua pueden orientarse en cualquier ángulo con respecto al eje de la cámara cenital (ventral), el algoritmo realiza un barrido angular en cada fotograma capturado:

- Se convierte la imagen a escala de grises.
- Se itera sobre una lista de ángulos discretos: $\theta \in [0^\circ, 30^\circ, 60^\circ, \dots, 330^\circ]$.
  - Para ángulos ortogonales ($90^\circ, 180^\circ, 270^\circ$) se utilizan funciones nativas optimizadas de OpenCV (`cv2.rotate`).
  - Para los ángulos restantes se calcula la matriz afín con `cv2.getRotationMatrix2D` y se aplica `cv2.warpAffine`.
- Se evalúa `detectMultiScale(rotated_gray, scaleFactor=1.04, minNeighbors=1, minSize=(12, 12))`.
- Al encontrar una coincidencia positiva, se interrumpe la rotación del fotograma actual para reducir el coste computacional y se dibuja un recuadro verde indicador en la interfaz.

### 2. Filtrado Espacial y Registro Único de Supervivientes
Para evitar duplicados de una misma persona a lo largo de varios fotogramas o giros, se implementa una función de proximidad espacial `registered()`:

$$\text{distancia} = \sqrt{(x_{\text{dron}} - x_{\text{registrado}})^2 + (y_{\text{dron}} - y_{\text{registrado}})^2}$$

Si la distancia entre la posición actual del dron y cualquier persona previamente guardada es superior al umbral establecido ($3.0\text{ m}$), se almacena el nuevo objetivo asignándole un identificador numérico y sus coordenadas tridimensionales redondeadas.

### 3. Navegación por Waypoints y Control de Batería
El desplazamiento se realiza mediante consignas de posición (`HAL.set_cmd_pos`) operando en modo *Heads Free* ($az = 0.0\text{ rad}$):
- **Consumo:** En cada ciclo a $15\text{ Hz}$, se descuenta una tasa fija de consumo (`CONSUMO_POR_TICK = 0.035%`).
- **Criterio de llegada:** Se verifica mediante distancia euclidiana en el plano $XY$. Cuando el error de posición es inferior a $0.8\text{ m}$ ($0.6\text{ m}$ en la base), se da el objetivo por alcanzado.
- **Protocolo de recarga:** Al alcanzar el $45\%$ de batería restante, se suspende la rutina de búsqueda, se retorna a `(0, 0, ALTITUDE)`, se realiza aterrizaje asistido con `HAL.land()`, pausa de carga, nuevo `HAL.takeoff()` y retorno directo al waypoint pendiente.

---

## Resultados y Ejecución

Al concluir el recorrido por la totalidad de los waypoints de búsqueda, el dron regresa autónomamente a la base de partida sobre el barco, aterriza de forma segura e imprime en consola el listado definitivo de personas detectadas junto con sus coordenadas de localización para la posterior maniobra de resc
<img width="1520" height="390" alt="Screenshot from 2026-10-14 11-47-21" src="https://github.com/user-attachments/assets/2e9f1ced-84b9-49b4-b148-9036b3423bdb" />
ate:

```text
=== SUPERVIVIENTES REGISTRADOS ===
Persona_1 -> Coordenadas: X=30.12, Y=-40.05, Z=3.01
Persona_2 -> Coordenadas: X=37.45, Y=-30.58, Z=2.99
...
Ruta completada. Aterrizando en la base...
```

Uploading drone_rescue.mp4…


---

## Conclusión

Esta práctica ilustra la integración de algoritmos de visión por computador con sistemas de navegación autónoma y toma de decisiones en vehículos aéreos no tripulados (UAV). El tratamiento de invariancia ante rotaciones para la detección de características biométricas resulta indispensable en tomas cenitales marítimas. Asimismo, la inclusión de una lógica de gestión de autonomía mediante estados de seguridad garantiza la integridad de la plataforma robótica frente a misiones prolongadas en entornos no estructurados.

---
- **Autora:** María Yagüe Llamas
- **Grado:** Ingeniería de Robótica Software
- **Asignatura:** Robótica Móvil
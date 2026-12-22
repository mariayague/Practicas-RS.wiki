# Práctica 6: End-to-End Visual Control

## 1. Introducción

En esta práctica se programa un coche de Fórmula 1 con cámara frontal para que recorra un circuito siguiendo una línea roja situada en el centro de la pista. A diferencia de la práctica de Robótica Móvil, donde la solución era algorítmica (procesado de imagen con OpenCV y controladores PID), aquí el control lo hace una red neuronal: recibe la imagen de la cámara y predice directamente la velocidad lineal **V** y la velocidad angular **W**.

La técnica se llama Behavior Cloning o Imitation Learning: la red aprende imitando a un experto. El trabajo se divide en tres pasos:

1. Recoger un dataset supervisado en el que un experto pilota el coche siguiendo bien la línea.
2. Elegir un modelo neuronal (PilotNet) y entrenarlo con ese dataset.
3. Programar la aplicación para que, en cada iteración, pase la imagen por la red y envíe sus salidas (V y W) a los actuadores.


## 2. Visión general

| Fase | Dónde se hace | Qué produce |
|---|---|---|
| Grabar el dataset | Unibotics (RoboticsAcademy en Docker) | Imágenes `.png` y `label.csv` |
| Analizar los datos y balancear | Google Colab | Histogramas y conjunto de entrenamiento balanceado |
| Entrenar la red | Google Colab (GPU T4) | `model_single.onnx` |
| Controlar el coche | Unibotics | Conducción con la red |

## 3. Requisitos

| Requisito | Cómo se cumple |
|---|---|
| Dataset propio con un experto propio | El experto es el siguelíneas de Robótica Móvil (máscara roja en HSV, centroide y control PD) con un grabador añadido |
| No usar el circuito simple para entrenar | El circuito simple se reservó para evaluar |
| Variedad de circuitos, sentidos y arranques | Se entrenó en tres circuitos distintos, tanto en sentido horario como antihorario |
| Balancear el dataset | Balanceo del conjunto de entrenamiento por intervalos de W (sección 6) |
| Aumentado de datos | Variación de brillo y espejo horizontal con cambio de signo de W |
| Recortar la imagen bajo el horizonte | Se usa solo la mitad inferior de la imagen |
| Modelo neuronal (PilotNet) | Red convolucional tipo PilotNet con dos salidas (V y W) |
| Inferencia en cada iteración y envío de V y W | Bucle de control con `onnxruntime` (sección 9) |
| Completar varios circuitos | Vuelta completa en el circuito simple, en ambos sentidos (sección 10) |

## 4. Grabación del dataset

### 4.1 El experto

El experto es el siguelíneas de la práctica de Robótica Móvil, que ya completa los circuitos. Su funcionamiento:

1. **Segmenta la línea roja** pasando la imagen a HSV y usando dos rangos de rojo (el rojo aparece en los dos extremos del canal H). La máscara se limpia con un desenfoque gaussiano y operaciones morfológicas (dilatación y erosión).
2. **Calcula el centroide** de la línea con los momentos de la máscara.
3. **Calcula el error** como la diferencia entre el centro de la imagen y la coordenada x del centroide.
4. Un **controlador PD** calcula la velocidad angular W a partir de ese error. La velocidad lineal V baja linealmente con el tamaño del error: va al máximo cuando el coche está centrado y al mínimo cuando el error es grande.
5. Si **pierde la línea**, el coche se para y gira sobre sí mismo hacia el último lado en el que giraba.

Parámetros del experto durante la grabación:

| Parámetro | Valor |
|---|---|
| Velocidad lineal V (mínima / máxima) | 4,0 / 7,0 |
| PD con error de 60 px o menos (Kp / Kd) | 0,005 / 0,0015 |
| PD con error mayor de 60 px (Kp / Kd) | 0,002 / 0,004 |
| Error de referencia para escalar V | 65 px |
| Límite de W | ±2 rad/s |
| Giro de búsqueda al perder la línea | 0,8 rad/s |

### 4.2 Qué se guarda

- **Se guarda 1 imagen cada 15 iteraciones** del bucle de control, para no acumular miles de imágenes casi idénticas.
- **Se guarda la imagen limpia.** El siguelíneas dibuja un círculo verde sobre el centroide; ese círculo se pinta en la imagen de trabajo y lo que se guarda es una copia hecha antes, para que la red nunca vea algo que no existirá durante la inferencia.
- **No se graba cuando el experto no ve la línea**, porque en esos fotogramas el coche gira a ciegas y la etiqueta no sería buena.
- La etiqueta de cada imagen es la **V y la W que el experto ordena** en ese mismo fotograma.
- Las imágenes son de 640×480 en PNG, repartidas en carpetas `images_part_XX` de 5.000 imágenes. La grabación se detiene al llegar a 20.000.

Estructura del dataset:

```
images_part_01/ ... images_part_04/   (imágenes PNG)
label.csv                             (columnas: image, v, w)
```

El CSV se escribe y se vacía en cada fila, así que no se corrompe si se interrumpe el programa. Para llevar el dataset al ordenador se usa `docker cp` desde una terminal del PC, y después se comprime en un `.zip` y se sube a Google Drive para usarlo en Colab.

### 4.3 Sesiones grabadas

Se grabaron dos vueltas en sentido horario y dos en sentido antihorario de los circutos de Montmelo, Montecarlo y Nürburgring. El datset cuenta con 20.000 imagenes.

## 5. Análisis del dataset (histogramas)

Antes de entrenar se analiza el dataset con histogramas. 

### 5.1 V y W de todo el dataset

V y W de todo el dataset
<img width="2768" height="505" alt="image" src="https://github.com/user-attachments/assets/d907f52a-aafd-488e-8c86-c993647d75fe" />


| Variable | Media | Desviación típica | Mínimo | Máximo |
|---|---|---|---|---|
| V | 5,35 | 1,09 | 4,00 | 7,00 |
| W (rad/s) | 0,043 | 0,45 | | |

- **Giros:** 10.317 a la izquierda (W > 0) y 9.445 a la derecha (W < 0), un reparto bastante equilibrado.
- **Rectas:** el 47,7 % de las imágenes son casi rectas (|W| < 0,2).
- **W saturada:** ninguna imagen llega al límite de ±2 rad/s (0,0 %), así que el PD del experto no satura.

Observaciones:

- **W** tiene un pico muy marcado en torno a 0, que corresponde a las rectas, y colas simétricas hacia ambos lados que representan las curvas. La distribución es casi simétrica, con la media de W muy cercana a 0.
- **V** tiene un pico claro en 4,0 (unas 5.700 imágenes, cerca del 29 % del total), que es la velocidad mínima del experto. El resto de valores se reparte de forma bastante plana entre 4 y 7, con algo más de peso en las velocidades altas.

### 5.2 Relación entre V y W

Histograma 2D de V frente a W

<img width="483" height="373" alt="image" src="https://github.com/user-attachments/assets/903ddf88-d190-40dd-8bdf-d5dbc55dd828" />


V no es una variable independiente de W, sino casi una función de ella. Como el experto calcula V a partir del error de posición de la línea, la gráfica dibuja una forma de embudo:

- Con W cercana a 0 (coche centrado), V es máxima (hasta 7).
- A medida que |W| crece, V baja de forma progresiva.
- Con |W| de unos 0,4 rad/s o más, V se queda en el mínimo de 4,0.

Esto explica por qué V se puede predecir bien a partir de la imagen: depende de lo descentrada que esté la línea, y eso se ve en la imagen.

## 6. Balanceo del dataset

W antes y después de balancear, y validación

<img width="2768" height="331" alt="image" src="https://github.com/user-attachments/assets/0ca8c2a1-530f-48a7-8671-a5b1c1ec5d39" />


Izquierda: W del conjunto de entrenamiento antes de balancear. 
Centro: después de balancear. 
Derecha: validación (sin balancear).

Con casi la mitad de las imágenes en rectas, una red entrenada tal cual aprendería a ir recto y fallaría en las curvas. Por eso se balancea solo el conjunto de entrenamiento:

- Se divide el rango de W en 20 intervalos.
- Se limita el número de imágenes por intervalo a dos veces la mediana de los intervalos con datos (tope por intervalo: 665). Los intervalos que se pasan del tope se submuestrean al azar.
- El pico central, que dominaba claramente, queda muy recortado y la distribución es mucho más repartida.
- El conjunto de entrenamiento pasa de 16.000 a 6.988 imágenes (alrededor del 44 %).

La validación (4.000 imágenes) no se balancea a propósito: representa la distribución real que verá el coche, con muchas rectas.

## 7. Entrenamiento

El entrenamiento se hace en un cuaderno de Google Colab con GPU (T4), porque en CPU resulta mucho más lento.

### 7.1 Preprocesado

Se aplica a cada imagen antes de entrar en la red y se repite idéntico en el código de control:

1. **Recorte:** se descarta la mitad superior de la imagen (cielo y horizonte, a partir de la fila 240 de 480) y se conserva la inferior, donde está la carretera y la línea.
2. **Redimensionado** a 200×66 (ancho × alto), el tamaño de entrada clásico de PilotNet.
3. **Formato:** color en orden BGR (el de OpenCV, sin convertir) y valores escalados entre 0 y 1.

Para no leer miles de PNG en cada época, el preprocesado se hace una sola vez y las imágenes se guardan en un único array en memoria.

### 7.2 Separación en entrenamiento y validación

Se reserva un 20 % para validación, pero por bloques de 100 fotogramas consecutivos. Si se separara al azar, la validación contendría imágenes casi idénticas a las de entrenamiento y el error saldría engañosamente bajo.

### 7.3 Aumentado de datos

Solo en entrenamiento:

| Técnica | Valor | Para qué |
|---|---|---|
| Variación de brillo | factor aleatorio entre 0,8 y 1,2 | Robustez ante cambios de iluminación |
| Espejo horizontal | 50 % de probabilidad | Duplicar la variedad de curvas y equilibrar lados |

En el espejo horizontal se invierte el signo de W (si se refleja la imagen, el giro necesario es el contrario) y V no cambia.

### 7.4 Arquitectura: PilotNet

Red convolucional inspirada en el modelo de NVIDIA para conducción autónoma. Entrada: imagen de 3×66×200.

| Capa | Detalle |
|---|---|
| Convolución 1 | 24 filtros, 5×5, paso 2, ReLU |
| Convolución 2 | 36 filtros, 5×5, paso 2, ReLU |
| Convolución 3 | 48 filtros, 5×5, paso 2, ReLU |
| Convolución 4 | 64 filtros, 3×3, ReLU |
| Convolución 5 | 64 filtros, 3×3, ReLU |
| Densa 1 | 100 neuronas, ReLU, con *dropout* de 0,3 |
| Densa 2 | 50 neuronas, ReLU |
| Densa 3 | 10 neuronas, ReLU |
| Salida | 2 neuronas (V y W) |

Las salidas se estandarizan (se les resta la media y se dividen entre la desviación típica) para que V y W tengan escala parecida en la pérdida. Como se usa el espejo, la media de W se fija en 0. Esa operación se deshace dentro del modelo exportado, de forma que en inferencia el modelo devuelve V y W en sus unidades reales.

### 7.5 Hiperparámetros

| Parámetro | Valor | Motivo |
|---|---|---|
| Épocas máximas | 40 | Margen de sobra; la validación se estabiliza pronto |
| Parada anticipada | paciencia de 8 épocas | Evita entrenar de más |
| Tamaño de lote | 64 | Compromiso entre estabilidad y memoria |
| Optimizador | Adam, tasa de aprendizaje 1e-3 | Valor estándar que converge bien en PilotNet |
| Planificador | ReduceLROnPlateau (paciencia 2) | Baja la tasa si la validación se estanca |
| Función de pérdida | MSE | Es una regresión (V y W continuas) |
| Selección del modelo | Mejor pérdida de validación | Se guarda la mejor época, no la última |

### 7.6 Evolución del entrenamiento

Curvas de pérdida y error absoluto

<img width="2395" height="316" alt="image" src="https://github.com/user-attachments/assets/1f7558f4-cf45-4bc6-95e3-0e0a7cdb2ada" />


El estrella marca la mejor época según la pérdida de validación.

| Época | Train (MSE norm.) | Validación (MSE norm.) | MAE V | MAE W (rad/s) |
|---|---|---|---|---|
| 1 | 0,8320 | 0,1171 | 0,231 | 0,075 |
| 4 (mejor) | 0,1208 | 0,0430 | 0,165 | 0,059 |
| 12 (última) | 0,0570 | 0,0512 | 0,222 | 0,075 |

- El entrenamiento se detuvo en la **época 12** por parada anticipada; la **mejor época fue la 4**, con una pérdida de validación de 0,0430.
- La pérdida de entrenamiento baja de forma continua, mientras que la de validación se estanca desde la época 4: más épocas no mejoran la generalización.
- El MAE de V **empeora después de la época 4** (de 0,165 a 0,222), mientras que el de W se mantiene estable en torno a 0,07. Es una señal leve de sobreajuste en V, y es la razón por la que se conserva el modelo de la mejor época y no el final.
- La pérdida de entrenamiento parte de un valor mucho más alto que la de validación porque se calcula con aumentado de datos y *dropout* activos, y sobre un conjunto balanceado con más curvas.

### 7.7 Exportación

El modelo se exporta a **ONNX**, el único formato que admite RoboticsAcademy. El exportador de PyTorch guarda los pesos en un archivo aparte (`model.onnx.data`), así que se vuelve a guardar el modelo con los pesos dentro (`model_single.onnx`), que es el que se sube a Unibotics desde la interfaz web del ejercicio.

## 8. Métricas del modelo

Errores en unidades reales sobre el conjunto de validación (4.000 imágenes, sin balancear), con el modelo de la mejor época:

| Variable | MAE | RMSE | R² |
|---|---|---|---|
| V | 0,165 | 0,202 | 0,964 |
| W (rad/s) | 0,059 | 0,104 | 0,937 |

Para tener una referencia de escala: V varía entre 4 y 7, y W tiene una desviación típica de 0,45 rad/s. La red explica más del 93 % de la variación de las etiquetas en ambas variables.

### Predicho frente a real

Predicho frente a real y errores
<img width="1047" height="649" alt="image" src="https://github.com/user-attachments/assets/e949f183-f252-4ada-a626-e0a4aeb8407e" />


Arriba: valor predicho frente al valor real del experto (la línea roja sería una predicción perfecta). Abajo: histograma de los errores.

- **W:** la nube sigue muy de cerca la diagonal, y el error está concentrado en torno a 0, con una dispersión muy pequeña. Hay muy pocos puntos con |W| grande (por encima de 1,3 rad/s) y en ellos la red tiende a quedarse corta, prediciendo menos giro que el experto.
- **V:** también sigue la diagonal, pero **satura alrededor de 6,6**: aunque el experto llegue a 7, la red casi nunca predice por encima de ese valor. Cuando el valor real es el mínimo (4,0), la predicción se reparte entre aproximadamente 3,5 y 4,5, y puede quedar por debajo de 4.
- El histograma de error de V es ancho y con dos picos, con errores de hasta ±0,4, mientras que el de W es muy estrecho.

## 9. Código de control

Es la aplicación final que se ejecuta en Unibotics y conduce el coche con la red. En cada iteración:

1. Obtiene la imagen de la cámara.
2. Le aplica el mismo preprocesado que en el entrenamiento (recorte, 200×66, BGR, escala 0 a 1).
3. Ejecuta la inferencia con `onnxruntime` en CPU, suficiente para un modelo tan pequeño.
4. Limita la V y envía V y W al coche.


## 10. Resultados

La red se evaluó en el **circuito simple**, que queda reservado para evaluar. Con el modelo entrenado, el coche completa la vuelta al circuito simple en ambos sentidos, sin salirse de la línea.


### Vídeos

- Sentido horario:

https://github.com/user-attachments/assets/c3210f78-4c8b-4e7b-aba2-66674d76eed9

 

- Sentido antihorario:

https://github.com/user-attachments/assets/271d217d-13a6-4b06-8fe7-466d1b0e268f




### Análisis

- Completar el circuito simple, que no se usó para entrenar, indica que la red ha aprendido a seguir la línea y no a memorizar un circuito concreto.
- El error de validación de W es muy pequeño (MAE de 0,059 rad/s), y es la variable que decide si el coche se mantiene sobre la línea; por eso la conducción es correcta aunque V sea más imprecisa.
- La velocidad está acotada por dos cosas: la red no predice V por encima de unos 6,6, y en el control se limita V a 5,5 para conducir con margen. Esto fija el tiempo de vuelta mínimo con esta configuración; subir el límite de V acortaría el tiempo, a costa de más riesgo de salirse en las curvas.

## 11. Limitaciones y posibles mejoras

- **Sin ruido de recuperación.** El dataset se grabó con el experto conduciendo bien, así que contiene sobre todo imágenes con el coche centrado. La red no ha visto ejemplos de corrección tras una desviación grande, y no hay un comportamiento específico para cuando pierde la línea. Añadir perturbaciones aleatorias en la orden enviada al coche durante la grabación (guardando la etiqueta limpia del experto) daría más imágenes de recuperación.
- **Velocidad heredada del experto.** El experto va entre 4 y 7, y la red no predice por encima de unos 6,6.
- **Oscilaciones del experto.** En el término derivativo del PD, la variable `last_error` no se actualiza en el código, así que el término D actúa como una ganancia proporcional adicional.
- **Sin filtrado de W en el control.** Un suavizado exponencial de W reduciría las oscilaciones, a costa de una respuesta algo más lenta en curvas cerradas.
- **Más variedad de datos.** Más circuitos, ambos sentidos y arranques desde posiciones y orientaciones distintas darían una red más robusta (COMPLETAR: ajustar según lo grabado).
- **Pérdida ponderada.** Dar más peso a las curvas en la función de pérdida.

## 12. Conclusiones

Se ha construido el pipeline completo de *Behavior Cloning*: grabación con un experto propio (el siguelíneas de Robótica Móvil con un grabador), análisis y balanceo del dataset, entrenamiento de PilotNet en Colab y control en Unibotics con el modelo exportado a ONNX.

Las métricas de validación (R² de 0,964 en V y 0,937 en W) muestran que la red imita muy bien al experto, y el coche completa el circuito simple, que no se usó para entrenar, en los dos sentidos. La lección principal es que la calidad de la red está acotada por la del experto y el dataset: la velocidad máxima del experto y la ausencia de ejemplos de recuperación se trasladan directamente a la red.


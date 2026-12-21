# Práctica 6: End-to-End Visual Control
 
## 1. Introducción
 
En esta práctica se programa un coche de Fórmula 1 con cámara frontal para que recorra un circuito siguiendo una **línea roja** situada en el centro de la pista. A diferencia de la práctica de Robótica Móvil, donde la solución era algorítmica (procesado de imagen con OpenCV y controladores PID), aquí el control lo hace una **red neuronal**: recibe la imagen de la cámara y predice directamente la velocidad lineal **V** y la velocidad angular **W**.
 
La técnica se llama *Behavior Cloning* (o *Imitation Learning*): la red aprende imitando a un experto. El trabajo se divide en tres pasos:
 
1. Recoger un dataset supervisado en el que un experto pilota el coche siguiendo bien la línea.
2. Elegir un modelo neuronal (PilotNet) y entrenarlo con ese dataset.
3. Programar la aplicación para que, en cada iteración, pase la imagen por la red y envíe sus salidas (V y W) a los actuadores.
 
El enunciado valora especialmente que el dataset sea **propio** (basado en nuestro propio experto), que **no use el circuito simple** (reservado para evaluar) y que tenga la mayor variedad posible: distintos circuitos, ambos sentidos de giro y distintas posiciones y orientaciones de arranque.
 
## 2. Visión general
 
| Fase | Dónde se hace | Archivo | Qué produce |
|---|---|---|---|
| Grabar el dataset | Unibotics (RoboticsAcademy en Docker) | `grabar_dataset.py` (COMPLETAR nombre real) | Imágenes `.png` + `label.csv` |
| Entrenar la red | Google Colab (GPU) | `entrenamiento.ipynb` (COMPLETAR nombre real) | `model_single.onnx` |
| Analizar los datos | Google Colab | celdas de histogramas | Figuras y métricas |
| Controlar el coche | Unibotics | `control.py` (COMPLETAR nombre real) | Conducción con la red |
 
**Reparto de circuitos**
 
- Entrenamiento: Montreal, Montmeló y Nürburgring, en sentido horario y antihorario (COMPLETAR: confirmar los circuitos realmente grabados).
- Test: circuito simple (nunca visto por la red).
 
## 3. Requisitos del enunciado y cómo se cumplen
 
| Requisito | Cómo se cumple |
|---|---|
| Dataset propio con un experto propio | El experto es el siguelíneas de Robótica Móvil (máscara roja en HSV, centroide y control PD) con un grabador añadido |
| No usar el circuito simple para entrenar | El script de grabación aborta si el nombre del circuito contiene "simple" |
| Variedad: circuitos, sentidos, posiciones y orientaciones de arranque | Sesiones por circuito y sentido, con arranques desde posiciones distintas (COMPLETAR: detallar cómo se hizo) |
| Balancear el dataset | Balanceo del conjunto de entrenamiento por intervalos de W (sección 6) |
| Aumentado de datos | Variación de brillo y, opcionalmente, espejo horizontal con cambio de signo de W |
| Recortar la imagen por debajo del horizonte | Se usa solo la mitad inferior de la imagen |
| Modelo neuronal (PilotNet) | Red convolucional tipo PilotNet con dos salidas (V y W) |
| Inferencia en cada iteración y envío de V y W | Bucle de control con `onnxruntime` (sección 9) |
| Robustez si pierde la línea | Ruido de recuperación durante la grabación (sección 4.3) COMPLETAR: añadir otras medidas si las hay |
| Pocas oscilaciones | COMPLETAR: suavizado de W en el control, si se usa |
| Completar varios circuitos en el menor tiempo posible | Evaluación en la sección 10 |
 
## 4. Grabación del dataset
 
### 4.1 El experto
 
No hace falta que un humano pilote. El experto es el siguelíneas de la práctica de Robótica Móvil, que ya completa los circuitos. Su funcionamiento:
 
1. **Segmenta la línea roja** pasando la imagen a HSV y usando dos rangos de rojo (el rojo aparece en los dos extremos del canal H). La máscara se limpia con un desenfoque gaussiano y operaciones morfológicas (dilatación y erosión).
2. **Calcula el centroide** de la línea con los momentos de la máscara.
3. **Calcula el error** como la diferencia entre el centro de la imagen y la coordenada x del centroide.
4. Un **controlador PD** calcula la velocidad angular W a partir de ese error. La velocidad lineal V baja cuando el error es grande (frena en curva) y sube en recta.
5. Si **pierde la línea**, el coche para y gira sobre sí mismo hacia el último lado en el que giraba.
 
Parámetros del experto durante la grabación:
 
| Parámetro | Valor |
|---|---|
| Velocidad lineal V (mínima / máxima) | 4,0 / 7,0 |
| PD en recta (Kp / Kd), si el error es de 60 px o menos | 0,005 / 0,0015 |
| PD en curva (Kp / Kd), si el error supera 60 px | 0,002 / 0,004 |
| Error de referencia para escalar V | 65 px |
| Límite de W | ±2 rad/s |
| Giro de búsqueda al perder la línea | 0,8 rad/s |
 
### 4.2 Qué se guarda
 
El grabador se añadió al código del experto. Decisiones importantes:
 
- **Se guarda 1 imagen cada 15 iteraciones** del bucle de control. Si se guardara en cada iteración habría miles de imágenes casi idénticas.
- **Se guarda la imagen limpia.** El siguelíneas dibuja un círculo verde sobre el centroide; ese círculo se pinta en la imagen de trabajo y lo que se guarda es una copia hecha antes, para que la red nunca vea algo que no existirá durante la inferencia.
- **No se graba cuando el experto no ve la línea**, porque en esos fotogramas el coche gira a ciegas y la etiqueta no sería buena.
- Las imágenes son de 640×480 y se guardan en PNG, repartidas en carpetas `images_part_XX` de 5.000 imágenes.
 
Cada fila del `label.csv` contiene:
 
| Columna | Significado |
|---|---|
| `image` | Ruta relativa de la imagen |
| `v` | Velocidad lineal ordenada por el experto |
| `w` | Velocidad angular ordenada por el experto (sin ruido) |
| `circuit` | Circuito de la sesión |
| `direction` | Sentido de giro (horario o antihorario) |
| `perturbed` | 1 si en ese fotograma había un empujón de ruido en marcha, 0 si no |
 
El CSV se escribe y se vacía en cada fila, así que no se corrompe si se interrumpe el programa. Las sesiones se acumulan en la misma carpeta y la numeración continúa.
 
### 4.3 Ruido para aprender a recuperarse
 
Un experto perfecto solo genera imágenes con el coche centrado, y una red entrenada solo con eso no sabría reaccionar cuando se desvía. Para solucionarlo se **perturba la orden que se manda al coche**, pero **la etiqueta que se guarda es la orden limpia del experto**, es decir, lo que haría para corregir. Así el dataset contiene imágenes del coche descentrado con la corrección adecuada.
 
Hay dos componentes de ruido, que se suman a W solo al enviarla al coche:
 
| Componente | Valor |
|---|---|
| Empujones: probabilidad por iteración | 0,01 |
| Empujones: amplitud (signo aleatorio) | entre 0,3 y 0,8 rad/s |
| Empujones: duración | entre 5 y 20 iteraciones |
| Vibración fina del volante (desviación típica) | 0,05 rad/s |
| No se añade ruido si el error supera | 120 px |
 
El ruido se desactiva cuando el coche ya está muy desviado, para no empeorar una situación comprometida.
 
### 4.4 Sesiones grabadas
 
Antes de cada sesión se indican el circuito y el sentido en el script; todas las filas de esa sesión quedan etiquetadas.
 
| Circuito | Sentido | Nº de imágenes | % perturbadas |
|---|---|---|---|
| COMPLETAR | horario | COMPLETAR | COMPLETAR |
| COMPLETAR | antihorario | COMPLETAR | COMPLETAR |
| COMPLETAR | horario | COMPLETAR | COMPLETAR |
| COMPLETAR | antihorario | COMPLETAR | COMPLETAR |
| COMPLETAR | horario | COMPLETAR | COMPLETAR |
| COMPLETAR | antihorario | COMPLETAR | COMPLETAR |
| **Total** | | COMPLETAR | COMPLETAR |
 
Variedad en los arranques: COMPLETAR (por ejemplo, desde qué posiciones y orientaciones se empezó cada sesión).
 
Para llevar el dataset al ordenador se usa `docker cp` desde una terminal del PC, y después se comprime en un `.zip` y se sube a Google Drive para usarlo en Colab.
 
## 5. Análisis del dataset (histogramas)
 
Antes de entrenar se analiza el dataset con histogramas. No es solo descriptivo: justifica las decisiones de balanceo y ayuda a explicar el comportamiento posterior de la red.
 
### 5.1 Imágenes por circuito y sentido
 
![Imágenes por circuito y sentido](img/h1_imagenes_por_circuito.png)
 
*Qué se observa:* COMPLETAR (¿están equilibrados los dos sentidos de cada circuito?).
 
### 5.2 V y W por circuito y sentido
 
![V y W por circuito y sentido](img/h2_vw_por_circuito.png)
 
Cada fila es una sesión: V a la izquierda y W a la derecha.
 
*Qué se observa:* COMPLETAR (pico de W alrededor de 0, picos en los extremos por saturación, valores concentrados de V...).
 
### 5.3 Totales
 
![V y W de todo el dataset](img/h3_totales.png)
 
- V media: COMPLETAR, desviación típica: COMPLETAR.
- W media: COMPLETAR (cerca de 0 indica tantos giros a un lado como al otro).
- Giros a izquierda (W > 0): COMPLETAR. Giros a derecha (W < 0): COMPLETAR.
 
*Qué se observa:* COMPLETAR.
 
### 5.4 Comparación entre circuitos
 
![Comparación de distribuciones por circuito](img/h4_comparacion_densidad.png)
 
Las mismas distribuciones, superpuestas y normalizadas (densidad), para poder comparar circuitos con distinto número de imágenes.
 
| Circuito y sentido | % casi recto (\|W\| < 0,2) | % W saturada |
|---|---|---|
| COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR |
| **Total** | COMPLETAR | COMPLETAR |
 
*Qué se observa:* COMPLETAR (qué circuito tiene más curvas cerradas y cuál más rectas).
 
## 6. Balanceo del dataset
 
![W antes y después de balancear, y validación](img/h5_balanceo.png)
 
Izquierda: W del conjunto de entrenamiento antes de balancear. Centro: después de balancear. Derecha: validación (sin balancear).
 
Si una gran parte de las imágenes son rectas, una red entrenada tal cual aprendería a ir recto y fallaría en las curvas. Por eso se balancea **solo el conjunto de entrenamiento**:
 
- Se divide el rango de W en intervalos (COMPLETAR: número de intervalos usado).
- Se limita el número de imágenes por intervalo (COMPLETAR: tope usado). Los intervalos que se pasan del tope se submuestrean al azar.
- El conjunto de entrenamiento pasa de COMPLETAR a COMPLETAR imágenes.
 
La **validación no se balancea** a propósito: representa la distribución real que verá el coche.
 
## 7. Entrenamiento
 
El entrenamiento se hace en un cuaderno de Google Colab con GPU (T4), porque en CPU resulta mucho más lento.
 
### 7.1 Preprocesado
 
Se aplica a cada imagen antes de entrar en la red y se repite idéntico en el código de control:
 
1. **Recorte**: se descarta la mitad superior de la imagen (cielo y horizonte), y se conserva la inferior, donde está la carretera y la línea.
2. **Redimensionado** a 200×66 (alto 66, ancho 200), el tamaño de entrada clásico de PilotNet.
3. **Formato**: color en orden BGR (el de OpenCV, sin convertir), valores escalados entre 0 y 1.
 
Para no leer miles de PNG en cada época, el preprocesado se hace una sola vez y las imágenes se guardan en un único array.
 
### 7.2 Separación en entrenamiento y validación
 
Se reserva un 20 % para validación, pero por **bloques de fotogramas consecutivos** (COMPLETAR: tamaño del bloque, por ejemplo 100). Si se separara al azar, la validación contendría imágenes casi idénticas a las de entrenamiento y el error saldría engañosamente bajo.
 
### 7.3 Aumentado de datos
 
Solo en entrenamiento:
 
| Técnica | Valor | Para qué |
|---|---|---|
| Variación de brillo | factor aleatorio entre 0,8 y 1,2 | Robustez ante cambios de iluminación |
| Espejo horizontal (opcional) | 50 % de probabilidad | Duplicar la variedad de curvas y equilibrar lados |
 
En el espejo horizontal se **invierte el signo de W** (si se refleja la imagen, el giro necesario es el contrario) y V no cambia. COMPLETAR: indicar si se usó en el modelo final.
 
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
 
Las salidas se **estandarizan** (se les resta la media y se dividen entre la desviación típica del dataset) para que V y W tengan escala parecida en la pérdida. Esa operación se deshace dentro del modelo exportado, de forma que en inferencia el modelo devuelve V y W en sus unidades reales.
 
### 7.5 Hiperparámetros
 
| Parámetro | Valor | Motivo |
|---|---|---|
| Épocas máximas | 30 | La validación se estabiliza pronto |
| Parada anticipada | paciencia de 5 épocas | Evita entrenar de más |
| Tamaño de lote | 64 | Compromiso entre estabilidad y memoria |
| Optimizador | Adam, tasa de aprendizaje 1e-3 | Valor estándar que converge bien en PilotNet |
| Planificador | ReduceLROnPlateau (paciencia 2) | Baja la tasa si la validación se estanca |
| Función de pérdida | MSE | Es una regresión (V y W continuas) |
| Selección del modelo | Mejor pérdida de validación | Se guarda la mejor época, no la última |
 
### 7.6 Evolución del entrenamiento
 
![Curvas de pérdida](img/curvas_loss.png)
 
Mejor pérdida de validación (estandarizada): COMPLETAR, en la época COMPLETAR.
 
*Qué se observa:* COMPLETAR (si hay sobreajuste, por qué la pérdida de entrenamiento puede ser mayor que la de validación con aumentado y balanceo...).
 
### 7.7 Exportación
 
El modelo se exporta a **ONNX**, el único formato que admite RoboticsAcademy. El exportador nuevo de PyTorch guarda los pesos en un archivo aparte (`model.onnx.data`), así que se vuelve a guardar el modelo con los pesos dentro (`model_single.onnx`), que es el que se sube a Unibotics desde la interfaz web del ejercicio.
 
## 8. Métricas del modelo
 
Errores en unidades reales sobre el conjunto de validación:
 
| Variable | MAE | RMSE | R² |
|---|---|---|---|
| V | COMPLETAR | COMPLETAR | COMPLETAR |
| W | COMPLETAR | COMPLETAR | COMPLETAR |
 
### Predicho frente a real
 
![Predicho frente a real y errores](img/h6_pred_vs_real.png)
 
Arriba: valor predicho frente al valor real del experto (la línea roja sería una predicción perfecta). Abajo: histograma de los errores.
 
*Qué se observa:* COMPLETAR (dispersión, errores en los picos de saturación de W...).
 
## 9. Código de control
 
Es la aplicación final que se ejecuta en Unibotics y conduce el coche con la red. En cada iteración:
 
1. Obtiene la imagen de la cámara.
2. Le aplica **el mismo preprocesado** que en el entrenamiento (recorte, 200×66, BGR, escala 0 a 1).
3. Ejecuta la inferencia con `onnxruntime`.
4. Envía V y W al coche.
 
Ajustes propios del control (no dependen del entrenamiento):
 
| Ajuste | Qué hace | Valor final |
|---|---|---|
| Límite de V | Acota la velocidad lineal enviada | COMPLETAR |
| Suavizado de W | Filtro exponencial para reducir oscilaciones | COMPLETAR (o "no se usa") |
 
El recorte, el tamaño de entrada y el orden de canales deben ser idénticos a los del entrenamiento, o el coche interpretará mal las salidas de la red.
 
## 10. Resultados
 
Se evalúa en el **circuito simple**, que la red nunca vio durante el entrenamiento.
 
| Circuito | ¿Vuelta completa? | Tiempo de vuelta (s) | Observaciones |
|---|---|---|---|
| Simple (test) | COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR | COMPLETAR |
| COMPLETAR | COMPLETAR | COMPLETAR | COMPLETAR |
 
Vídeo del circuito simple: COMPLETAR (enlace).
 
### Análisis
 
COMPLETAR. Puntos que conviene comentar:
 
- Si completa el circuito simple, demuestra que la red ha aprendido a seguir la línea y no a memorizar circuitos.
- La velocidad está limitada por la del experto: la red no puede ir mucho más rápido de lo que vio en el dataset.
- Las oscilaciones tienen dos fuentes: las del propio experto y el ruido de las etiquetas.
- Comportamiento al perder la línea y papel de los fotogramas perturbados.
 
## 11. Limitaciones y posibles mejoras
 
- **Velocidad heredada del experto.** El experto va entre 4 y 7, así que la red tampoco ha visto velocidades altas.
- **Oscilaciones del experto.** En el término derivativo del PD, `last_error` no se actualiza en el código, por lo que el término D actúa como una ganancia proporcional adicional (borrar esta línea si se corrige).
- **Recuperación.** Más frecuencia de ruido durante la grabación daría más fotogramas de corrección.
- **Pérdida ponderada.** Dar más peso a las curvas o a los fotogramas perturbados.
- COMPLETAR: otras ideas.
 
## 12. Conclusiones
 
COMPLETAR. Idea principal para desarrollar: la calidad de la red está acotada por la calidad del experto y del dataset, y la velocidad y las oscilaciones del experto se trasladan directamente a la red.
 
## 13. Cómo reproducirlo
 
1. **Grabar**: ejecutar el script de grabación en Unibotics, cambiando antes `CIRCUIT` y `DIRECTION` para cada sesión (nunca el circuito simple).
2. **Copiar el dataset al PC**:
   ```bash
   docker cp NOMBRE_CONTENEDOR:/tmp/dataset_e2e_v2 ./mi-dataset
   ```
3. **Comprimir y subir a Drive**: crear un `.zip` con `label.csv` y las carpetas `images_part_XX`.
4. **Entrenar** en Colab con GPU: montar Drive, descomprimir en `/content`, preprocesar, entrenar y exportar.
5. **Subir** `model_single.onnx` a Unibotics desde la interfaz web del ejercicio.
6. **Ejecutar** el código de control con el editor en **Python**.
 
## 14. Archivos
 
| Archivo | Descripción |
|---|---|
| `grabar_dataset.py` | Grabación del dataset en Unibotics |
| `entrenamiento.ipynb` | Entrenamiento, histogramas y exportación a ONNX en Colab |
| `model_single.onnx` | Modelo entrenado |
| `control.py` | Código de control con la red, en Unibotics |
| `img/` | Figuras de los histogramas y gráficas |
 
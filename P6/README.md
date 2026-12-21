# Práctica 6 - End to End Visual Control

El objetivo de esta práctica es sustituir el controlador clásico de seguimiento de línea (basado en procesamiento de imagen con OpenCV y PID) por una red neuronal entrenada mediante **Deep Learning** (**Imitation Learning**). En lugar de programar reglas explícitas para localizar el centroide de la línea roja, el modelo recibe directamente la imagen de la cámara frontal del coche y predice en cada iteración la velocidad lineal (`V`) y la velocidad angular (`W`) necesarias para completar el recorrido de forma estable, con el menor tiempo y las mínimas oscilaciones posibles.

Para favorecer la generalización, generé un dataset propio reutilizando mi controlador PID de la asignatura Robótica Móvil en los tres circuitos disponibles (**Montmeló**, **Montreal** y **Nürburgring**), dejando el **circuito simple** para evaluar el modelo.

He utilizado la documentación de usuario de Unibotics para esta práctica: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/end_to_end_visual_control/

## Funcionamiento general

El desarrollo se organiza en cuatro fases: recogida de datos con el experto, limpieza y preparación del dataset, entrenamiento y exportación a ONNX, e inferencia en tiempo real dentro del simulador.

### 1. Recogida del dataset propio

El contenedor Docker (`jderobot/robotics-backend:4.10.3`) se lanzó montando un volumen local para almacenar las imágenes y el archivo `train.csv` directamente en el equipo sin perderlos al cerrar el contenedor.

El controlador experto segmenta la línea roja en HSV y aplica un PID para la velocidad angular y un PD para la velocidad lineal. Para conseguir variedad (sin fotogramas redundantes), se incorporaron dos criterios:

- **Submuestreo adaptativo:** `CURVE_STRIDE = 6` en curva (`|W| >= 0.15`) y `STRAIGHT_STRIDE = 15` en recta, manteniendo una proporción equilibrada entre rectas y giros.
- **Vueltas en ambos sentidos y recuperaciones:** recorridos completos en sentido normal e inverso (rotando el vehículo 180 grados en Gazebo), además de arranques descentrados y en ángulo oblicuo (`*_recup`) para capturar correcciones hacia la línea.

En total se grabaron **10.500 muestras válidas** con resolución `480x640`:

| Circuito | Sentido normal | Sentido inverso | Recuperaciones | Total | Peso (%) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Montmeló | 1.300 | 1.300 | 700 | 3.300 | 31,4 % |
| Montreal | 1.300 | 1.500 | 1.000 | 3.800 | 36,2 % |
| Nürburgring | 1.300 | 1.400 | 700 | 3.400 | 32,4 % |
| **Total** | **3.900** | **4.200** | **2.400** | **10.500** | **100 %** |

### 2. Limpieza y preparación del dataset (`preparar_dataset.py`)

Se ejecutó `preparar_dataset.py` para dejar los datos listos antes de entrenar:

- **Filtrado de picos extremos:** se descartan las filas con `|W| > W_MAX` (`W_MAX = 2.0`), eliminando las 47 muestras anómalas (0,45 %) causadas por el término derivativo del PID, y se exporta el resultado limpio a `train_clean.csv` (10.453 muestras).
- **División estratificada 80/20:** el rango `[-2.0, 2.0]` se divide en 20 intervalos de 0,2 rad/s con `np.linspace(-W_MAX, W_MAX, 21)` y cada muestra se asigna a su bin mediante `np.digitize`. Con `VAL_RATIO = 0.2` y semilla fija (`SEED = 42`), se separa cada bin por separado (si un bin tiene una sola muestra va a entrenamiento; en el resto se toma `max(1, int(round(len(b_rows) * VAL_RATIO)))` para validación) y se barajan ambos subconjuntos con `rng.permutation`, generando `train_split.csv` (8.362 muestras) y `val_split.csv` (2.091 muestras).
- **Resumen estadístico y gráfica:** imprime `min`, `max`, media y desviación estándar de `V` y `W`, el porcentaje de recta (`|W| < 0.05`), izquierda (`W >= 0.05`) y derecha (`W <= -0.05`), y genera `distribucion_limpia.png` (40 bines para `V` y 50 para `W`).

### 3. Entrenamiento y exportación (`entrenar_pilotnet.py`)

El script utiliza rutas relativas (`DATASET_DIR = "."`), por lo que debe ejecutarse desde la misma carpeta que contiene `images/`, `train_split.csv` y `val_split.csv`. Sus componentes principales son:

- **Preprocesado (`preprocess_image`):** recorte de la parte superior mediante `CROP_TOP = 200` (`img[200:480, :]`) para que la red se centre en la parte inferior de la imagen, por debajo de la línea del horizonte (eliminando cielo y fondo). Después se redimensiona a `200x66` con `cv2.INTER_AREA`, se convierte a espacio YUV (`cv2.COLOR_BGR2YUV`) y se normalizan los píxeles al rango `[-1, 1]`.
- **Aumento de datos (`F1Dataset`):** aplicado únicamente durante entrenamiento. Combina volteo horizontal aleatorio (probabilidad `0.5`) invirtiendo el signo de `w`, ajustes suaves de brillo y contraste con `cv2.convertScaleAbs` (`alpha` en `[0.8, 1.2]`, `beta` en `[-25, 25]`) sin alterar el tono rojo, y bandas aleatorias de sombra horizontales o verticales en `apply_random_shadow` (factor entre `0.55` y `0.85`).
- **Normalización de salidas:** mapeo lineal a `[-1, 1]` acorde al rango real capturado (`V_CENTER = 5.25`, `V_SCALE = 2.25` para `[3.0, 7.5]`; `W_CENTER = 0.0`, `W_SCALE = 2.0` para `[-2.0, 2.0]`).
- **Arquitectura (`PilotNet`):** cinco capas convolucionales (24, 36 y 48 filtros `5x5` con *stride* 2, seguidas de dos capas de 64 filtros `3x3` con *stride* 1) y bloque denso (`64*1*18 -> 100 -> 50 -> 10 -> 2`), con activaciones `ELU` y regularización `Dropout(0.3)` y `Dropout(0.2)`.
- **Pérdida y optimización:** en `weighted_mse` el error angular pesa tres veces más que el lineal (`W_LOSS_WEIGHT = 3.0`), dado que una desviación en `W` saca el vehículo de la pista mucho antes que una imprecisión en `V`. Se emplea `Adam` (`LR = 1e-3`), `BATCH_SIZE = 64`, `ReduceLROnPlateau` (`factor = 0.5`, `patience = 3`) y *early stopping* (`PATIENCE = 8`).
- **Exportación a ONNX (`PilotNetExport`):** el mejor checkpoint (`best_pilotnet.pt`) se envuelve en una clase que aplica la desnormalización con los buffers `scale` y `center`. De este modo `model.onnx` devuelve `V` y `W` directamente en unidades reales. La comprobación numérica frente a PyTorch arrojó una diferencia máxima de `2.38e-07`.

### 4. Inferencia en tiempo real (`inferencia_pilotnet.py`)

El código cargado en Unibotics replica exactamente `preprocess(img_bgr)` y ejecuta un bucle infinito:

- Obtiene la ruta de `model.onnx` mediante `model_path_func`, precarga CUDA/cuDNN con `onnxruntime.preload_dlls()` y abre la sesión de `onnxruntime.InferenceSession` priorizando `CUDAExecutionProvider` con respaldo en `CPUExecutionProvider`.
- Si `HAL.getImage()` devuelve `None`, envía velocidad lineal y angular nulas (`0.0`).
- Acota las predicciones con `np.clip` a `[3.0, 7.5]` para `V` y `[-2.0, 2.0]` para `W`.


## Balanceo del dataset

En esta práctica el equilibrio del dataset no se realiza aplanando artificialmente el histograma mediante *oversampling* o *undersampling* de bines en `preparar_dataset.py`, sino combinando tres mecanismos complementarios a lo largo del flujo de trabajo:

- **Pre-balanceo durante la captura:** el submuestreo adaptativo (`STRAIGHT_STRIDE = 15` frente a `CURVE_STRIDE = 6`) evita que las rectas dominen la grabación, como suele ocurrir al capturar a frecuencia fija. Además, recorrer Montmeló, Montreal y Nürburgring en sentido normal e inverso compensa la asimetría propia de cada trazado (sobre el conjunto original de 10.500 muestras el reparto quedó en 21,9 % recta, 38,2 % izquierda y 40,0 % derecha, con un peso muy similar entre circuitos: 31,4 %, 36,2 % y 32,4 %).
- **Limpieza, reparto estratificado y comprobación en `preparar_dataset.py`:** el script no añade ni duplica muestras; su función es eliminar los 47 valores extremos (`|W| > 2.0`), comprobar las estadísticas de simetría y realizar un particionado estratificado por intervalos de `W` de 0,2 rad/s. De esta forma tanto `train_split.csv` como `val_split.csv` mantienen exactamente la misma proporción de rectas, giros suaves y curvas cerradas.
- **Refuerzo en entrenamiento (`entrenar_pilotnet.py`):** el volteo horizontal aleatorio al 50 % invirtiendo el signo de `w` garantiza simetría entre giros a izquierda y derecha. Asimismo, la pérdida ponderada (`W_LOSS_WEIGHT = 3.0`) compensa que `W` tenga menor peso relativo frente a `V` y prioriza la precisión angular en curva.

Con este enfoque se mantiene una distribución natural (campana centrada en cero en lugar de un histograma completamente plano), evitando que el coche se vuelva nervioso en recta por sobreentrenar con curvas extremas repetidas. Solo sería necesario añadir *oversampling* en las colas (`|W| > 1.5`) si se detectase falta de giro en curvas muy cerradas.

De forma complementaria al balanceo, antes de introducir las imágenes en la red se recorta la parte superior con `CROP_TOP = 200` (`img[200:480, :]`). Este paso no modifica el reparto de clases, pero elimina cielo y elementos del entorno que no aportan información de conducción para que PilotNet se centre en la parte inferior de la imagen, por debajo de la línea del horizonte, donde aparecen la pista y la línea roja. El mismo recorte se aplica durante la inferencia en `inferencia_pilotnet.py` para mantener coherencia entre ambas fases.


## Capturas durante la creación del dataset

Aquí se muestran capturas tomadas durante la recogida de datos con el controlador experto, tanto en alguno de los recorridos completos como en las maniobras de recuperación:

- Captura de imágenes con el experto:

<img width="820" height="283" alt="montreal" src="https://github.com/user-attachments/assets/547a17c6-1f84-4aa9-abaa-3606d97acd93" />


<img width="821" height="287" alt="nurburgring" src="https://github.com/user-attachments/assets/a685d7a5-5799-4d4a-b83d-eb00a5a8dde2" />


- Arranque descentrado de recuperación (`*_recup`):


<img width="821" height="560" alt="nurburgring_recup" src="https://github.com/user-attachments/assets/288a2fb5-03f3-4cf2-9e4e-2358a016c819" />


## Salida del entrenamiento

Registro de consola obtenido al ejecutar `entrenar_pilotnet.py` en GPU:

```text
$ python3 entrenar_pilotnet.py
Dispositivo de entrenamiento: cuda
Train: 8362 | Val: 2091
Época 01/40 | train_loss=0.14392 | val_loss=0.06398 | lr=1.00e-03  <-- mejor
Época 02/40 | train_loss=0.06248 | val_loss=0.05000 | lr=1.00e-03  <-- mejor
Época 03/40 | train_loss=0.05579 | val_loss=0.04763 | lr=1.00e-03  <-- mejor
Época 04/40 | train_loss=0.04838 | val_loss=0.05449 | lr=1.00e-03
Época 05/40 | train_loss=0.04689 | val_loss=0.03565 | lr=1.00e-03  <-- mejor
Época 06/40 | train_loss=0.04408 | val_loss=0.04505 | lr=1.00e-03
Época 07/40 | train_loss=0.04258 | val_loss=0.04145 | lr=1.00e-03
Época 08/40 | train_loss=0.03834 | val_loss=0.03658 | lr=1.00e-03
Época 09/40 | train_loss=0.03765 | val_loss=0.03696 | lr=5.00e-04
Época 10/40 | train_loss=0.03339 | val_loss=0.03231 | lr=5.00e-04  <-- mejor
Época 11/40 | train_loss=0.03324 | val_loss=0.03606 | lr=5.00e-04
Época 12/40 | train_loss=0.03219 | val_loss=0.03369 | lr=5.00e-04
Época 13/40 | train_loss=0.03111 | val_loss=0.02911 | lr=5.00e-04  <-- mejor
Época 14/40 | train_loss=0.03085 | val_loss=0.02538 | lr=5.00e-04  <-- mejor
Época 15/40 | train_loss=0.03133 | val_loss=0.03023 | lr=5.00e-04
Época 16/40 | train_loss=0.03056 | val_loss=0.02855 | lr=5.00e-04
Época 17/40 | train_loss=0.03028 | val_loss=0.02884 | lr=5.00e-04
Época 18/40 | train_loss=0.02884 | val_loss=0.02543 | lr=2.50e-04
Época 19/40 | train_loss=0.02796 | val_loss=0.02666 | lr=2.50e-04
Época 20/40 | train_loss=0.02747 | val_loss=0.02552 | lr=2.50e-04
Época 21/40 | train_loss=0.02726 | val_loss=0.02697 | lr=2.50e-04
Época 22/40 | train_loss=0.02708 | val_loss=0.02580 | lr=1.25e-04
Early stopping en época 22 (sin mejora durante 8 épocas).

MÉTRICAS EN VALIDACIÓN
V -> MSE=0.0170 | MAE=0.0807 | R2=0.9870
W -> MSE=0.0294 | MAE=0.1097 | R2=0.9185
Gráficas guardadas en:
  ./loss_pilotnet.png
  ./pred_vs_real_pilotnet.png

Modelo ONNX exportado en: ./model.onnx
Verificación ONNX OK | diferencia máxima PyTorch vs ORT: 2.38e-07
```

## Análisis de las gráficas

### Distribución original frente a dataset limpio


<img width="1800" height="600" alt="distribucion_dataset" src="https://github.com/user-attachments/assets/abe995d4-4966-4ac1-b11e-8da082d71115" />


En el histograma original la velocidad lineal `V` se concentra en el límite superior de `7.5` (media de `6.33`) y decrece hacia velocidades bajas, con un ligero repunte en `3.0` provocado por la saturación inferior en curvas cerradas y arranques bruscos. En `W`, el eje horizontal se estira aproximadamente entre `-6.5` y `+10.8` por culpa de unas pocas muestras extremas en las colas; esto comprime casi todo el dataset en unas barras centrales muy estrechas alrededor de cero (cercanas a 3.900 muestras en el bin principal).


<img width="1800" height="600" alt="distribucion_limpia" src="https://github.com/user-attachments/assets/3e758546-6c2e-4f0a-8572-65db549048f6" />


Al eliminar las 47 filas con `|W| > 2.0`, la distribución de `W` muestra con claridad su forma real: un pico central pronunciado junto a `0.0` (ligeramente por encima de 2.000 muestras debido a la mayor resolución de los bines en `[-2.0, 2.0]`) acompañado de hombros bastante simétricos hacia izquierda y derecha. Sobre el conjunto original de 10.500 muestras el reparto era de 21,9 % en recta (`|W| < 0.05`), 38,2 % hacia la izquierda (`W >= 0.05`) y 40,0 % hacia la derecha (`W <= -0.05`), proporción que prácticamente no varía al retirar solo el 0,45 % de los datos. Aunque no es una distribución uniforme (las colas entre `±1.5` y `±2.0` tienen muchas menos muestras que la zona intermedia), la simetría entre sentidos evita sesgos direccionales. En `V limpia` se aprecia además una ligera caída en la barra de `3.0` (de ~130 a en torno a 105 muestras), confirmando que gran parte de los picos eliminados coincidían con la velocidad mínima del experto.

### Curva de aprendizaje


<img width="1200" height="600" alt="loss_pilotnet" src="https://github.com/user-attachments/assets/8b83c217-4365-4509-a327-2e8a4dea2c1d" />


El entrenamiento se realizó en GPU y finalizó en la época 22 por *early stopping*. En la primera iteración `Train loss` desciende bruscamente de `0.14392` a `0.06248`, mientras que `Val loss` arranca ya en `0.06398`. Que la curva de validación se mantenga ligeramente por debajo de la de entrenamiento durante todo el proceso es esperable, ya que al evaluar se desactivan tanto el `Dropout` como el aumento de datos.

Entre los índices `2` y `5` (épocas 3 a 6) la validación presenta una pequeña oscilación, con un repunte en torno a `0.0545` seguido de una caída a `0.0357`, pero tras la primera reducción de *learning rate* (`5.00e-04` en la época 9) ambas curvas convergen de manera estable. El mínimo de validación se alcanzó en la época 14 (`val_loss = 0.02538`, `train_loss = 0.03085`), punto en el que se almacenó `best_pilotnet.pt`. En las ocho épocas restantes la validación oscila suavemente entre `0.025` y `0.030` mientras entrenamiento baja hasta `0.027`, sin signos de divergencia ni sobreajuste.

### Predicción frente a valor real (validación)


<img width="1650" height="675" alt="pred_vs_real_pilotnet" src="https://github.com/user-attachments/assets/adf387b1-a0fc-412a-97bc-b02e46f4d8f2" />


Estas gráficas evalúan el mejor checkpoint sobre `val_split.csv` (2.091 fotogramas de los tres circuitos de entrenamiento no empleados para actualizar pesos), ya desnormalizado en unidades reales:

- **Velocidad lineal (`V`):** `MSE = 0.0170`, `MAE = 0.0807`, `R2 = 0.9870`. Los puntos se agrupan de forma muy ajustada sobre la diagonal en todo el rango `[3.0, 7.5]`. La mayor dispersión aparece en `V real = 3.0`, con predicciones entre ~`2.65` y `4.0` (motivo por el que se mantiene `np.clip` en inferencia, ya que `PilotNetExport` no acota la salida), junto a algunos puntos infravalorados entre `5.0` y `6.1` y una ligera compresión en el extremo de `7.5`.
- **Velocidad angular (`W`):** `MSE = 0.0294`, `MAE = 0.1097`, `R2 = 0.9185`. La relación lineal sigue bien la diagonal entre `-1.5` y `+1.5`, con la nube más densa en torno al origen. Se distinguen algunos valores atípicos puntuales (por ejemplo, una predicción cercana a `+1.16` para un valor real en torno a `-0.15`, o valores en torno a `-0.8` y `+0.74` frente a reales de `+1.6` y `+1.85`) y un ligero aplanamiento hacia cero en las colas (`|W| > 1.5`), consecuencia directa de la menor densidad de curvas extremas en el dataset limpio.


## Problemas y soluciones

- **Persistencia y permisos al grabar desde Docker:** los datos generados dentro del contenedor se perdían al emplear `--rm`. Se resolvió montando la carpeta local mediante `-v` en `docker run`. Como el contenedor corre como `root`, los `.jpg` y el CSV quedaban sin permisos de escritura para mi usuario, lo que se corrigió aplicando `chown -R` al finalizar la captura.
- **Círculo verde de depuración grabado en las imágenes:** el script original de Robótica Móvil ejecutaba `cv2.circle` directamente sobre `img`. Para evitar que la red aprendiera a seguir un punto artificial en lugar de la línea roja, se hizo una copia limpia (`raw_img = img.copy()`) antes de llamar a `get_line_center`.
- **Límite de imágenes insuficiente para completar vuelta:** con `CURVE_STRIDE = 2`, `STRAIGHT_STRIDE = 5` y `TARGET_IMAGES = 1300`, el cupo se agotaba antes de cerrar una vuelta completa en Montmeló. Aumenté el espaciado (`6` en curva y `15` en recta).
- **50 imágenes huérfanas en disco:** al terminar la recogida había 10.550 archivos en `images/` frente a 10.500 filas en `train.csv`. El búfer del CSV se volcaba cada 100 muestras (`flush()`), por lo que pulsar *Stop* en Unibotics interrumpió el proceso antes del bloque `finally`. No afectó al entrenamiento porque el script solo carga las rutas indexadas en el CSV.
- **Picos extremos en `W` y discrepancia en `V` máxima:** el análisis detectó valores de hasta `+10.78` y `-6.52`, concentrados en saltos consecutivos del centroide en `montmelo_inverso` (frames `001451` a `001454`, pasando de `+10.78` a `-6.46` en un solo paso) y en el primer instante de las tandas `*_recup` por partir con `ang_prev_err = 0.0` en el término derivativo. En lugar de recortar esos picos con `clip`, lo que habría dejado etiquetas opuestas (`+2.0` y `-2.0`) en fotogramas casi idénticos, se eliminaron las 47 filas con `|W| > 2.0`. Asimismo, al comprobar que la velocidad máxima registrada fue `7.50` y no `12.0`, se ajustaron `V_CENTER`, `V_SCALE` y los límites de inferencia al rango real.
- **Entorno virtual para el entrenamiento (`.venv`):** para instalar PyTorch, `onnx`, `onnxruntime`, `matplotlib`, `opencv-python` y `numpy` sin modificar el Python del sistema en Ubuntu ni provocar conflictos de versiones con otros entornos (como ROS 2), tuve que crear y activar un entorno virtual en la propia carpeta del dataset (`python3 -m venv .venv` y `source .venv/bin/activate`). Durante la instalación, `pip` mostró avisos de conflicto con paquetes de ROS 2, aunque tras comprobar las importaciones y que PyTorch detectaba CUDA correctamente, pude entrenar en GPU sin problemas.

## Vídeos

Los vídeos se han grabado en el **circuito simple**, ya que es el único circuito que la red no ha visto durante el entrenamiento. De esta forma se comprueba la capacidad real de generalización del modelo en bucle cerrado.

### Funcionamiento

Vuelta completa con el modelo:


https://github.com/user-attachments/assets/f3a6ec08-05fe-49e3-974e-e703b496f2d6


### Robustez y recuperación ante pérdida de línea

Respuesta al arrancar descentrado o perder momentáneamente la línea roja:


https://github.com/user-attachments/assets/efb14daf-380a-4dcc-97f4-97c3aff6f1f5



https://github.com/user-attachments/assets/da7c7f01-b843-43f6-a179-e25a2c1c6ea6


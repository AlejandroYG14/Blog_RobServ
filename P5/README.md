# Práctica 5 - MonteCarlo Laser Loc

El objetivo de esta práctica es programar un sistema de autolocalización probabilística que permita a un robot móvil determinar su posición y orientación (x, y, theta) dentro de un entorno doméstico cuyo mapa es conocido. El robot dispone únicamente de un sensor láser de 180 grados y medidas de odometría afectadas por ruido.

He utilizado la documentación de usuario de Unibotics para esta práctica: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/montecarlo_laser_loc/


## Funcionamiento

Para resolver el problema se implementa el algoritmo **AMCL (Adaptive Monte Carlo Localization)**. El algoritmo mantiene una población dinámica de partículas que se reduce automáticamente cuando la localización converge, ahorrando coste computacional, y se amplía o se reinicia cuando la estimación se degrada o el robot se pierde.

### Mapa y trazado de rayos

Al arrancar, `init_map()` carga la imagen del plano (`mapgrannyannie.png`), la pasa a escala de grises en el rango `[0, 255]` y construye la rejilla de ocupación. Mediante `WebGUI.poseToMap` se calcula una transformación afín (`pix = A @ [x, y] + b`) que traduce coordenadas de Gazebo a píxeles de la imagen de forma vectorizada, obteniendo también la escala en metros por píxel (`m_per_px`).

Sobre las zonas libres se calcula la transformada de distancias euclídea (`distance_transform`), que guarda para cada píxel la distancia en metros a la pared más cercana. Esto cumple dos funciones:
- Restringir la generación aleatoria de partículas a zonas con margen de seguridad respecto a las paredes (`dist > 0.2 m`).
- Simular el láser teórico desde cada partícula en `raycast()`: en lugar de avanzar píxel a píxel, cada rayo salta la distancia libre disponible hasta el obstáculo más cercano, reduciendo el trazado a un máximo de `RAY_ITERS = 30` iteraciones vectorizadas.

### Modelo probabilístico de movimiento

Para evitar que la población pierda diversidad cuando el robot permanece parado, el filtro solo actualiza si el desplazamiento odométrico supera `MIN_TRANS = 0.08 m` o un giro de `MIN_ROT = 6°`.

En `motion_update()`, el movimiento incremental medido con `HAL.getOdom()` se descompone en rotación inicial, traslación y rotación final (`rot1`, `trans`, `rot2`). A cada componente se le suma ruido gaussiano proporcional al desplazamiento (parámetros `A1` a `A4`) junto con un ruido base (`NOISE_XY`, `NOISE_TH`), actualizando las coordenadas de toda la población en paralelo.

### Modelo probabilístico de observación láser

En cada actualización se seleccionan `N_BEAMS = 24` rayos equiespaciados de los 180 que devuelve `HAL.getLaserData()`, situando el ángulo 0 en el frente del robot. La función `sensor_update()` compara la lectura real con la distancia teórica obtenida mediante `raycast()` para cada partícula.

La probabilidad de cada rayo combina una gaussiana centrada en el error de medida (`Z_HIT = 0.85`, `SIGMA_HIT = 0.25 m`) con una componente de ruido (`Z_RAND = 0.15`). Las probabilidades se acumulan en espacio logarítmico aplicando un factor de suavizado (`TEMPER = 0.15`) que evita la sobreconfianza producida por la correlación entre rayos vecinos. Las partículas situadas fuera del espacio libre se penalizan multiplicando su peso por `1e-3`, y por último se normalizan los pesos.

### Remuestreo, población adaptativa y recuperación ante degeneración

La generación de la siguiente población en `resample()` integra tres mecanismos:

- **Algoritmo de la ruleta:** a partir de la suma acumulada de los pesos se seleccionan las partículas candidatas lanzando muestras aleatorias uniformes en `[0, 1)` mediante búsqueda binaria (`np.searchsorted`).
- **Tamaño de población adaptativo:** las partículas candidatas se discretizan en celdas de un histograma tridimensional de resolución `0.5 m x 0.5 m x 15°` (`BIN_XY`, `BIN_TH`). Contando cuántas celdas distintas quedan ocupadas conforme se extraen muestras, se estima el número mínimo de partículas necesario (`n_req`) para acotar el error de aproximación con un margen `MAX_ERR = 0.05` y un nivel de confianza del 99% (`Z_SCORE = 2.33`). El tamaño final se acota entre `N_MIN = 150` y `N_MAX = 1000`. Además, si el ajuste de la mejor partícula está por debajo de `GOOD_FIT = 0.75`, no se permite reducir la población al mínimo hasta consolidar la estimación. Tras seleccionar las partículas se aplica una ligera dispersión (`JITTER_XY`, `JITTER_TH`) para evitar duplicados exactos.
- **Recuperación cuando la población degenera:** se mantienen una media móvil lenta (`ALPHA_SLOW = 0.05`) y otra rápida (`ALPHA_FAST = 0.5`) de la verosimilitud media; si la rápida cae por debajo de la lenta, se sustituye una fracción de las partículas por posiciones aleatorias en el mapa. De forma complementaria, si el ajuste de la mejor partícula cae por debajo de `LOST_FIT = 0.40` durante `LOST_ITERS = 8` actualizaciones seguidas, se ejecuta `global_reinit()` para repartir de nuevo `N_MAX` partículas por todo el entorno.

### Estimación de pose, navegación y visualización

La estimación final (`amcl['est']`) se obtiene en `sensor_update()` calculando la media ponderada de las partículas situadas a menos de `0.75 m` de la partícula con mayor peso, utilizando la media circular (`atan2`) para el ángulo. Así se evita promediar entre hipótesis separadas cuando existen habitaciones simétricas.

La función `wander()` implementa una navegación reactiva basada en el láser: el robot avanza a `0.3 m/s` y, cuando detecta un obstáculo a menos de `0.6 m` en el sector frontal (rayos `75` a `105`), gira a `0.8 rad/s` hacia el lado más despejado hasta liberar al menos `1.0 m` por delante.

En cada iteración, `show()` envía la población a `WebGUI.showParticles` y la pose estimada a `WebGUI.showPosition`. La posición real de `HAL.getPose3d()` solo se consulta en el bucle para imprimir el error en consola como referencia, sin intervenir en el cálculo del filtro.


## Problemas y soluciones

- **Error `ValueError: high <= 0` al arrancar:** al crear la población inicial el programa fallaba porque el mapa aparecía sin ninguna celda libre. El origen fue una suposición errónea por mi parte: di por hecho que `WebGUI.getMap()` devolvía una imagen `uint8` en el rango `[0, 255]`, pero en el entorno llega como `float32` normalizada entre `0` y `1`. Con el umbral en `128`, todos los píxeles quedaban marcados como pared. Se resolvió comprobando si el valor máximo de la escala de grises es menor o igual a `1.0` para multiplicarla por `255.0`.
- **El filtro no localizaba y el ajuste quedaba bloqueado en `0.15`:** el error de estimación se mantenía en varios metros sin converger. Era una consecuencia directa del fallo anterior: con una rejilla mal umbralizada, el láser teórico nunca coincidía con las lecturas reales. Al corregir la escala de la imagen, la correspondencia entre mapa y sensor empezó a funcionar correctamente.
- **Ejes del mapa cruzados:** al calcular la matriz de transformación mundo a píxel con `WebGUI.poseToMap`, el resultado fue `[[0, 101], [-101, 0]]`, lo que mostró que la función no devolvía el orden `(columna, fila)` que yo había asumido al indexar la imagen. Lo resolví añadiendo `set_map_swap()`, que al arrancar compara el error RMS del láser teórico frente al real con ambos convenios de ejes y selecciona el correcto. Para esa comprobación inicial se usa `HAL.getPose3d()` una única vez; el filtro de partículas no vuelve a usarla.
- **Polaridad del mapa desconocida:** al no haber inspeccionado la imagen de antemano, no sabía si los obstáculos estaban representados con píxeles oscuros o claros. Durante la depuración añadí trazas para comprobar la proporción de píxeles y dejé implementada la detección automática de polaridad (`OBSTACLE_IS_DARK = None`), tomando las paredes como la parte minoritaria de la imagen.
- **Partículas demasiado translúcidas tras remuestrear:** después del remuestreo todas las partículas pasan a tener peso `1/N`, lo que provocaba que en la interfaz se dibujaran casi transparentes. Para corregirlo, se guarda la población ponderada justo después de `sensor_update()` en `amcl['disp']` y, antes de pintarla, se reescalan los pesos entre `DISPLAY_MIN_ALPHA = 0.15` y `1.0` con una curva gamma (`DISPLAY_GAMMA = 0.5`). De este modo la opacidad refleja el peso relativo sin que las partículas desaparezcan.
- **Coste computacional del trazado de rayos:** calcular el láser teórico paso a paso para `1000` partículas y `24` rayos por iteración ralentizaba la simulación. Avanzar cada rayo utilizando la transformada de distancias permitió mantener la frecuencia del bucle de forma fluida.
- **Colapso de hipótesis en zonas simétricas y en parado:** sin suavizado en el producto de verosimilitudes, unas pocas lecturas eliminaban demasiado pronto la hipótesis correcta, y actualizar con el robot detenido concentraba todas las partículas en un solo punto. Introducir `TEMPER = 0.15`, los umbrales mínimos de movimiento (`MIN_TRANS`, `MIN_ROT`) y la dispersión tras el remuestreo estabilizó el comportamiento del filtro.


## Vídeos del funcionamiento

A continuación se recogen cuatro pruebas para evaluar el comportamiento del algoritmo en distintas situaciones:

### Funcionamiento

Ejecución estándar con los parámetros por defecto (`DRIVE_V = 0.3`, `DRIVE_W = 0.8`). Se observa la distribución inicial de las 1000 partículas por todo el mapa, la convergencia progresiva hacia la posición real del robot, la reducción dinámica de la población cuando el ajuste se consolida y el seguimiento continuo durante el recorrido por la vivienda.



https://github.com/user-attachments/assets/fc6efa8a-5b8d-49d0-9367-8bafeb1eaa7a



### Ejemplo de reinicio global por degeneración

Prueba en la que la población degenera y deja de explicar las lecturas del sensor láser. Al mantenerse el ajuste de la mejor partícula por debajo de `LOST_FIT = 0.40` durante `LOST_ITERS = 8` actualizaciones consecutivas, se activa `global_reinit()`, redistribuyendo de nuevo `N_MAX = 1000` partículas aleatorias por todo el entorno hasta recuperar la localización.



https://github.com/user-attachments/assets/e4610b49-b526-4aac-b896-ca761d5d1cd4



### Ejecución con velocidades dobladas

Prueba de exigencia ejecutada al doble de velocidad lineal y angular (`DRIVE_V = 0.6`, `DRIVE_W = 1.6`). Permite comprobar cómo responde el modelo de movimiento ante desplazamientos y giros más bruscos.



https://github.com/user-attachments/assets/81da8c2b-2e4a-4855-9eee-e94630428b75



### Prueba del problema del secuestro

Una vez que el robot está correctamente localizado con la población reducida, lo desplazo manualmente en Gazebo a otra estancia del mapa sin que la odometría registre el traslado. Se aprecia cómo la discrepancia repentina con el láser provoca la pérdida de verosimilitud, la inyección de partículas aleatorias y el reinicio de la población hasta volver a converger en la nueva ubicación.



https://github.com/user-attachments/assets/73a4f535-e67f-4659-83c6-b6c69566fcc7



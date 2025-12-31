# Localizacion Visual Mediante AprilTags y Matrices de Transformacion

El objetivo de esta implementacion es estimar la pose de un robot (posicion x,y y orientacion yaw) en un espacio bidimensional utilizando marcadores fiduciales AprilTags. El sistema integra la percepcion visual a traves de algoritmos de vision computacional y el calculo de transformaciones espaciales mediante algebra matricial.
Algoritmo de Exploracion y Navegacion

Para garantizar el recorrido por el entorno, se implementa una logica de navegacion basada en estados temporales:

* El robot alterna entre un movimiento lineal y un movimiento angular en un ciclo de zig-zag.

* La fase de avance se mantiene durante 5 segundos a una velocidad lineal de 1.

* La fase de giro se ejecuta durante 4 segundos con una velocidad angular de 1.5 para reorientar el sensor.

* En ausencia de detecciones visuales, el sistema utiliza los datos de la odometria para actualizar la posicion estimada del robot.

## Percepcion Visual y Perspective-n-Point

La deteccion se basa en marcadores AprilTags de la familia tag36h11. El proceso de extraccion de pose sigue estos pasos tecnicos:

* Se definen los puntos del objeto en un sistema de coordenadas 3D local al marcador, considerando un tamaño de 0.24 metros de lado.

* Se utiliza el algoritmo solvePnP para estimar la rotacion y traslacion relativa entre la camara y el marcador basandose en la proyeccion 2D de sus esquinas.

* Se asume un modelo de camara pinhole donde la distancia focal se aproxima al ancho de la imagen y el centro optico coincide con el centro del frame.

* En caso de detectar multiples balizas, el algoritmo selecciona el marcador mas cercano calculando la norma euclidea del vector de traslacion.

## Calculo de la Pose Global mediante Matrices RT

La localizacion absoluta se resuelve mediante la composicion de matrices de transformacion homogeneas de 4×4. La cadena de transformaciones se define de la siguiente manera:
Tmundorobot​=Tmundotag​⋅(Tcamaratag​)−1⋅Tcamararobot​
Componentes de la Transformacion

* Matriz Mundo-Tag (Tmundotag​): Representa la pose conocida de la baliza en el mapa, configurada con sus coordenadas x,y,z y su angulo yaw.

* Matriz Camara-Tag (Tcamaratag​): Es la matriz de transformacion obtenida del algoritmo PnP, compuesta por el vector de traslacion y la matriz de rotacion derivada de la formula de Rodrigues.

* Matriz Camara-Robot (Tcamararobot​): Define la posicion fija de la camara respecto al centro del robot, con un desplazamiento de 0.07 metros en el eje longitudinal y 0.12 metros en altura.

Para obtener la posicion del robot respecto a la baliza, es necesario calcular la inversa de la matriz que relaciona la camara con el marcador.
## Extraccion de Coordenadas

Una vez obtenida la matriz resultante Tmundorobot​, las coordenadas finales se extraen de la ultima columna para la posicion y de los componentes de rotacion para el angulo:

* Posicion x,y: Elementos (0,3) y (1,3) de la matriz de transformacion.

* Orientacion yaw: Calculada mediante el arcotangente de los componentes de la matriz de rotacion:
      yaw=atan2(T1,0​,T0,0​)

## Gestion de la Odometria

La odometria se integra exclusivamente como un metodo de incremento de posicion. Cuando el sensor visual no detecta balizas validas, el sistema mantiene la ultima pose estimada y le suma los diferenciales de movimiento detectados por los sensores de las ruedas para evitar saltos bruscos en la trayectoria.

## Video
[Screencast from 2025-12-31 18-35-47.webm](https://github.com/user-attachments/assets/2d063861-39d1-465c-b97c-4f80fa83f718)

## Introducción
En esta práctica se desarrolla un sistema autónomo de **búsqueda y rescate de personas** utilizando un dron simulado.  
El objetivo principal es que el dron sea capaz de **despegar, desplazarse a una zona determinada, realizar un patrón de búsqueda en espiral**, y **detectar posibles víctimas** mediante **visión artificial**, concretamente usando un detector de rostros.

El código se estructura en torno a una **máquina de estados** que organiza cada fase de la misión, desde el despegue hasta el aterrizaje, asegurando un comportamiento ordenado y predecible.  
Durante el vuelo, se emplea una función de control denominada `blocking_set_cmd_pos` para garantizar que el dron alcanza sus objetivos de posición antes de pasar al siguiente estado.  
Además, se implementa un sistema de detección de caras basado en **Haar Cascades de OpenCV**, con rotaciones de imagen para aumentar la fiabilidad y un filtro espacial para evitar duplicados.

Esta práctica combina conceptos de **robótica, control de movimiento y visión por computador**, simulando un escenario real de rescate marítimo.


## 1. Máquina de estados

El comportamiento del dron se estructura mediante una **máquina de estados** que define las diferentes fases de la misión. Cada estado se encarga de una tarea concreta y la transición entre ellos ocurre de forma secuencial a medida que se completan los objetivos.

### Estados principales

- **`INIT`**  
  En este estado el dron despega y navega hacia la zona aproximada de búsqueda, calculada a partir de las coordenadas UTM iniciales y de las víctimas.  
  Se utiliza la función `blocking_set_cmd_pos` para alcanzar la posición deseada antes de avanzar.

- **`PLAN`**  
  Una vez en la zona de rescate, se planifica la trayectoria de búsqueda.  
  Se genera un conjunto de puntos que definen una espiral alrededor del punto objetivo, ajustando la distancia en cada vuelta.

- **`SPIRAL`**  
  El dron sigue el recorrido calculado, moviéndose entre los puntos de la espiral.  
  Durante el vuelo se llama continuamente a `process_image()` para detectar caras en la cámara ventral y se muestran las imágenes en la WebGUI.  
  Al final del recorrido se listan las víctimas detectadas y se filtran para eliminar duplicados.

- **`BACK`**  
  Finalizada la búsqueda, el dron regresa al punto de despegue y ejecuta un aterrizaje controlado.  
  Este es el estado de cierre de la misión.

- **Manejo de errores**  
  Si ocurre cualquier excepción durante la ejecución, el programa intenta realizar un aterrizaje de emergencia para garantizar la seguridad.



---

## 2. Función `blocking_set_cmd_pos`

### Objetivo
La función `blocking_set_cmd_pos` se encarga de mover el dron hacia una posición determinada y **esperar hasta que llegue** a ella dentro de un margen de tolerancia.

### Implementación base

```python
def blocking_set_cmd_pos(target_x, target_y, target_z, az, timeout=15.0, tol=0.5):
    start = time.time()
    while True:
        Frequency.tick(20)
        pos = HAL.get_position()
        if pos is None:
            continue
        x_pos, y_pos, z_pos = float(pos[0]), float(pos[1]), float(pos[2])
        HAL.set_cmd_pos(target_x, target_y, target_z, az)
        if (abs(x_pos - target_x) <= tol) and (abs(y_pos - target_y) <= tol):
            return True
```
Funcionamiento

    El bucle principal envía comandos de posición al dron a una frecuencia constante (20 Hz).

    Se obtiene la posición actual con HAL.get_position() y se compara con el objetivo.

    Si el dron está dentro del margen de tolerancia (tol), la función devuelve True.

    La función bloquea la ejecución hasta que se cumpla la condición de llegada.


## 3. Sistema de detección de caras
### Objetivo

Detectar posibles víctimas humanas utilizando la cámara ventral del dron mediante un clasificador Haar Cascade y registrar sus coordenadas cuando se detectan rostros.
#### Pipeline de detección

##### Carga del clasificador Haar

```python
cascade_path = '/resources/exercises/rescue_people/haarcascade_frontalface_default.xml'
faceCascade = cv2.CascadeClassifier(cascade_path)
if faceCascade.empty():
    faceCascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
```

Se carga el modelo de detección de rostros de OpenCV, con un fallback en caso de que la ruta local falle.

##### Obtención de la imagen ventral

```python
image = HAL.get_ventral_image()
```

Si no se recibe imagen (None), la detección se omite.

##### Rotaciones para mejorar robustez

```python
angles = [-15, 0, 15, 30, -30, 45, -45, 60, -60]
```

La imagen se rota en varios ángulos para compensar inclinaciones del dron o de la víctima.
Para cada rotación, se aplica detectMultiScale para buscar rostros.

##### Detección y registro de posición

```pytyhon
faces = faceCascade.detectMultiScale(rotacion_image, 1.1, 5, minSize=(30, 30))
if len(faces) > 0:
    add_face()
```

Si se detectan rostros, se llama a add_face(), que guarda la posición actual del dron en la lista faces_found.

##### Filtrado de detecciones duplicadas

```python
    def filter_faces_by_distance(faces, threshold=1.0):
        filtradas = []
        for (x, y) in faces:
            if not any(math.hypot(x - fx, y - fy) < threshold for fx, fy in filtradas):
                filtradas.append((x, y))
        return filtradas
```

Se eliminan detecciones cercanas (menos de 2 m) para dejar solo víctimas únicas.

## Video de la ejecucion del programa 

https://youtu.be/mFQzVaL10rU?si=RrpnHqG1CsZT0cnu
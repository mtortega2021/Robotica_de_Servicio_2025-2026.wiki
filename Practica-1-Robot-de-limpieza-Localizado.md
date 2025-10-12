# Localized Vacuum Cleaner: Explicación de la práctica y análisis del código

## Introducción

El objetivo de la práctica **Localized Vacuum Cleaner** es diseñar y programar la lógica de navegación de un robot aspiradora autónomo que cuenta con un mapa conocido y conoce su propia posición en dicho mapa.  
La tarea principal consiste en cubrir la mayor superficie posible del entorno siguiendo una estrategia de exploración eficiente, evitando obstáculos y gestionando puntos de retorno cuando sea necesario.

Esta práctica pertenece al módulo **Mobile Robots** de **Robotics Academy / JdeRobot**, disponible en el siguiente enlace:  
[https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/vacuum_cleaner_loc](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/vacuum_cleaner_loc)

En este documento se describe de manera teórica y detallada el funcionamiento del código implementado, explicando las estructuras, funciones y decisiones algorítmicas que permiten al robot desplazarse de forma autónoma.

---

## Estructura general del programa

El código sigue una estructura organizada que puede dividirse en los siguientes bloques:

1. **Importación de librerías y definición de parámetros globales**  
2. **Lectura y procesamiento del mapa**  
3. **Funciones auxiliares** (pintado, conversión de coordenadas, decisión de movimiento, etc.)  
4. **Bucle principal** con la lógica de exploración y control del robot

Los parámetros más relevantes son:

- `scale`, `tx`, `ty`: definen la transformación entre coordenadas reales y del mapa.  
- `step`: define el tamaño de las celdas en la rejilla.  
- `nuevo_mapa`: matriz que representa el estado del entorno.  
- `ruta_actual`, `recorrido`, `puntos_regreso`: listas de apoyo para la planificación local.

---

## Procesamiento del mapa

El código inicia leyendo el mapa desde la interfaz WebGUI y convirtiéndolo a una matriz de intensidades:

```python
array = WebGUI.getMap('/resources/exercises/vacuum_cleaner_loc/images/mapgrannyannie.png')
if len(array.shape) == 3 and array.shape[2] == 3:
    mapa = np.mean(array, axis=2).astype(np.uint8)
else:
    mapa = np.array(array)
```

- Si el mapa está en color (RGB), se convierte a escala de grises.

- Si ya es una imagen 2D, se usa directamente.

A continuación se define la rejilla de celdas:

```python
alto, ancho = mapa.shape
nuevo_mapa = np.zeros((alto, ancho), dtype=np.uint8)
step = 27
```

Y se inicializa el nuevo mapa:

```python
for y in range(alto):
    for x in range(ancho):
        if mapa[y, x] == 255:
            nuevo_mapa[y, x] = 127
        else:
            nuevo_mapa[y, x] = 0

```

Aquí:

- 255 indica píxeles blancos → zonas libres (valor 127).

- Otros valores indican obstáculos (valor 0).

Después se añaden líneas de rejilla y se marcan celdas que contengan obstáculos:

```python
for y in range(0, alto, step):
    nuevo_mapa[y:y+1, :] = 128
for x in range(0, ancho, step):
    nuevo_mapa[:, x:x+1] = 128
for y in range(0, alto, step):
    for x in range(0, ancho, step):
        celda = mapa[y:y + step, x:x + step]
        if np.any(celda < 255):
            nuevo_mapa[y:y + step, x:x + step] = 130

```

De esta manera, cada valor del mapa tiene un significado:

* 0: obstáculo

* 127: celda libre

* 128: líneas de rejilla

* 130: celda con obstáculo parcial

## Funciones auxiliares
### Pintado de celdas
```python
def pintar_celda(x, y):
    cx = (x // step) * step
    cy = (y // step) * step
    nuevo_mapa[cx+2:cx+step-2, cy+2:cy+step-2] = 180

def pintar_celda_verde(x, y):
    cx = (x // step) * step
    cy = (y // step) * step
    nuevo_mapa[cx+2:cx+step-2, cy+2:cy+step-2] = 100
```

Estas funciones marcan las celdas visitadas o candidatas a visitar.
La primera usa un tono gris claro (180), la segunda verde (100).

### Centrado de coordenadas

```python
def snap_to_center(x, y):
    cx = (x // step) * step + step // 2
    cy = (y // step) * step + step // 2
    return (cx, cy)
```

Ajusta las coordenadas al centro de la celda correspondiente.
Esto evita desplazamientos por los bordes y mejora la estabilidad en la navegación.

### Búsqueda del punto de regreso más cercano
```python
def punto_retorno_mas_cercano(robot_x, robot_y):
    alto, ancho = nuevo_mapa.shape
    puntos_retorno = []
    for y in range(0, alto, step):
        for x in range(0, ancho, step):
            celda = nuevo_mapa[y:y+step, x:x+step]
            if np.any(celda == 100):
                cx = x + step // 2
                cy = y + step // 2
                puntos_retorno.append((cx, cy))
    if not puntos_retorno:
        return (-1, -1)
    distancia_min = float('inf')
    punto_cercano = (-1, -1)
    for px, py in puntos_retorno:
        distancia = sqrt((px - robot_x)**2 + (py - robot_y)**2)
        if distancia < distancia_min:
            distancia_min = distancia
            punto_cercano = (px, py)
    return punto_cercano
```


Busca entre los puntos guardados cuál es el más cercano al robot.
Si no hay puntos de retorno, devuelve (-1, -1).

### Exploración de vecinos

```python
def mirar_vecinos(x, y):
    for dx, dy in [(-step, 0), (step, 0), (0, step), (0, -step)]:
        nx, ny = x + dx, y + dy
        if (0 <= nx < alto and 0 <= ny < ancho and nuevo_mapa[nx, ny] == 127) or \
           (0 <= nx < alto and 0 <= ny < ancho and nuevo_mapa[nx, ny] == 100):
            pintar_celda_verde(nx, ny)

```
Revisa las cuatro direcciones cardinales.
Si encuentra una celda libre o previamente marcada, la colorea como candidata.

### Decisión de dirección
```python
def decidir_direccion(x, y):
    prioridades = [(0, step), (-step, 0), (step, 0), (0, -step)]
    for dx, dy in prioridades:
        nx, ny = x + dx, y + dy
        if 0 <= nx < alto and 0 <= ny < ancho and (nuevo_mapa[nx, ny] == 127 or nuevo_mapa[nx, ny] == 100):
            recorrido.append((nx, ny))
            return (nx, ny)
    return (-1, -1)
```

Elige la siguiente celda a visitar con prioridad Norte → Este → Sur → Oeste.
Si no hay ninguna libre, devuelve (-1, -1).

### Conversión de coordenadas y control de movimiento
De coordenadas reales a mapa
```python
def real_2_map(real_x, real_y):
    xmapa = int(scale * ((-1 * real_x) + tx))
    ymapa = int(scale * (real_y + ty))
    return (ymapa, xmapa)

```
Convierte las coordenadas del mundo real a píxeles del mapa,
aplicando escala, traslación y ajuste de ejes.

### Movimiento hacia un destino
```python
def move_to_target(real_x, real_y, yaw, target_pixel):
    target_real_x = -(target_pixel[1] / scale - tx)
    target_real_y = (target_pixel[0] / scale - ty)
    dx = target_real_x - real_x
    dy = target_real_y - real_y
    angle_to_target = math.atan2(dy, dx)
    distance = math.hypot(dx, dy)
    angle_diff = (angle_to_target - yaw + math.pi) % (2 * math.pi) - math.pi
    if abs(angle_diff) > 0.1:
        HAL.setV(0)
        HAL.setW(0.5 * angle_diff)
    else:
        HAL.setW(0)
        HAL.setV(0.4 if distance > 0.1 else 0)
    return distance < 0.1
```

El robot:

* Calcula el vector hacia el destino.

* Gira hasta alinearse con el objetivo.

* Avanza linealmente mientras la distancia sea mayor a 0.1.

* Considera que ha llegado cuando la distancia es pequeña.

Lógica de exploración principal

El comportamiento del robot se encuentra en el bucle principal:

```python
while True:
    pose = HAL.getPose3d()
    posicionx_3d, posiciony_3d, yaw = pose.x, pose.y, pose.yaw
    posicion = real_2_map(posicionx_3d, posiciony_3d)
    x, y = snap_to_center(posicion[0], posicion[1])
    WebGUI.showNumpy(nuevo_mapa)

    if iteration <= 10:
        iteration += 1
        continue

    if not ruta_actual:
        mirar_vecinos(x, y)
        siguiente = decidir_direccion(x, y)
        if siguiente[0] != -1:
            siguiente = snap_to_center(siguiente[0], siguiente[1])
            ruta_actual.append(siguiente)
            pintar_celda(siguiente[0], siguiente[1])
        else:
            punto_retorno = punto_retorno_mas_cercano(x, y)
            if punto_retorno != (-1, -1):
                ruta_actual.append(punto_retorno)

    if ruta_actual:
        destino = ruta_actual[0]
        if move_to_target(posicionx_3d, posiciony_3d, yaw, destino):
            ruta_actual.pop(0)
```
Explicación paso a paso

- Obtener la pose del robot: posición y orientación desde HAL.

- Convertir coordenadas al sistema del mapa.

- Visualizar el estado actual del mapa.

- Ignorar las primeras iteraciones para estabilizar la simulación.

- Si no hay ruta definida:

- Examina vecinos y elige el siguiente movimiento.

- Si no hay celdas libres, busca un punto de retorno cercano.

- Si existe una ruta, se mueve hacia el destino usando move_to_target.

- Una vez alcanzado, se elimina de la lista.

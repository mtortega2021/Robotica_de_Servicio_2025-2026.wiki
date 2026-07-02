# Localized Vacuum Cleaner — Práctica 1
 
## Introducción
 
El objetivo de esta práctica es implementar la lógica de navegación de un robot aspiradora autónomo que dispone de un mapa conocido del entorno y conoce su posición en él en todo momento. La tarea principal consiste en cubrir la mayor superficie posible de una casa simulada, evitando obstáculos y gestionando situaciones de bloqueo mediante puntos de retorno.
 
La práctica se ha desarrollado sobre la plataforma **Unibotics / Robotics Academy** de JdeRobot, utilizando Python con las librerías `HAL` (control del robot) y `WebGUI` (visualización del mapa). El ejercicio está disponible en:

 
---
 
## Estrategia de solución: BSA (Backtracking Spiral Algorithm)
 
El algoritmo implementado se basa en el **BSA (Backtracking Spiral Algorithm)**, un algoritmo de cobertura completa de espacios desarrollado por González et al. (2005). Su funcionamiento se estructura en dos fases principales:
 
**Fase de espiral:** el robot avanza por celdas libres siguiendo un orden de prioridades fijo. Mientras se mueve, registra las celdas libres alternativas que no elige como **puntos de retorno (backtracking points)**.
 
**Fase de backtracking:** cuando el robot queda bloqueado (no tiene ninguna celda libre vecina), recupera el punto de retorno más cercano y calcula una ruta hacia él mediante un algoritmo **BFS (Búsqueda en Anchura)**, garantizando que la ruta evita todos los obstáculos.
 
Esta combinación permite al robot cubrir toda la superficie navegable sin quedarse atrapado permanentemente.
 
---
 
## Procesamiento del mapa
 
El mapa se carga desde la plataforma como una imagen RGBA y se convierte a escala de grises:
 
```python
array = WebGUI.getMap('/resources/exercises/vacuum_cleaner_loc/images/mapgrannyannie.png')
if len(array.shape) == 3 and array.shape[2] == 3:
    mapa = np.mean(array, axis=2).astype(np.uint8)
else:
    mapa = np.array(array)
```
 
A partir de esta imagen se construye `nuevo_mapa`, una matriz que representa el estado del entorno. Cada valor tiene un significado concreto:
 
| Valor | Significado |
|-------|-------------|
| 0 | Obstáculo real (negro en el PNG) |
| 127 | Celda libre no visitada |
| 128 | Línea de rejilla (separación visual entre celdas) |
| 130 | Celda que contiene obstáculo |
| 100 | Punto de retorno (verde) |
| 180 | Celda ya visitada (gris claro) |
 
Las celdas tienen un tamaño de `step = 27` píxeles, lo que corresponde aproximadamente al tamaño físico del robot en el mapa.
 
Adicionalmente, se construye una **máscara fija de obstáculos** (`obst`) directamente del PNG original, que nunca cambia durante la ejecución. Esta máscara es la que usa el BFS para calcular rutas, evitando confusiones con los valores dinámicos de `nuevo_mapa`:
 
```python
obst = np.zeros((alto, ancho), dtype=bool)
for y in range(0, alto, step):
    for x in range(0, ancho, step):
        bloque = mapa[y:y+step, x:x+step]
        if bloque.size > 0 and np.any(bloque < 255):
            obst[y:y+step, x:x+step] = True
```
 
---
 
## Transformación de coordenadas
 
Una parte fundamental de la práctica es convertir la posición real del robot (en metros, sistema Gazebo) a píxeles del mapa 2D y viceversa. Los parámetros de transformación son:
 
```python
scale = 99.4467
tx = 5.6
ty = 4.04
```
 
La función `real_2_map` convierte coordenadas del mundo real a píxeles:
 
```python
def real_2_map(real_x, real_y):
    xmapa = int(scale * ((-1 * real_x) + tx))
    ymapa = int(scale * (real_y + ty))
    return (ymapa, xmapa)
```
 
Y la función `snap_to_center` centra cualquier píxel al centro de su celda grid, evitando desplazamientos por los bordes:
 
```python
def snap_to_center(x, y):
    cx = (x // step) * step + step // 2
    cy = (y // step) * step + step // 2
    return (cx, cy)
```
 
---
 
## Control de movimiento
 
El robot se mueve hacia un píxel objetivo mediante control proporcional. La función `move_to_target` calcula el ángulo hacia el destino, gira el robot para alinearse y después avanza en línea recta:
 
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
 
El robot considera que ha llegado al destino cuando la distancia euclídea es menor de 0.1 metros.
 
---
 
## Lógica de exploración BSA
 
### Exploración de vecinos y elección de dirección
 
En cada paso, el robot examina las cuatro celdas adyacentes (arriba, abajo, izquierda, derecha). Las celdas libres (`127`) o marcadas como puntos de retorno (`100`) se pintan de verde como candidatas:
 
```python
def mirar_vecinos(x, y):
    for dx, dy in [(-step, 0), (step, 0), (0, step), (0, -step)]:
        nx, ny = x + dx, y + dy
        if (0 <= nx < alto and 0 <= ny < ancho and nuevo_mapa[nx, ny] == 127) or \
           (0 <= nx < alto and 0 <= ny < ancho and nuevo_mapa[nx, ny] == 100):
            pintar_celda_verde(nx, ny)
```
 
La dirección de movimiento se elige siguiendo un orden de prioridades fijo:
 
```python
def decidir_direccion(x, y):
    prioridades = [(0, step), (-step, 0), (step, 0), (0, -step)]
    for dx, dy in prioridades:
        nx, ny = x + dx, y + dy
        if 0 <= nx < alto and 0 <= ny < ancho and \
           (nuevo_mapa[nx, ny] == 127 or nuevo_mapa[nx, ny] == 100):
            return (nx, ny)
    return (-1, -1)
```
 
Las celdas libres que no son elegidas quedan pintadas de verde, registrándose implícitamente como puntos de retorno para el futuro.
 
### Backtracking con BFS
 
Cuando `decidir_direccion` devuelve `(-1, -1)`, el robot está bloqueado. En ese momento se activa la fase de backtracking:
 
1. Se busca el punto de retorno más cercano (celda con valor `100`).
2. Se calcula la ruta hacia él mediante BFS, usando la máscara fija `obst`.
3. El robot sigue esa ruta celda a celda.
```python
def bfs_ruta(x_ini, y_ini, x_fin, y_fin):
    inicio = snap_to_center(x_ini, y_ini)
    fin    = snap_to_center(x_fin,  y_fin)
    if inicio == fin:
        return [fin]
    vistos = {inicio}
    cola   = deque([(inicio, [])])
    while cola:
        (cx, cy), camino = cola.popleft()
        for dx, dy in [(-step,0),(step,0),(0,-step),(0,step)]:
            nx, ny = cx+dx, cy+dy
            if (nx, ny) in vistos:
                continue
            if not (0 <= nx < alto and 0 <= ny < ancho):
                continue
            if obst[nx, ny]:
                continue
            nuevo_camino = camino + [(nx, ny)]
            if (nx, ny) == fin:
                return nuevo_camino
            vistos.add((nx, ny))
            cola.append(((nx, ny), nuevo_camino))
    return []
```
 
El BFS garantiza que la ruta calculada es la más corta posible y que nunca atraviesa obstáculos, ya que usa `obst` — construida del PNG original y constante durante toda la ejecución — en lugar de los valores de `nuevo_mapa`, que cambian continuamente.
 
Si el BFS no encuentra ruta a ningún punto de retorno, se lanza una búsqueda de emergencia que recorre todo el mapa buscando cualquier celda libre (`127`) alcanzable.
 
---
 
## Bucle principal
 
El bucle principal integra todas las piezas anteriores:
 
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
                ruta = bfs_ruta(x, y, punto_retorno[0], punto_retorno[1])
                if ruta:
                    ruta_actual = ruta
 
    if ruta_actual:
        destino = ruta_actual[0]
        if move_to_target(posicionx_3d, posiciony_3d, yaw, destino):
            ruta_actual.pop(0)
```
 
En cada iteración el robot:
 
1. Lee su posición real desde `HAL` y la convierte a coordenadas del mapa.
2. Actualiza la visualización con `WebGUI.showNumpy`.
3. Si no tiene ruta activa, examina vecinos y decide el siguiente movimiento.
4. Si está bloqueado, activa el backtracking con BFS.
5. Avanza hacia el destino actual mediante `move_to_target`.
---
 
## Conclusiones
 
La implementación del algoritmo BSA permite al robot cubrir de forma sistemática el espacio navegable. La separación entre la lógica de exploración (fase espiral) y la recuperación de bloqueos (fase backtracking con BFS) hace el sistema robusto frente a entornos con pasillos y zonas de difícil acceso.
 
El uso de una **máscara fija de obstáculos** para el BFS fue una decisión clave: al no depender de los valores dinámicos del mapa de visualización, el algoritmo de pathfinding siempre calcula rutas correctas independientemente del estado de exploración en cada momento.

## Video
[Screencast from 2026-07-02 20-41-11.webm](https://github.com/user-attachments/assets/702fa630-8fe1-4792-a168-13480c686722)
Imagen del mapa:


<img width="373" height="270" alt="Screenshot from 2026-07-02 23-36-17" src="https://github.com/user-attachments/assets/4fc0f10e-5ce3-47be-9791-ac0eac1e8553" />

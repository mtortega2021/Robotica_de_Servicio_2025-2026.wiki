# Navegacion Autonoma y Mapeado mediante Grid de Ocupacion

Este proyecto implementa un sistema completo de percepcion y navegacion para un robot movil equipado con un sensor LiDAR. El objetivo principal consiste en generar un mapa del entorno en tiempo real (Occupancy Grid Map) mientras el robot navega de forma reactiva evitando obstaculos mediante un algoritmo de campos de fuerza.

## Descripcion General

El sistema se divide en dos modulos fundamentales que operan de manera concurrente:

1.  **Mapeado (Mapping):** Construccion de una matriz de ocupacion basada en las lecturas del laser y la odometria del robot.
2.  **Navegacion (VFF):** Algoritmo reactivo basado en campos de fuerzas virtuales para la evasion de colisiones y exploracion.

---

## Algoritmo de Mapeado: Grid de Ocupacion

Para representar el entorno, se utiliza una Rejilla de Ocupacion (Occupancy Grid). Esta tecnica discretiza el espacio en celdas, donde cada una representa un estado probabilistico o absoluto:

* **Espacio Libre (Valor 255):** Zonas por las que el laser ha pasado sin detectar colisiones.
* **Obstaculo (Valor 0):** Zonas donde el rayo laser ha impactado.
* **Desconocido (Valor 127):** Valor inicial del mapa antes de la exploracion.

### Modelo Inverso del Sensor

El componente critico del mapeado es la traduccion de las lecturas polares del laser a coordenadas cartesianas en la imagen del mapa. Se aplica el principio de "Ray Casting" (Lanzamiento de rayos):

1.  Se calcula la posicion inicial del rayo (coordenadas del robot o del sensor).
2.  Se calcula la posicion final del rayo basandose en la distancia detectada y el angulo.
3.  Si el laser detecta un obstaculo dentro del rango de confianza, la celda final se marca como **Ocupada**.
4.  Todas las celdas intermedias a lo largo de la linea de vision se marcan como **Libres**.

### Implementacion con Bresenham

Para trazar los rayos de espacio libre de manera eficiente sobre la matriz de pixeles, se implemento el **Algoritmo de Bresenham**. Este algoritmo determina que puntos de una rejilla n-dimensional deben seleccionarse para formar una aproximacion estrecha a una linea recta entre dos puntos, evitando el uso costoso de multiplicaciones de punto flotante en el bucle principal.

```python
def bresenham(x0, y0, x1, y1):
    """ Algoritmo de trazado de lineas para rasterizacion eficiente """
    points = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    
    while True:
        points.append((x0, y0))
        if x0 == x1 and y0 == y1: break
        e2 = 2 * err
        if e2 > -dy:
            err = err - dy
            x0 = x0 + sx
        if e2 < dx:
            err = err + dx
            y0 = y0 + sy
    return points
```
## Optimización y Filtrado de Ruido

Durante el desarrollo se implementaron varias mejoras para aumentar la fidelidad del mapa:

* **Limitación de Rango (`MAX_RAY_DIST`):** Las lecturas infinitas o superiores a 8 metros no se dibujan en su totalidad. Se truncan a una distancia de seguridad (ej. 3.5 metros) para evitar pintar espacio libre en zonas no exploradas realmente o propensas a errores de odometría lejana.
* **Corrección de Rotación:** Se detectó un desajuste entre el sistema de coordenadas global y el de la imagen del mapa. Se introdujo una constante de corrección angular (`PI/2`) para alinear la orientación del robot con la del grid.

---

## Navegación Reactiva (VFF)

Para el movimiento del robot, se descartó el movimiento aleatorio en favor de un enfoque de **Campos de Fuerza Virtuales (Virtual Force Field)**. Este método permite un movimiento más fluido y seguro.

### Lógica de Control

El robot calcula su vector de movimiento basándose en la suma de dos fuerzas:

1.  **Fuerza Atractiva:** Un vector constante que empuja al robot hacia adelante para garantizar la exploración continua.
2.  **Fuerza Repulsiva:** Cada lectura del láser genera un vector de fuerza opuesto al obstáculo detectado. La magnitud de esta fuerza es inversamente proporcional a la distancia ($1/d$), lo que significa que los obstáculos cercanos ejercen una repulsión mucho mayor que los lejanos.

La suma vectorial determina la velocidad lineal ($v$) y la velocidad angular ($w$) del robot.

```python
# Ejemplo de implementación de la suma de fuerzas
net_force_x = 0.6  # Fuerza Atractiva (constante hacia adelante)
net_force_y = 0.0

for i in range(len(laser_data)):
    # ... filtrado de datos ...
    
    # Fuerza Repulsiva (inversa a la distancia)
    magnitude = (1.0 / dist) * 0.2
    
    # Proyección del vector
    force_x = -math.cos(angle) * magnitude
    force_y = -math.sin(angle) * magnitude
    
    # Suma vectorial
    net_force_x += force_x
    net_force_y += force_y
```

## Desmostracion: Imagenes y videos.

En la primera version en la que no estaba totalmente depurada la exploracion y la generación del mapa obtenia un mapa de este estilo:
Se puede observar que detecta las paredes, de manera muy gruesa y ademas no pinta la detecccion de las estanterias. 


<img width="1116" height="365" alt="Screenshot from 2025-12-11 18-28-10" src="https://github.com/user-attachments/assets/919a8d7d-a013-4d6d-9f64-596169d60bf6" />


Despues de solucionar todo, podemos observar un mapa en el cual podemos identificar tanto las 6 estanterias como las paredes del almacen.

<img width="1116" height="365" alt="Screenshot from 2025-12-11 18-40-20" src="https://github.com/user-attachments/assets/73dd719c-d610-4496-9339-e842295aebf7" />

### Video 

https://youtu.be/7ZUjlazSfNY
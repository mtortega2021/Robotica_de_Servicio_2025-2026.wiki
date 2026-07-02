El objetivo de esta práctica es conseguir que un robot móvil, equipado con cámara y odometría, se **autolocalice de forma fiable** en un entorno doméstico con balizas visuales de tipo **AprilTag** repartidas por las distintas estancias. La implementación combina un algoritmo de **exploración autónoma** con un algoritmo de **localización mediante Perspective-n-Point (PnP)**, que estima la pose del robot combinando la información de la cámara con un mapa conocido de balizas.

---

## Algoritmo de Exploración: Autómata Choca-Gira con Láser

Para que el robot recorra varias zonas de la casa sin quedarse atascado contra el mobiliario, la navegación se implementa como un **autómata choca-gira basado en el sensor láser** (`HAL.getLaserData()`), en vez de una navegación puramente temporizada:

- El robot **avanza en línea recta** mientras no detecta ningún obstáculo cercano en un cono frontal amplio (±30° alrededor del eje de avance).
- Cuando la distancia mínima detectada en ese cono baja de un umbral de seguridad, el robot **se detiene y gira** hacia el lado donde el láser indica más espacio libre (comparando la suma de distancias a la izquierda y a la derecha).
- El giro se mantiene durante un **número mínimo de iteraciones garantizado**, independientemente de lo que informe el láser mientras tanto. Esto evita que el robot se quede oscilando o "clavado" contra obstáculos estrechos (como las patas de una silla), que pueden entrar y salir del cono del láser durante el giro.
- Las lecturas del láser con valor `0.0` o no finitas se descartan antes de calcular mínimos y sumas, para que un rayo fallido no distorsione la decisión del autómata.
- El umbral de distancia al que el robot empieza a girar se fija con margen de sobra respecto al umbral al que vuelve a avanzar (histéresis), y el cono de detección frontal es amplio, para que el robot reaccione con antelación ante obstáculos estrechos (como patas de sillas) en vez de rozarlos.

```python
laser_data = HAL.getLaserData()
laser_polar, _ = parse_laser_data(laser_data)  # funcion de parseo indicada en el enunciado

front_min = min(distancias validas en el cono frontal)

if not turning:
    if front_min < SAFE_DIST:
        turning = True
        turn_dir = izquierda si hay mas espacio a la izquierda, si no derecha
        turn_counter = MIN_TURN_ITERS
    else:
        avanzar recto
else:
    girar en el sitio
    si turn_counter agotado y front_min despejado -> turning = False
```

---

## Percepción Visual y Perspective-n-Point

La detección se basa en marcadores AprilTag de la familia **tag36h11**, usando la librería `pyapriltags`:

```python
detector = pyapriltags.Detector(searchpath=["apriltags"], families="tag36h11")
```

El parámetro `searchpath=["apriltags"]` es imprescindible en el entorno de Unibotics: sin él, el detector puede no cargar correctamente la familia de tags y no detectar ninguna baliza aunque esté perfectamente visible en la imagen.

Pasos del cálculo de pose relativa cámara↔baliza:

- Se definen los **puntos 3D de las cuatro esquinas del marcador** en su propio sistema de coordenadas local, con el tamaño real de la parte negra del tag (0.24 × 0.24 m). El orden de estos puntos debe coincidir **exactamente** con el orden en que `pyapriltags` devuelve las esquinas detectadas (`tag.corners`), o la correspondencia punto-a-punto se rompe y la pose sale incorrecta.
- Se resuelve `cv2.solvePnP` con el flag **`SOLVEPNP_IPPE_SQUARE`**, el método de OpenCV diseñado específicamente para marcadores cuadrados planos. Esto es importante: el método por defecto (`ITERATIVE`) presenta **ambigüedad de pose** con marcadores planos (puede devolver una solución "reflejada" en vez de la real), lo que se manifestaba como orientaciones estimadas incoherentes entre balizas distintas vistas desde una misma posición del robot. `IPPE_SQUARE` resuelve esa ambigüedad.
- Se asume un modelo de cámara *pinhole* simplificado: la distancia focal se aproxima al ancho de la imagen en píxeles y el centro óptico coincide con el centro del frame, sin coeficientes de distorsión.
- Cuando se detectan varias balizas en la misma imagen, el algoritmo se queda **únicamente con la más cercana** (la de menor norma en el vector de traslación `tvec`, equivalente a la de mayor tamaño aparente en la imagen), tal como exige el enunciado.
- Las lecturas consecutivas de una misma baliza se **suavizan**: se guardan las últimas 5 lecturas y se calcula la mediana en x, y, y la **media circular** en yaw (promediar las componentes seno/coseno del ángulo, en vez del ángulo directamente, para que el promedio sea correcto incluso al cruzar 0°/360°). El historial se reinicia si cambia la baliza detectada. Esto reduce el ruido frame a frame del PnP sin alterar el método en sí.

---

## Cálculo de la Pose Global mediante Matrices RT

La localización absoluta se obtiene componiendo matrices de transformación homogéneas 4×4:

```
T_mundo→robot = T_mundo→tag · (T_cámara→tag)⁻¹ · T_óptico→robot · T_cámara→robot
```

### Componentes de la transformación

**`T_mundo→tag`** — pose conocida de la baliza en el mapa (mapa de localización, cargado del YAML de balizas). Las balizas están **colgadas verticalmente en la pared**, a 0.8 m de altura, mirando horizontalmente hacia la habitación. Esto es relevante porque la convención de ejes que usa `solvePnP` para el propio marcador es: **X a la derecha, Y hacia abajo, Z como normal saliente de la cara del tag**. Al estar la baliza en una pared vertical, su eje Z (normal) es horizontal, no vertical — por lo que `T_mundo→tag` se construye reflejando explícitamente esa disposición, en lugar de una simple rotación plana alrededor del eje vertical.

**`T_cámara→tag`** — matriz obtenida directamente de `solvePnP`: el vector de traslación `tvec` y la matriz de rotación derivada del vector de Rodrigues (`rvec`) mediante `cv2.Rodrigues`. Para obtener la pose de la cámara respecto de la baliza (que es lo que interesa) se invierte esta matriz.

**`T_óptico→robot`** — conversión entre el sistema de coordenadas óptico de la cámara (el que usa `solvePnP`: Z hacia adelante, X derecha, Y abajo) y el sistema de coordenadas del robot (X adelante, Y izquierda, Z arriba). Sin esta conversión, la orientación final del robot sale sistemáticamente incorrecta aunque la posición pueda parecer razonable, ya que ambos sistemas de referencia no comparten la misma orientación de ejes.

**`T_cámara→robot`** — desplazamiento fijo de la cámara respecto al centro del robot: 0.07 m en el eje longitudinal y 0.12 m en altura.

### Extracción de coordenadas

De la matriz resultante `T_mundo→robot`:

- **Posición (x, y):** elementos `[0,3]` y `[1,3]` de la matriz.
- **Orientación (yaw):** `yaw = atan2(T[1,0], T[0,0])`.

---

## Gestión de la Odometría

La odometría (`HAL.getOdom()`) se integra **exclusivamente como medida de incremento**, nunca como posición absoluta — instrucción explícita del enunciado, ya que la odometría acumula ruido con el tiempo.

- Cada vez que el robot detecta una baliza válida y calcula su pose por PnP, se guarda esa pose (`last_pose`) junto con la lectura de odometría de ese mismo instante (`last_odom`).
- Mientras el robot no ve ninguna baliza, se calcula el **incremento de odometría** desde `last_odom` hasta la lectura actual, componiendo las transformaciones en SE(2) (no restando directamente, para que el cálculo sea correcto aunque el robot haya girado entre medias), y se aplica ese incremento sobre `last_pose`.
- Si aún no se ha detectado ninguna baliza desde el arranque, no existe todavía una referencia absoluta: se muestra la odometría cruda como aproximación provisional, únicamente hasta la primera detección.

```python
T_incremento = inversa(T_odometria_en_ultima_baliza) · T_odometria_actual
T_pose_actual = T_ultima_pose_estimada · T_incremento
```

---

## Resultado

Con esta combinación de exploración choca-gira y localización por PnP con `IPPE_SQUARE`, el robot recorre distintas estancias de la vivienda sin quedarse atascado. Cada vez que una baliza entra en el campo de visión de la cámara, la pose estimada (robot rojo en el mapa) converge hacia la posición real (robot verde). Entre balizas, la pose se mantiene mediante el incremento de odometría, por lo que puede acumular cierta deriva en los tramos más largos sin detecciones — deriva que se corrige en cuanto vuelve a detectarse una baliza.

**Vídeo de la solución en funcionamiento: 
[practica6_video1.webm](https://github.com/user-attachments/assets/8469a49d-6d06-46c0-82c2-1f2c7f7e9295)

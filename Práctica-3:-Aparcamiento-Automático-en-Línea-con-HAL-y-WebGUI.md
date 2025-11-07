# Práctica: Aparcamiento Automático en Línea con HAL y WebGUI

Este proyecto implementa un **sistema de aparcamiento automático en línea** utilizando el entorno de simulación **HAL + WebGUI**, donde un vehículo es capaz de:

1. **Detectar un hueco libre** entre coches.
2. **Alinearse paralelo** a los vehículos estacionados.
3. **Realizar la maniobra completa de aparcamiento en tres pasos**:
   - Avance previo para posicionarse.
   - Giro marcha atrás hacia la izquierda para entrar en el hueco.
   - Avance final hacia la derecha para ajustar la posición final.



##  Objetivo de la práctica

Desarrollar un algoritmo de control que permita al vehículo **aparcar en línea de manera autónoma**, combinando datos de los sensores láser y controlando la velocidad lineal (`V`) y angular (`W`) del robot.

---

##  Lógica general del sistema

El programa utiliza una **máquina de estados finitos (FSM)** con los siguientes estados principales:

| Estado | Nombre | Descripción |
|:-------|:--------|:------------|
| 0 | `BUSCANDO_PLAZA` | El vehículo avanza detectando huecos en el lado derecho mediante el sensor láser. |
| 1 | `ALINEANDO_PARALELO` | Se ajusta su orientación para quedar paralelo a los coches aparcados. |
| 2 | `AVANZAR_PREVIO` | Avanza un poco para colocarse en la posición ideal de inicio. |
| 3 | `MANIOBRA_GIRO_IZQ` | Gira hacia atrás con ángulo de **55°** para entrar al hueco. |
| 4 | `MANIOBRA_RECTO_REV` | Retrocede recto hasta el fondo del hueco. |
| 5 | `MANIOBRA_GIRO_DCH_ADEL` | Avanza girando hacia la derecha hasta quedar paralelo al bordillo. |
| 6 | `APARCADO` | El vehículo se detiene completamente. |

---

##  Detección del hueco

Para detectar una plaza de aparcamiento, el robot usa el **láser lateral derecho**:

```python
right = np.array(HAL.getRightLaserData().values)
region_dcha = right[80:140]
n_inf = np.sum(np.isinf(region_dcha))
prop_inf = n_inf / len(region_dcha)
```
* Si la proporción de valores infinitos (np.isinf) supera un umbral (PROPORCION_INF_LIBRE), se detecta un inicio de hueco.

* Cuando el valor vuelve a ser bajo, se considera el fin del hueco, y se calcula la longitud.

* Si el hueco supera MIN_LONGITUD_PLAZA, el coche inicia la maniobra.


## Alineación con los coches aparcados

El vehículo mide la **diferencia entre las distancias delanteras y traseras** del láser derecho para saber si está alineado:

```python
diff = (np.mean(right[:30]) - np.mean(right[-30:]))  # inclinación
W = -diff * 2.5
HAL.setV(V_SLOW)
HAL.setW(W)
```


## Maniobra completa de aparcamiento

Una vez alineado, el vehículo realiza tres maniobras principales:

1) Avanza un poco para colocarse correctamente

```python
HAL.setV(0.2)
time.sleep(20)

```

2) Gira hacia atrás a la izquierda (≈55°)

Controlando el ángulo de guiñada (yaw) con un control proporcional angular:

```python
desired_yaw = start_yaw + math.radians(55)
yaw_error = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))
HAL.setV(V_REVERSE)
HAL.setW(yaw_error * W_GAIN)
```

3) Retrocede recto y avanza girando a la derecha hasta quedar paralelo

Cuando detecta el fondo con el láser trasero, cambia al último ajuste hacia adelante:

```python
if d_back < BACK_STOP_DIST:
    estado = MANIOBRA_GIRO_DCH_ADEL
```
# Reusltado final 
https://www.youtube.com/watch?v=SJSc7sG7Euo
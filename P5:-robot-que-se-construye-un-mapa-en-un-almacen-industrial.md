Este blog documenta el desarrollo e implementación de un sistema avanzado de navegación reactivo-proactiva y mapeado en tiempo real para un robot móvil equipado con un sensor LiDAR de 360 haces.El núcleo del proyecto aborda dos grandes desafíos en la robótica móvil autónoma:Mitigación del ruido del sensor mediante un modelo inverso probabilístico acumulativo (Log-Odds).Evasión de bucles infinitos y entrampamientos cíclicos mediante una heurística basada en una matriz de memoria espacial de visitas.1. Arquitectura de Control y Flujo de TrabajoEl sistema opera de manera síncrona en un bucle principal regulado a una frecuencia constante de 10 Hz (Frequency.tick(10)). En cada iteración, el flujo sigue una secuencia estrictamente estructurada:[Lectura de Sensores (Pose Exacta + LiDAR)] 
                   ↓
   [Registro en Matriz de Visitas]
                   ↓
[Máquina de Estados de Exploración (Evitar Obstáculos / Desvío)]
                   ↓
 [Verificación de Movimiento Significativo (moved_enough)]
                   ↓
   [Integración del Escaneo en Grid Log-Odds]
                   ↓
     [Renderizado Sigmoidal en WebGUI]
Para aislar por completo los errores geométricos y de conversión de coordenadas de los desajustes físicos de la odometría, se utiliza la localización tridimensional exacta del simulador mediante HAL.getPose3d().
## 2. Mapeado Probabilístico mediante Grid de Ocupación (Log-Odds)

A diferencia de los enfoques binarios tradicionales que sobrescriben los valores de los píxeles de forma destructiva, este sistema implementa un mapa de ocupación probabilístico. Cada celda $(r, c)$ de la matriz log_odds almacena un valor numérico real continuo acotado entre $L_{\min} = -3.0$ y $L_{\max} = 6.0$.

### Modelo Inverso del Sensor

Cuando el LiDAR realiza un barrido, los rayos se proyectan en el espacio bidimensional y alteran el mapa de forma acumulativa:Espacio Libre ($L_{\text{FREE}} = 0.15$): Se resta este valor a todas las celdas intermedias por las que pasa el haz de luz del láser, aumentando la certeza de que la zona está despejada.Obstáculo ($L_{\text{OCC}} = 1.2$): Se suma este valor a la celda de impacto final y a su vecindario inmediato (HIT_THICKNESS = 1) para consolidar la presencia de un obstáculo (paredes o estanterías).

### Optimización Vectorial con NumPy
Para garantizar la viabilidad en tiempo real a 10 Hz procesando los 360 haces por ciclo, se ha prescindido de algoritmos iterativos pesados como Bresenham en Python puro. En su lugar, se aprovecha la vectorización nativa de NumPy mediante np.linspace para calcular simultáneamente las coordenadas del rayo:Python# Trazado de rayos optimizado y vectorizado.
```python
n = int(max(abs(e_col - r_col), abs(e_row - r_row))) + 1
cols = np.round(np.linspace(r_col, e_col, n)).astype(np.int32)
rows = np.round(np.linspace(r_row, e_row, n)).astype(np.int32)

margin = HIT_THICKNESS + 1
if n > margin:
    fc = cols[:-margin]
    fr = rows[:-margin]
    m = (fr >= 0) & (fr < MAP_H) & (fc >= 0) & (fc < MAP_W)
    log_odds[fr[m], fc[m]] -= L_FREE
```python

### Conversión Sigmoidal para Visualización
Los valores matemáticos continuos de Log-Odds se transforman en una imagen en escala de grises comprensible por la interfaz (WebGUI) aplicando la función sigmoide inversa para recuperar la probabilidad real de ocupación.

Las celdas desconocidas se mantienen en gris medio (probabilidad 0.5), los pasillos descubiertos se consolidan en blanco brillante y los obstáculos se asientan firmemente en negro puro.

## 3. Exploración Autónoma Guiada por Memoria

Para resolver las limitaciones de los algoritmos de Campos de Fuerza Virtuales (VFF), que suelen quedar atrapados en pasillos estrechos o simétricos, se ha diseñado un autómata choca-gira asistido por una rejilla paralela de memoria espacial llamada visited.
### El Rastro de Visitas

A medida que el robot navega, la función mark_visited incrementa los valores de la rejilla en un radio circular (VISIT_MARK_RADIUS = 18), equivalente al tamaño físico del robot en píxeles. Esto genera un "mapa de calor" de las zonas ya transitadas.
### Toma de Decisiones Basada en Heurística
Cuando el sensor frontal detecta una colisión inminente (front < SAFE_DIST), el robot detiene su velocidad lineal y evalúa sus opciones laterales (izquierda a 90° y derecha a 270°) a una distancia de proyección de EXPLORE_CHECK_DIST = 1.5 metros:
1. Giro Hacia lo Desconocido: Utilizando la función visited_score, el robot compara el historial de tránsito de ambos flancos. Si ambos lados son transitables (left_ok y right_ok), elegirá siempre girar hacia el lado que tenga menor puntuación de visitas, forzando al vehículo a descubrir áreas nuevas.
2. Inercia de Escape (TURN_MIN_STEPS = 12): Para evitar que el robot oscile o realice micro-giros que lo devuelvan inmediatamente al obstáculo del que intenta escapar, se le obliga a mantener el giro durante un mínimo de 12 ciclos de reloj (~1.2 segundos).
3. Mitigación de Óptimos Locales: Para romper patrones geométricos simétricos donde el robot podría quedar atrapado en un bucle cerrado, se introduce una probabilidad estocástica controlada (RANDOM_TURN_PROB = 0.3). Esto permite un 30% de probabilidad de tomar una decisión completamente aleatoria en caso de empates.

### Desvío Proactivo en Espacios Abiertos
Una de las mayores innovaciones de la lógica radica en su comportamiento en zonas despejadas. Cada 15 ciclos (OPEN_CHECK_PERIOD), el robot inspecciona de manera proactiva la zona de enfrente a una distancia de 1.0 metro. Si detecta que el camino delantero ya ha sido transitado repetidamente (ahead_visits >= OPEN_VISITED_TH), asume que está recorriendo una zona redundante e inicia un giro voluntario corto (OPEN_TURN_STEPS = 6) hacia el flanco menos explorado. Esto evita que el robot se limite a rodear el perímetro del almacén y le obliga a adentrarse en los pasillos internos de las estanterías.

## 4. Conclusiones y Resultados del Algoritmo
La integración del mapeado Log-Odds junto con la exploración proactiva basada en memoria espacial dota al robot de un comportamiento altamente eficiente. Al evaluar constantemente la densidad de visitas en su entorno, el vehículo es capaz de descartar de forma autónoma pasillos previamente explorados y maniobrar de manera limpia a través del laberinto industrial. La técnica del desvío en espacios abiertos garantiza una cobertura completa del mapa del almacén en un tiempo significativamente inferior, consolidando un entorno de navegación industrial robusto y escalable.Herramienta Interactiva de Aprendizaje: Modelo de Mapeado y MemoriaPara comprender visualmente cómo interactúan el algoritmo de Log-Odds y la Rejilla de Visitas (Memoria) descritos en el código de la práctica, puedes utilizar el siguiente simulador interactivo. Ajusta los parámetros del sensor, modifica la inercia de giro y observa en tiempo real cómo cambia la toma de decisiones del robot y cómo se va consolidando el mapa de ocupación.
5. Video
[Screencast from 2026-07-02 21-07-21.webm](https://github.com/user-attachments/assets/5ed9b634-85a5-4c9b-82d0-7559e3f1daf6)

## *Introducción*

Esta práctica recrea un entorno de almacén automatizado similar al de Amazon, donde un robot móvil debe recoger una estantería en una posición conocida y transportarla hasta una posición objetivo, utilizando un mapa 2D y un planificador de movimientos.

​
El objetivo principal es implementar la lógica de navegación global con OMPL (Open Motion Planning Library), desde la generación de caminos libres de colisiones hasta su ejecución sobre el robot holonómico proporcionado por RoboticsAcademy.

En mi implementación he resuelto la práctica con el robot holonómico en Warehouse 1, integrando:

* Conversión entre coordenadas del mundo (metros) y píxeles del mapa.

* Representación del robot y la estantería como rectángulos para la comprobación de colisiones.

* Planificación en SE2 con OMPL y el planificador RRTConnect.

* Seguimiento del camino mediante un controlador proporcional sencillo.

* Lógica de recogida y entrega de la estantería basada en una máquina de estados.

## **Entorno de trabajo**

El escenario Warehouse 1 tiene dimensiones aproximadas de 20.62 m de largo y 13.6 m de ancho y se representa con un mapa 2D de 415x273 píxeles.

​
A partir de estos datos, en el código calculo la resolución:

* RES_X = MAP_WIDTH_M / MAP_X

* RES_Y = MAP_HEIGHT_M / MAP_Y

donde MAP_WIDTH_M y MAP_HEIGHT_M vienen de los límites del mundo dimensions = [-10.3, -6.8, 10.3, 6.8]. Esta resolución me permite convertir cualquier punto del mundo en su posición equivalente en píxeles sobre el mapa.

El robot que utilizo es el holonómico descrito en el enunciado (0.3 m x 0.3 m), aunque en mi código trabajo con tamaños aproximados en píxeles (ROBOT_W, ROBOT_H) y con una estantería de tamaño aproximado (SHELF_W, SHELF_H), que uso solo para la planificación y detección de colisiones.

## **Conversión mundo ↔ mapa**

Para poder usar el mapa como un grid de colisiones y representar el camino, definí varias funciones de conversión:

* world2pixel(wx, wy): transforma coordenadas del mundo (metros) en coordenadas de imagen (columna, fila). Tomo la esquina superior izquierda del mapa como (xmin, ymax) y tengo en cuenta que las filas crecen hacia abajo.

* pixel2world(col, row): realiza la conversión inversa, devolviendo un punto en metros centrado en el píxel indicado.

* world2path y path2pixel: adaptan estas conversiones para el formato de puntos que utiliza WebGUI.showPath.

Estas funciones son críticas para conectar tres cosas: el espacio de estados de OMPL (en SE2 y metros), el mapa de ocupación (en píxeles) y los comandos de movimiento que envío al robot (también en metros).

## **Procesamiento del mapa y colisiones**

Al inicio de la ejecución, cargo el mapa original con WebGUI.getMap("/resources/exercises/amazon_warehouse/images/map.png"). Esta función devuelve una imagen con valores entre 0 y 1, que convierto a uint8 y a escala de grises. Para robustecer la detección de colisiones, aplico una erosión morfológica con OpenCV:

* Defino un kernel de tamaño EROSION x EROSION (en mi caso EROSION = 10).

* Uso cv2.erode para engordar visualmente las zonas de obstáculo (negro).

El resultado es una matriz mapa donde trabajo con un umbral FREE = 200: cualquier valor por debajo de ese umbral lo considero obstáculo. De esta manera, incluso si el robot se acerca demasiado a los bordes de las estanterías, el planificador lo considerará colisión y buscará caminos más seguros.

## **Modelo de colisión del robot y la estantería**

Para comprobar si un estado de OMPL es válido, implementé la función isStateValid(state). Esta función se encarga de:

 1. Comprobar que el centro del estado (x, y) cae dentro del mapa:

    * Uso world2pixel para obtener (col, row) y descartar estados fuera de rango.

 2. Comprobar el footprint del robot:

    * Convierto ROBOT_W y ROBOT_H a metros multiplicando por RES_X y RES_Y.

    * Llamo a rectangle_occupied_world, que:

        * Recorre un conjunto de puntos dentro de un rectángulo centrado en (cx, cy) y girado con el ángulo yaw.

        * Para cada punto, lo transforma a píxel y verifica si está libre en el mapa.

        * Si algún punto cae en obstáculo o fuera de la imagen, el estado se marca como inválido.

3. Comportamiento cuando el robot lleva la estantería (HOLDING_SHELVE = True):

   * Convierto también SHELF_W, SHELF_H a metros.

   * Defino un footprint combinado muy conservador:

       * combined_w = max(robot_w_m, shelf_w_m)

       * combined_h = robot_h_m + shelf_h_m

   * Llamo de nuevo a rectangle_occupied_world con ese rectángulo mayor.

   * Si hay colisión, el estado también se considera inválido.

Con este enfoque, al principio el robot se planifica con su footprint “pequeño” y, tras recoger la estantería, el planificador tiene en cuenta que el conjunto robot+estantería ocupa más espacio y no puede pasar por los mismos sitios estrechos.

## **Planificación con OMPL en SE2**

La planificación la implemento en la función plan, donde:

* Creo un espacio de estados ob.SE2StateSpace() y establezco unos límites en X e Y usando ob.RealVectorBounds(2) con los valores de dimensions.

* Construyo un SpaceInformation (si) y le asigno el validador de estados:

  > si.setStateValidityChecker(ob.StateValidityCheckerFn(isStateValid))

* Creo los estados de inicio y objetivo (start, goal), fijando posición y orientación (setX, setY, setYaw).

* Defino un ProblemDefinition (pdef) con esos estados.

* Selecciono el planificador og.RRTConnect y lo asocio al problema.

* Llamo a planner.solve(timeout) con un tiempo límite de planificación.

Si hay solución, recupero el SolutionPath, lo convierto a una matriz de texto con printAsMatrix y después uso create_numpy_path para pasar cada estado de SE2 a un punto en píxeles. Esta trayectoria en píxeles se almacena en pick_plan y se visualiza con WebGUI.showPath.

Uso la misma función para:

* Planificar desde la posición inicial del robot hasta la estantería (cuando aún no la lleva cargada).

* Planificar el camino de vuelta desde la posición en la que recoge la estantería hasta la pose inicial (initial_pose), esta vez con el flag HOLDING_SHELVE = True para que el footprint sea mayor.

## **Control y seguimiento de la trayectoria**

Para ejecutar la trayectoria en el robot holonómico, sigo una estrategia punto a punto:

* Mantengo un índice count que recorre los puntos de pick_plan.

* En cada iteración:

    > Convierto el punto pick_plan[count] de píxeles a metros con pixel2world.

    > Llamo a travel_point(dest_wx, dest_wy) para acercar el robot a dicho punto.

* La función getVels calcula las velocidades lineal y angular:

    * dist es la distancia al objetivo.

    * angle_radians es la diferencia entre el ángulo hacia el objetivo y el yaw actual del robot, normalizado a [−π,π].

    * La velocidad angular es ang_vel = sin(angle_radians).

    * Si la distancia es muy pequeña, ambas velocidades se ponen a cero.

    * Si la magnitud de ang_vel es grande, detengo la velocidad lineal para que el robot gire primero.

* En travel_point:

    > Obtengo la pose actual con HAL.getPose3d.

    > Llamo a getVels para calcular (vel_v, vel_w).

    > Sáturo y escalo la velocidad lineal (incluyendo una reducción si la velocidad angular es grande).

    > Envío comandos con HAL.setV y HAL.setW.

Además, después de enviar la orden, calculo la distancia real al punto actual del camino; si dist <= 0.1, considero que el waypoint está alcanzado, incremento count y paro momentáneamente el robot.

## **Máquina de estados y lógica de la tarea**

La evolución completa de la tarea la gestiono con una máquina de estados simple:

* INIT:

    > Me aseguro de que la plataforma está abajo (HAL.putdown) y guardo la pose inicial del robot (initial_pose).

    > Cargo el mapa, aplico la erosión y configuro las constantes globales.

    > Defino la posición de la estantería objetivo (por ejemplo, la estantería 1 en (3.728, 0.579)).

    > Llamo a plan para obtener un camino desde la pose actual hasta la estantería.

    > Inicializo count = 1 para no repetir el primer punto del camino (que coincide con el estado inicial).

    > Paso al estado GO_PICK.

* GO_PICK:

    > Recorro el camino hacia la estantería usando travel_point.

    > A medida que alcanzo waypoints, incremento count.

    > Cuando count >= points, significa que he llegado a la estantería y cambio al estado ROUTING_BACK.

* ROUTING_BACK:

    > Limpio la estantería en el mapa con clear_shelf, marcando como libres los píxeles que ocupaba, ya que ahora la estantería viaja con el robot y no debería considerarse obstáculo.

    > Pongo HOLDING_SHELVE = True para que el validador de estados use el footprint combinado.

    > Recupero initial_pose y planifico un camino de regreso con plan.

    > Una vez tengo un camino válido, ajusto count = 1, oriento el robot con look_down (para fijar un ángulo de referencia) y levanto la plataforma con HAL.lift.

    > Paso al estado GO_BACK.

* GO_BACK:

    > Recorro el camino de vuelta hacia initial_pose, igual que en GO_PICK.

    > Cuando se terminan los puntos, detengo el robot, vuelvo a llamar a look_down y bajo la plataforma con HAL.putdown. También vuelvo a poner HOLDING_SHELVE = False y dejo el estado en -1 (fin de la tarea).

Este ciclo cumple con el objetivo de la práctica: el robot encuentra una ruta hasta la estantería, la recoge evitando obstáculos, replanifica con el nuevo volumen que ocupa el conjunto robot+estantería, y finalmente vuelve al punto de partida para dejarla allí.

***
https://youtu.be/IJKOwOhpY9E

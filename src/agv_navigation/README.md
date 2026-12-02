# agv_navigation

El objetivo de este paquete dentro de la estructura del proyecto es encapsular todo lo relacionado a
la navegación del robot. Se excluyen elementos relacionados a localización o generación de mapas.

Dentro de los contenidos de este paquete se encuentra un planeador global sustentado sobre *gbfs*, junto con una variación de pure pursuit para vehículos holonímicos. No se cuenta con un local planer, pero sí con un radio de expansión dado en píxeles del mapa. 

Dento de este paquete se encuentran los siguientes nodos:

- gbfs_node 
- goal_pose_selector
- odometry_node [Debug]
- position_controler_node_path.py
- position_controler_node_pose.py [Debug]

## Descripción de los nodos

### gbfs_node

Este nodo es responsable de la generación de trayectorías para el vehículo, como es implicado en el nombre utiliza un algoritmo GreedyBestFirstSearch para esto, y se utiliza el radio de expansión para prevenir colisiones.

Inputs:
- /map
- /goal_pose

Outputs:
- /path

Dependencias: 
- tf2_ros
- numpy
- math
- rclpy & relacionados
- icecream

### goal_pose_selector

Este es un nodo intermedio que se encarga de segmentar la trayectoría en puntos individuales, según como el usuario haya ingresado los puntos de interez en la GUI. Esto se realiza mediante una máquina de estados interna.

Inputs:
- /goal_poses
- /stop_signal
- /pose_controller_flag

Outputs:
- /goal_pose
- /amr_position

Dependencias: 
- tf2_ros
- numpy
- math
- rclpy & relacionados
- icecream


### position_controler_node_path

Este es un nodo intermedio que se encarga de segmentar la trayectoría en puntos individuales, posteriormente transferidos a un controlador punto-a-punto. Se utiliza una estrategia análoga a pure
pursuit para esto, aprovechando un radio de visión del robot, y un constante cámbio de referencia para seguir la trayectoria.

Inputs:
- /path
- /stop_signal
- /system_enable

Outputs:
- /pose_controller_flag
- /mecanum_drive_controller/reference
- /control_vector

Dependencias: 
- helper functs -> DPID
- tf2_ros
- numpy
- math
- rclpy & relacionados
- icecream
- asyncio

### position_controler_node_pose _[Bebug]_

Es un nodo paralelo a position_controler_node_path, que se utilizó en su momento para ensayar el controlador punto a punto.

Inputs:
- /goal_pose

Outputs:
- /pose_controller_flag
- /cmd_vel
- /control_vector

Dependencias: 
- helper functs -> DPID
- tf2_ros
- numpy
- rclpy & relacionados
- icecream

### odometry_node _[Bebug]_

Es un nodo utilizado en su momento para verificar la odometría planteada para el vehículo.
En este caso, este nodo está fuera de uso.

Inputs:
- agv/motor_speed

Outputs:
- /odom

Dependencias: 
- tf2_ros
- numpy
- rclpy & relacionados

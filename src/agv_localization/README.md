# agv_localization

Este paquete encapsula todos los elementos relacionados al mapeo y localziación del robot,
utilizando tanto *slam_toolbox* como *AMCL* para estos fines. Se encuentran también, sus archivos de configuración.

Dentro de este paquete, también se almacenan los temporales de los mapas.

Dento de este paquete se encuentran los siguientes archivos .launch y de configuración:

- localization_operation.launch.py 
- localization_sim.launch.py
- mapping_operation.launch.py
- mapping_sim.launch.py
- localization_operation_params.yaml
- mapper_operation_params_online_async.yaml

## Descripción de los archivos launch

### localization_operation.launch.py / localization_sim.launch.py
Estos archivos son responsables de ejecutar la estructura de nodos relacionados con AMCL, utilizando las herramientas de lifecycle necesarias para este fin.


### mapping_operation.launch.py / mapping_sim.launch.py
Estos archivos son responsables de ejecutar la estructura de nodos relacionados con slamtoolbox.



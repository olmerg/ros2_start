# Exploración práctica de ROS 2

Lea primero [Introduction/Introduction.md](Introduction/Introduction.md). En esta práctica, cada bloque parte de una hipótesis y termina con evidencia observable.

## Preparación

```bash
cd /workspace
colcon build --packages-select py_basic_examples cpp_basic_examples
source install/setup.bash
```

## 1. Observar TurtleSim

En tres terminales:

```bash
ros2 run turtlesim turtlesim_node
```

```bash
ros2 run turtlesim turtle_teleop_key
```

```bash
ros2 run rqt_graph rqt_graph
```

Inspeccione:

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /turtle1/cmd_vel
ros2 topic echo /turtle1/cmd_vel
```

Evidencia: dibuje el flujo desde el nodo de teleoperación hasta TurtleSim e identifique el tipo de mensaje.

## 2. Mismo movimiento desde CLI, Python y C++

Detenga el control por teclado. Publique un único comando desde CLI:

```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.5}, angular: {z: 0.5}}'
```

Ejecute la versión Python:

```bash
ros2 run py_basic_examples circle_turtle
```

Deténgala con `Ctrl+C` y ejecute la versión C++:

```bash
ros2 run cpp_basic_examples circle_turtle
```

Ambos nodos deben publicar cada 0.5 segundos:

- topic: `/turtle1/cmd_vel`;
- tipo: `geometry_msgs/msg/Twist`;
- `linear.x = 0.5`;
- `angular.z = 0.5`.

Compare en otra terminal:

```bash
ros2 topic echo /turtle1/cmd_vel
ros2 topic hz /turtle1/cmd_vel
ros2 topic info /turtle1/cmd_vel --verbose
```

Evidencia: ¿qué cambia entre CLI, Python y C++? ¿Qué permanece igual en topic, tipo, datos y movimiento?

## 3. Publicador y suscriptor entre lenguajes

Ejecute estas combinaciones, una pareja a la vez.

Python publica y Python escucha:

```bash
ros2 run py_basic_examples talker
ros2 run py_basic_examples listener
```

Python publica y C++ escucha:

```bash
ros2 run py_basic_examples talker
ros2 run cpp_basic_examples listener
```

C++ publica y Python escucha:

```bash
ros2 run cpp_basic_examples talker
ros2 run py_basic_examples listener
```

Ambos publicadores usan `/message` con `std_msgs/msg/String`. Observe:

```bash
ros2 node list
ros2 topic info /message
ros2 topic hz /message
ros2 topic bw /message
ros2 topic echo --once /message
```

Evidencia: explique por qué un nodo Python recibe mensajes producidos por C++.

## 4. Cambiar frecuencia

En un publicador, cambie temporalmente el timer de 0.5 s a 0.1 s, reconstruya y mida:

```bash
colcon build --packages-select py_basic_examples cpp_basic_examples
source install/setup.bash
ros2 topic hz /message
```

Hipótesis: la frecuencia observada estará cerca de 10 Hz. Registre diferencias y restaure el valor original.

## 5. Services, actions y parameters

Con TurtleSim activo:

```bash
ros2 service list -t
ros2 service call /clear std_srvs/srv/Empty
ros2 action list -t
ros2 action send_goal /turtle1/rotate_absolute \
  turtlesim/action/RotateAbsolute '{theta: 1.57}' --feedback
ros2 param list /turtlesim
ros2 param get /turtlesim background_r
ros2 param set /turtlesim background_r 80
```

Evidencia: clasifique cada operación como solicitud-respuesta, tarea larga o configuración.

## 6. QoS, rosbag y diagnóstico

```bash
ros2 topic info /turtle1/cmd_vel --verbose
ros2 bag record -o prueba_turtlesim /turtle1/pose /turtle1/cmd_vel
```

Detenga el registro con `Ctrl+C`. Después:

```bash
ros2 bag info prueba_turtlesim
ros2 bag play prueba_turtlesim
ros2 doctor --report
ros2 daemon status
```

Evidencia: indique si el registro y el grafo contienen suficiente información para reproducir la prueba.

## 7. Cierre

Cada estudiante debe poder explicar:

- qué nodo publica y cuál consume;
- topic, tipo, unidades y frecuencia;
- diferencias entre CLI, Python y C++;
- cuándo usar topic, service, action o parameter;
- por qué una compilación correcta no basta para validar el comportamiento.

La explicación se verifica con comandos y con una ejecución real, no solo con la lectura del código.

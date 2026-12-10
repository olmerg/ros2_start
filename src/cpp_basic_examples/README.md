# Ejemplos básicos con C++

El paquete `cpp_basic_examples` implementa los mismos contratos que `py_basic_examples` usando `rclcpp`.

## Compilar

```bash
cd /workspace
colcon build --packages-select py_basic_examples cpp_basic_examples
source install/setup.bash
```

## Publicador y suscriptor

Terminal 1:

```bash
ros2 run cpp_basic_examples talker
```

Terminal 2:

```bash
ros2 run cpp_basic_examples listener
```

También puede combinar un publicador C++ con un suscriptor Python, o al contrario. Ambos publican y escuchan `std_msgs/msg/String` en `/message`.

## TurtleSim

Terminal 1:

```bash
ros2 run turtlesim turtlesim_node
```

Terminal 2:

```bash
ros2 run cpp_basic_examples circle_turtle
```

El nodo publica `geometry_msgs/msg/Twist` en `/turtle1/cmd_vel` cada 0.5 segundos, con `linear.x = 0.5` y `angular.z = 0.5`. Son los mismos datos del ejemplo Python.

## Comparar con Python

```bash
ros2 run py_basic_examples talker
ros2 run cpp_basic_examples listener
```

```bash
ros2 run cpp_basic_examples talker
ros2 run py_basic_examples listener
```

Observe que cambia la implementación, pero permanecen iguales los nombres de nodos, el tipo de mensaje, el topic y el comportamiento.

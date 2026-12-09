# Ejemplos básicos con Python

El paquete `py_basic_examples` conserva tres ejercicios sencillos para estudiar nodos y mensajes con `rclpy`.

## Publicador y suscriptor

El publicador crea un nodo, publica `std_msgs/msg/String` en `message` y espera entre publicaciones.

```bash
ros2 run py_basic_examples talker
```

En otra terminal:

```bash
ros2 run py_basic_examples listener
```

Exploración:

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /message
ros2 topic echo /message
ros2 topic hz /message
```

## Cómo se construye el publicador

```python
class MinimalPublisher(Node):
    def __init__(self):
        super().__init__('minimal_publisher')
        self.publisher_ = self.create_publisher(String, 'message', 10)
        self.timer = self.create_timer(0.5, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = String()
        msg.data = f'Hello World: {self.i}'
        self.publisher_.publish(msg)
        self.i += 1
```

Preguntas:

- ¿Qué sucede si cambia la profundidad de cola de 10 a 1?
- ¿Qué cambia si aumenta la frecuencia?
- ¿El suscriptor necesita conocer el publicador?

## Cómo se construye el suscriptor

```python
self.subscription = self.create_subscription(
    String,
    'message',
    self.listener_callback,
    10)
```

```python
def listener_callback(self, msg):
    self.get_logger().info(f'I heard: "{msg.data}"')
```

## TurtleSim en forma de publicador

`circle_turtle` publica `geometry_msgs/msg/Twist` para generar un movimiento circular.

En una terminal:

```bash
ros2 run turtlesim turtlesim_node
```

En otra:

```bash
ros2 run py_basic_examples circle_turtle
```

Si decide conectar el nodo al topic con namespace, use remapping:

```bash
ros2 run turtlesim turtlesim_node --ros-args --remap turtle1/cmd_vel:=/cmd_vel
```

## Registro del paquete

Los ejecutables se registran en `setup.py`:

```python
entry_points={
    'console_scripts': [
        'talker = py_basic_examples.min_publisher:main',
        'listener = py_basic_examples.min_subscriber:main',
        'circle_turtle = py_basic_examples.circle_turtle:main',
    ],
},
```

Las dependencias usadas por estos ejemplos se declaran en `package.xml`: `rclpy`, `std_msgs` y `geometry_msgs`.

## Compilar

```bash
cd /workspace
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --packages-select py_basic_examples
source install/setup.bash
```

## Siguientes exploraciones

Use [EXPLORACION.md](../../../EXPLORACION.md) para investigar topic, parámetros, QoS, rosbag, RQT y launch sin asumir que el código generado por un asistente es correcto.

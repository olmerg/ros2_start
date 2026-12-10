# ROS 2 Start

Entorno y ejercicios introductorios para ROS 2 Humble con TurtleSim, Python, C++ y herramientas de inspección.

## Ruta recomendada

1. Teoría: [Introducción a ROS 2](Introduction/Introduction.md).
2. Referencia Python: [Ejemplos con rclpy](src/py_basic_examples/README.md).
3. Referencia C++: [Ejemplos con rclcpp](src/cpp_basic_examples/README.md).
4. Práctica guiada: [Exploración de ROS 2](EXPLORACION.md).
5. Siguiente práctica: `lesson_urdf`.

El repositorio usa Ubuntu 22.04 y ROS 2 Humble dentro de Docker. `lesson_urdf` ya es un repositorio independiente.

## Iniciar el entorno

Desde PowerShell, dentro de `ros2_start`, construye e inicia el contenedor la primera vez o después de cambiar la configuración:

```powershell
docker compose -f docker-compose.yml -f compose.wsl.yaml up -d --build
```

Después abre todas las terminales que necesites con:

```powershell
docker compose -f docker-compose.yml -f compose.wsl.yaml exec ros2-start bash
```

Dentro de `bash`, ROS 2 ya está cargado. Ejecuta libremente TurtleSim, RQt, nodos Python, nodos C++ o comandos CLI.

En Linux nativo sustituye `compose.wsl.yaml` por `compose.linux.yaml`.

## Compilación manual

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
```

## Primer ejercicio: TurtleSim

En tres terminales dentro del contenedor:

```bash
ros2 run turtlesim turtlesim_node
```

```bash
ros2 run turtlesim turtle_teleop_key
```

```bash
ros2 run rqt_graph rqt_graph
```

Explore primero el sistema antes de programar:

```bash
ros2 node list
ros2 topic list -t
ros2 topic echo /turtle1/cmd_vel
```

## Ejemplos Python

El paquete `py_basic_examples` contiene:

- `talker`: publica un mensaje periódico.
- `listener`: recibe y muestra el mensaje.
- `circle_turtle`: publica velocidad angular y lineal para TurtleSim.

```bash
ros2 run py_basic_examples talker
ros2 run py_basic_examples listener
ros2 run py_basic_examples circle_turtle
```

El README del paquete explica cómo construir estos ejemplos paso a paso.

## Herramientas que se esperan

- CLI: `ros2 node`, `topic`, `service`, `action`, `param`, `pkg`, `bag`, `doctor`.
- Visuales: `rqt_graph`, `rqt`, RViz2.
- Construcción: `colcon`, `rosdep`.
- Registro: `ros2 bag`.

Use [EXPLORACION.md](EXPLORACION.md) para investigar el grafo y formular preguntas antes de modificar código.

## Siguiente práctica

Después de comprender nodos, topics y launch, continúe con `lesson_urdf` para estudiar links, joints, visualización y transformaciones.

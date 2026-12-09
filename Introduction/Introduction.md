# Introducción a ROS 2

## 1. Qué problema resuelve

ROS 2 permite integrar procesos de robótica mediante interfaces y herramientas comunes. Un sistema puede separar sensores, percepción, planificación, control y visualización en nodos independientes.

ROS 2 no reemplaza un sistema operativo, un simulador ni un algoritmo de control. Su función es conectar componentes, descubrirlos y transportar datos entre ellos.

## 2. Capas principales

```text
Aplicación: nodos, paquetes y algoritmos
        ↓
rclpy / rclcpp
        ↓
RCL + RMW
        ↓
DDS y middleware
```

El código de la aplicación usa nodos y mensajes. RMW y DDS resuelven descubrimiento, transporte y políticas de comunicación.

## 3. Nodos y grafo

Un nodo es un proceso con una responsabilidad delimitada. Los nodos pueden publicar, suscribirse, ofrecer servicios, ejecutar acciones y declarar parámetros.

Con TurtleSim activo:

```bash
ros2 node list
ros2 node info /turtlesim
ros2 run rqt_graph rqt_graph
```

Preguntas para observar:

- ¿Qué nodo produce cada topic?
- ¿Qué nodo lo consume?
- ¿Qué tipo de mensaje usa?
- ¿Qué pasaría si desaparece un publicador?

## 4. Comunicación

### Topics

Canal continuo de mensajes entre publicadores y suscriptores.

```bash
ros2 topic list -t
ros2 topic echo /turtle1/cmd_vel
ros2 topic hz /turtle1/pose
```

### Services

Solicitud breve y respuesta única.

```bash
ros2 service list
ros2 service call /clear std_srvs/srv/Empty
```

### Actions

Tareas largas con meta, feedback, resultado y cancelación.

```bash
ros2 action list
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute '{theta: 1.57}' --feedback
```

### Parameters

Configuración de un nodo durante su ejecución.

```bash
ros2 param list /turtlesim
ros2 param describe /turtlesim background_r
ros2 param get /turtlesim background_r
```

## 5. Tipo, frecuencia y tiempo

Un mensaje debe tener tipo compatible en ambos extremos. También importan la frecuencia, las unidades, los timestamps y las políticas de entrega.

Preguntas de discusión:

- ¿Un dato correcto pero antiguo sigue siendo útil?
- ¿Conviene recuperar una muestra antigua o priorizar la más reciente?
- ¿Qué ocurre si un nodo publica más rápido que otro puede procesar?

## 6. Workspace, paquete y overlay

- `workspace`: directorio que contiene paquetes bajo `src/`.
- `package`: unidad distribuible de código, configuración o recursos.
- `underlay`: instalación base, por ejemplo `/opt/ros/humble`.
- `overlay`: instalación local, por ejemplo `/workspace/install`.

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
```

## 7. Herramientas visuales

### RQT

RQT permite explorar el grafo, topics, parámetros, servicios y logs mediante plugins.

```bash
rqt
ros2 run rqt_graph rqt_graph
```

### RViz2

RViz2 visualiza transformaciones, modelos de robot, sensores y otros datos 3D.

### rosbag

Registra topics para repetir y analizar una prueba.

```bash
ros2 bag record -a
ros2 bag info <carpeta_bag>
ros2 bag play <carpeta_bag>
```

## 8. Launch

Un launch inicia varios nodos con la misma configuración. El sistema sigue siendo un conjunto de nodos; launch solo organiza el arranque.

La siguiente práctica usa TurtleSim para observar este principio antes de usar el launch de `lesson_urdf`.

## 9. Qué practicar a continuación

- Mover TurtleSim por teclado y luego por un publicador Python.
- Sustituir un comando de terminal por código.
- Observar el mismo sistema desde CLI, RQT y rosbag.
- Ejecutar [EXPLORACION.md](../EXPLORACION.md) y formular nuevas preguntas sobre el grafo.

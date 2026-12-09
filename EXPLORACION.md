# Tareas de exploración con ROS 2

Estas actividades conservan los ejemplos sencillos, pero piden usar CLI, RQT y registros para entender el sistema antes de modificarlo.

## Regla de trabajo

1. Observe el sistema actual.
2. Escriba una hipótesis sobre el comportamiento.
3. Ejecute un comando o cambie una variable.
4. Compare el resultado con la hipótesis.
5. Use una herramienta distinta para confirmar la evidencia.

Un asistente de código puede explicar un error o generar una variante, pero no sustituye los comandos de inspección ni las pruebas.

## 1. Mapa del sistema

Inicie `talker` y `listener`.

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /message
ros2 node info /minimal_publisher
ros2 node info /minimal_subscriber
ros2 run rqt_graph rqt_graph
```

Explique el sistema con nombres de nodos, topics, mensajes y direcciones del flujo. ¿Qué cambiaría al renombrar el topic?

## 2. Frecuencia y pérdida de datos

```bash
ros2 topic hz /message
ros2 topic bw /message
ros2 topic echo --once /message
```

Cambie el período del timer. Compare frecuencia esperada y observada. Después cambie temporalmente la profundidad de cola y discuta el efecto sin asumir que la pérdida es visible.

## 3. Descubrir interfaces

```bash
ros2 interface list
ros2 interface show std_msgs/msg/String
ros2 interface show geometry_msgs/msg/Twist
ros2 interface proto geometry_msgs/msg/Twist
```

Identifique campos, tipos, unidades y valores válidos. Escriba el JSON/YAML mínimo para publicar un movimiento.

## 4. CLI contra Python

Publique desde terminal y reproduzca el mismo dato desde Python:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}, angular: {z: 0.5}}'
```

Compare latencia, repetición, control de finalización y facilidad de automatización.

## 5. Servicios y acciones con TurtleSim

```bash
ros2 service list -t
ros2 service call /clear std_srvs/srv/Empty
ros2 action list -t
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute '{theta: 1.57}' --feedback
```

Describa cuándo una llamada síncrona es suficiente y cuándo necesita feedback o cancelación.

## 6. Parámetros

```bash
ros2 param list /turtlesim
ros2 param describe /turtlesim background_r
ros2 param get /turtlesim background_r
ros2 param set /turtlesim background_r 80
```

¿Cuál es la diferencia entre un dato publicado y un parámetro configurado?

## 7. Diagnóstico

```bash
ros2 doctor --report
ros2 daemon status
ros2 pkg list
ros2 pkg executables turtlesim
```

Use el reporte para distinguir un problema de ROS, una variable de entorno, una red, un paquete o una interfaz gráfica.

## 8. QoS

```bash
ros2 topic info /message --verbose
ros2 topic pub --qos-reliability reliable --rate 2 /test std_msgs/msg/String 'data: "a"'
```

Compare `reliable` y `best_effort`, y explique qué política corresponde a una odometría, un comando o un diagnóstico.

## 9. rosbag

```bash
ros2 bag record -o prueba_turtlesim /turtle1/pose /turtle1/cmd_vel
ros2 bag info prueba_turtlesim
ros2 bag play prueba_turtlesim
```

Pregunte si el registro captura todo lo necesario: topics, QoS, timestamps, configuración y versión del software.

## 10. Launch y múltiples procesos

Compare dos terminales manuales con un launch. Identifique qué se automatiza y qué permanece como responsabilidad de cada nodo.

Después continúe con `lesson_urdf` y repita el análisis usando:

```bash
ros2 topic echo /joint_states
ros2 run tf2_ros tf2_echo world end
ros2 node list
```

## Uso de asistentes de código

Puede pedir al asistente que:

- explique un traceback o un mensaje de CLI;
- proponga una variante pequeña del nodo;
- genere una prueba para un callback;
- revise el diff antes de ejecutar.

Debe verificar siempre:

- nombres y tipos con `ros2 interface`;
- paquetes con `ros2 pkg`;
- dependencias en `package.xml`;
- ejecución real con `colcon build` y ROS 2;
- que la modificación no invente parámetros, nodos o topics.

No acepte código solo porque “compila”: debe explicar qué nodo crea, qué publica o suscribe y cómo se detiene.

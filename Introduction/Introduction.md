# Introducción conceptual a ROS 2

Esta sección explica los conceptos. Los comandos, experimentos y comparaciones Python/C++ están en [EXPLORACION.md](../EXPLORACION.md).

## Qué problema resuelve

ROS 2 conecta procesos de robótica mediante interfaces y herramientas comunes. Permite separar sensores, percepción, planificación, control y visualización en componentes independientes.

ROS 2 no reemplaza el sistema operativo, el simulador ni el algoritmo de control. Su función es descubrir componentes y transportar datos entre ellos.

## Capas principales

```text
Aplicación: nodos, paquetes y algoritmos
        ↓
rclpy / rclcpp
        ↓
RCL + RMW
        ↓
DDS y middleware
```

- `rclpy` es la biblioteca cliente de Python.
- `rclcpp` es la biblioteca cliente de C++.
- RCL define la funcionalidad común de los clientes.
- RMW abstrae el middleware utilizado por la instalación.
- DDS descubre participantes y transporta los datos.

## Unidades organizativas

- Un **nodo** es un proceso con una responsabilidad delimitada.
- Un **paquete** distribuye código, dependencias, configuración o recursos.
- Un **workspace** contiene paquetes bajo `src/` y produce `build/`, `install/` y `log/`.
- El **underlay** es la instalación base, como `/opt/ros/humble`.
- El **overlay** es la instalación construida localmente, como `/workspace/install`.
- Un archivo **launch** organiza el arranque de varios nodos con una configuración común.

## Mecanismos de comunicación

### Topics

Un topic transporta un flujo continuo de mensajes entre publicadores y suscriptores. El productor y el consumidor no necesitan conocerse directamente; deben usar el mismo nombre y tipo.

### Services

Un service responde a una solicitud concreta con una respuesta única. Es apropiado para operaciones breves como limpiar una escena o consultar un estado.

### Actions

Una action representa una tarea larga. Tiene objetivo, feedback durante la ejecución, resultado final y posibilidad de cancelación.

### Parameters

Un parameter configura un nodo durante su ejecución. No es un dato periódico de sensor: pertenece a la configuración o al estado de control del nodo.

## Mensajes, tiempo y QoS

Un mensaje define los campos y tipos que viajan por un canal. El sistema debe conservar compatibilidad en nombres, tipos, unidades, orden y marcos de referencia.

También deben considerarse:

- frecuencia de publicación;
- timestamp y antigüedad del dato;
- profundidad de cola;
- fiabilidad `reliable` o `best_effort`;
- durabilidad, historial y entrega de muestras;
- pérdida, retraso y saturación del consumidor.

Un dato correcto pero antiguo puede dejar de ser útil para control. La política QoS se elige según la semántica del dato, no porque una opción sea universalmente superior.

## Herramientas de observación

- **CLI de ROS 2:** inspecciona nodos, topics, tipos, servicios, acciones, parámetros y paquetes.
- **RQT:** organiza plugins para grafo, topics, parámetros y logs.
- **RViz2:** visualiza modelos, transformaciones, sensores y datos 3D.
- **rosbag:** registra streams de datos para analizar o reproducir una prueba.

## Relación entre Python y C++

Python y C++ implementan la misma arquitectura ROS 2 mediante `rclpy` y `rclcpp`. Un nodo Python puede comunicarse con uno C++, porque comparten nombres, mensajes, QoS y middleware.

La comparación útil no es cuál lenguaje es mejor. Es identificar qué cambia en sintaxis, compilación y ejecución, y qué permanece igual en el grafo y el comportamiento.

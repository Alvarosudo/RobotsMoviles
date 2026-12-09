# Patrulla de frutas con YOLO, FSM y *behavior trees*

**Robots Móviles. Universidad de Alicante. Proyecto**

**La tarea:** el robot recorre una ruta de *waypoints* (estanterías). En cada una se para y mira qué frutas hay con **YOLO**. Si ve una fruta que **no** es de las esperadas en esa estantería, le hace una foto, **navega hasta la zona de esa fruta**, **vuelve** a la estantería donde estaba y **continúa con su ruta**. Al terminar (o al pulsar Ctrl-C) guarda un informe CSV con todas las incidencias.

El paquete sigue la misma estructura que `buscar_rojo`: cada nodo hace **una sola cosa**, y un **coordinador** (FSM con YASMIN *o* BT con py_trees_ros) decide qué hacer en cada momento. Se apoya en lo hecho en las prácticas:

| Práctica | Qué se reutiliza aquí |
|---|---|
| P1 (sensores, odometría, mapa de un rayo) | La idea de **no fiarse de una sola medida** (el detector confirma en varios frames) y de probar primero en simulación y luego en el real |
| P2 (slam_toolbox, AMCL, Nav2) | El **mapa** (`.yaml` + `.pgm`), el `nav2.yaml` y AMCL. Toda la navegación es la acción `/navigate_to_pose` de Nav2 |
| Ejemplo `buscar_rojo` | Arquitectura de nodos, `comun.py`, estados YASMIN y *behaviours* de py_trees_ros |

> **Interpretación de la tarea.** El Turtlebot no tiene brazo, así que "llevar la fruta a su zona" significa **ir hasta la zona** (para avisar/reponer) y registrar la incidencia con foto. Si tuvierais brazo, solo habría que añadir un estado "coger" antes de `IR_A_ZONA` y "dejar" al llegar.

---

## 1. Arquitectura

```mermaid
flowchart LR
  CAM[/Cámara/] --> DET[detector_frutas<br/>YOLO]
  DET -- "/detector_frutas/frutas<br/>String 'manzana,platano'" --> COORD
  DET -- "/detector_frutas/anotada<br/>Image" --> FOTO[fotografo]
  COORD{{Coordinador<br/>fsm_yasmin O bt_pytrees}} -- "srv /fotografo/hacer_foto" --> FOTO
  COORD -- "acción /navigate_to_pose" --> NAV2[Nav2 + AMCL<br/>de la práctica 2]
  SIM[detector_simulado<br/>TF + posiciones del YAML] -. "mismo topic,<br/>mismo formato" .-> COORD
```

| Nodo | Tipo | Qué hace | Interfaz |
|---|---|---|---|
| `detector_frutas` | Percepción | YOLO sobre la cámara. Publica **siempre** (también `''`) las frutas confirmadas | Publica `/detector_frutas/frutas` (`std_msgs/String`) y `/detector_frutas/anotada` (`Image`) |
| `detector_simulado` | Percepción (de mentira) | Igual interfaz que el anterior, pero calcula qué frutas "ve" a partir de la pose del robot (TF `map→base_link`) y las posiciones del YAML | Publica `/detector_frutas/frutas` |
| `fotografo` | Acción puntual | Guarda la última imagen. Devuelve la ruta del fichero | Servicio `/fotografo/hacer_foto` (`std_srvs/Trigger`) |
| Nav2 | Navegación | Planifica y sigue la ruta | Acción `/navigate_to_pose` |
| Coordinador | Coordinación | Recorre la ruta, decide si hay intrusa, gestiona la ida/vuelta. **No** procesa imágenes ni publica en `/cmd_vel` | `fsm_yasmin` **o** `bt_pytrees` |

Decisiones de diseño en las que conviene fijarse:

**El detector no conoce la misión.** Solo dice *qué ve*. Quien decide si una fruta está fuera de sitio es el coordinador, con la función `buscar_intrusa()` de `logica.py`. Así el detector se puede reutilizar en cualquier otra tarea, y la lógica de decisión es la misma en la FSM y en el BT.

**YOLO no se ejecuta en el *callback* de la imagen.** El *callback* solo guarda la última imagen; un *timer* a 5 Hz ejecuta YOLO. Una inferencia puede tardar 100–300 ms en CPU: si se hiciera en el *callback*, el nodo se quedaría atascado y se acumularían imágenes viejas (es el error típico de la sección 1.5 del ejemplo).

**Filtros contra falsos positivos.** Una fruta solo cuenta si aparece en `frames_confirmacion` imágenes seguidas, con confianza ≥ `confianza_minima` y con una caja de al menos `area_minima` píxeles. Esto último descarta frutas lejanas de *otras* estanterías (salen en gris en la imagen anotada). Es lo mismo que vimos en la P1: una sola medida no es fiable.

**Interfaz sin mensajes propios.** Las frutas viajan como texto `'manzana,platano'` en un `std_msgs/String`. Con un mensaje propio (`vision_msgs/Detection2DArray`, o uno vuestro) tendríais más información (cajas, confianza), pero haría falta un paquete `ament_cmake` de interfaces. Para lo que necesita el coordinador ("¿qué frutas veo?") basta con esto.

**Se observa parado, no en marcha.** El detector solo se escucha en el estado `OBSERVAR`, con el robot quieto en el *waypoint* y mirando a la estantería. Así: (1) las imágenes no salen movidas, (2) no hay ambigüedad sobre a qué estantería pertenece una fruta, y (3) las frutas que el robot ve mientras va o vuelve de una zona no disparan nada.

**Memoria de frutas ya gestionadas.** Como el robot no puede llevarse la fruta, al volver al *waypoint* la volvería a ver y entraría en un bucle infinito. Por eso cada *waypoint* recuerda qué intrusas ya ha gestionado (`gestionadas`).

**Toda la lógica que no depende de ROS está en `logica.py`** y tiene tests con pytest (`test/test_logica.py`). Se pueden ejecutar en cualquier ordenador, sin simulador:

```bash
cd patrulla_frutas && python3 -m pytest test/ -v
```

### 1.1. Cada nodo se prueba por separado

```bash
# ¿YOLO ve las frutas? (poned una manzana/plátano/naranja real o en una pantalla delante de la cámara)
ros2 run patrulla_frutas detector_frutas --ros-args -p topic_imagen:=/camera/color/image_raw
ros2 topic echo /detector_frutas/frutas
ros2 run rqt_image_view rqt_image_view /detector_frutas/anotada

# ¿El detector simulado "ve" lo que debe? (necesita AMCL localizado)
ros2 run patrulla_frutas detector_simulado

# ¿El fotógrafo guarda la foto?
ros2 run patrulla_frutas fotografo
ros2 service call /fotografo/hacer_foto std_srvs/srv/Trigger

# ¿Nav2 llega a un waypoint? (igual que en la P2, pero desde terminal)
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -10.0, y: 5.0}, orientation: {w: 1.0}}}}" --feedback
```

---

## 2. La misión: `config/mision.yaml`

La ruta, las frutas esperadas y las zonas **no están en el código**, sino en un YAML. Cambiar la misión no requiere recompilar (con `--symlink-install`) ni tocar Python.

```yaml
vueltas: 1                 # 0 = patrullar indefinidamente
ruta:
  - nombre: estanteria_manzanas
    x: -10.0
    y: 5.0
    yaw: 180.0             # grados: hacia dónde mira el robot (hacia la estantería)
    frutas_esperadas: [manzana]
  # ...
zonas:                     # a dónde ir si una fruta está fuera de sitio
  platano: {x: -5.0, y: -6.0, yaw: 0.0}
frutas_simuladas:          # solo para detector_simulado
  - {fruta: platano, x: -11.5, y: 5.5}
```

Al arrancar, el coordinador **valida** el fichero (como `sm.validate()` en YASMIN): *waypoints* sin coordenadas, nombres repetidos o frutas esperadas sin zona se avisan antes de mover el robot.

> Las coordenadas de ejemplo son para el mundo de `buscar_rojo`. **Ajustadlas a vuestro mapa**: en rviz2, herramienta *Publish Point* y `ros2 topic echo /clicked_point`. Un *waypoint* dentro de un obstáculo, o demasiado pegado a una pared, hace que Nav2 falle (ver la nota sobre el margen de seguridad en la P2).

---

## 3. Coordinar con una máquina de estados (YASMIN)

```mermaid
stateDiagram-v2
  [*] --> SIGUIENTE_WAYPOINT
  SIGUIENTE_WAYPOINT --> IR_A_WAYPOINT: navegar
  SIGUIENTE_WAYPOINT --> completada: fin
  IR_A_WAYPOINT --> OBSERVAR: succeeded
  IR_A_WAYPOINT --> COMPROBAR_INTENTOS: aborted
  COMPROBAR_INTENTOS --> IR_A_WAYPOINT: reintentar
  COMPROBAR_INTENTOS --> SIGUIENTE_WAYPOINT: saltar
  OBSERVAR --> AVANZAR: despejado
  AVANZAR --> SIGUIENTE_WAYPOINT
  OBSERVAR --> HACER_FOTO: intrusa
  HACER_FOTO --> IR_A_ZONA: succeeded / sin_foto / aborted
  IR_A_ZONA --> ANOTAR_EN_ZONA: succeeded
  IR_A_ZONA --> ANOTAR_ZONA_FALLIDA: aborted
  ANOTAR_EN_ZONA --> VOLVER
  ANOTAR_ZONA_FALLIDA --> VOLVER
  VOLVER --> OBSERVAR: succeeded
  VOLVER --> AVANZAR: aborted
```

(Los `canceled` de todos los estados van a `cancelada`; no se dibujan para no liar.)

Código: [`fsm_yasmin.py`](patrulla_frutas/fsm_yasmin.py).

| Necesito… | Clase YASMIN | Estados |
|---|---|---|
| Lanzar una acción y esperar su resultado | `ActionState` | `IR_A_WAYPOINT`, `IR_A_ZONA`, `VOLVER` (**una sola clase**, `NavegarA(clave)`) |
| Llamar a un servicio | `ServiceState` | `HACER_FOTO` |
| Esperar un evento **con tiempo límite** | Estado propio (`State`) | `OBSERVAR` |
| Cálculo rápido / decisión | `CbState` | `SIGUIENTE_WAYPOINT`, `AVANZAR`, `COMPROBAR_INTENTOS`, `ANOTAR_*` |

**Un mismo estado para tres navegaciones.** `NavegarA('wp_actual')` y `NavegarA('zona_destino')` solo se diferencian en de qué variable del *blackboard* sacan el destino. `VOLVER` es literalmente "ir otra vez al *waypoint* actual", que sigue guardado en `wp_actual` mientras el robot está en la zona: ese es el "retorne" de la tarea.

**`OBSERVAR` es `EsperarRojo` con *timeout*.** Crea la suscripción al entrar, espera con `Event.wait(timeout=...)` y la destruye al salir. Si el *callback* encuentra una intrusa, levanta la bandera y el estado sale con `intrusa`; si se agota el tiempo, sale con `despejado`. Ignora el primer segundo (`asentamiento`) porque justo al llegar el robot aún está frenando.

**Tras volver se observa otra vez**, no se pasa directamente al siguiente *waypoint*: en la misma estantería puede haber más de una fruta fuera de sitio. Gracias a `gestionadas` no se repite la misma.

**Fallos.** Si un *waypoint* es inalcanzable tras `max_intentos`, se salta (la patrulla no se para por una estantería bloqueada). Si la foto falla se sigue igual. Si la zona es inalcanzable se anota y se vuelve.

**El *blackboard*: leer, modificar y volver a escribir.** En YASMIN 4+ el *blackboard* está implementado en C++; no contéis con que `blackboard['lista'].append(x)` se conserve. El código hace siempre `l = bb['lista']; l.append(x); bb['lista'] = l`.

---

## 4. Coordinar con un *behavior tree* (py_trees_ros)

```mermaid
flowchart TD
  R["⇉ Raíz<br/>SuccessOnSelected(Misión)"] --> BB["Frutas → BB<br/>(ToBlackboard)"]
  R --> V["↻ Vueltas (Repeat)"]
  V --> RUTA["→ Ruta (Sequence)"]
  RUTA --> WP1["? WP estantería_manzanas"]
  RUTA --> WP2["? WP …"]
  WP1 --> VIS["→ Visitar"]
  WP1 --> SAL["Saltar (Success)"]
  VIS --> RET["Retry x3"] --> IR["Ir a WP<br/>(acción Nav2)"]
  VIS --> HD["FailureIsSuccess<br/>Hasta despejar"] --> REP["↻ Repetir"] --> G["→ Gestionar intrusa"]
  G --> OBS["Observar<br/>SUCCESS=intrusa<br/>FAILURE=en orden"]
  G --> F["Foto (opcional)"]
  G --> LL["? Llevar a zona"]
  G --> VOL["Volver a WP<br/>(acción Nav2)"]
  LL --> IZ["→ Ir a zona (FromBlackboard) + anotar"]
  LL --> NZ["Anotar zona inalcanzable"]
```

Código: [`bt_pytrees.py`](patrulla_frutas/bt_pytrees.py).

**El árbol se genera a partir del YAML.** Cada *waypoint* es una rama `rama_waypoint(wp)`. Añadir una estantería no obliga a revisar ninguna transición: es la ventaja de "escalar" de la tabla de la sección 5 del ejemplo.

**El bucle "mientras haya intrusas" sin estados extra.** `Observar` devuelve `SUCCESS` si encuentra una intrusa y `FAILURE` si todo está en orden. `Repeat` reinicia "Gestionar intrusa" mientras tenga éxito. Cuando `Observar` falla, `Repeat` falla y `FailureIsSuccess` lo convierte en "*waypoint* despejado, sigue la ruta". `max_intrusas` limita el número de vueltas por visita.

**El destino de la zona se decide en tiempo de ejecución.** Las navegaciones a *waypoints* usan `action_clients.FromConstant` (el destino se conoce al construir el árbol). La de la zona usa `action_clients.FromBlackboard`: `Observar` deja en `goal_zona` el *goal* de la zona de la fruta que ha visto.

**Cada `Observar` tiene su memoria.** Hay una instancia por *waypoint*, así que el conjunto `gestionadas` vive dentro del *behaviour*. No hace falta un diccionario global como en la FSM.

**Ctrl-C.** `arbol.root.stop(Status.INVALID)` llama al `terminate()` de todo lo que está en marcha, lo que cancela el *goal* de Nav2. Para que dé tiempo a enviar la cancelación, `rclpy` se inicia **sin** su manejador de señales (`SignalHandlerOptions.NO`); si no, Ctrl-C apaga ROS antes y el robot seguiría navegando.

---

## 5. ¿FSM o BT para esta tarea?

Esta tarea es casi una **secuencia** (ir → mirar → [ir a zona → volver] → siguiente), así que la FSM se lee muy bien. El BT gana en dos cosas: el árbol se construye solo a partir de la lista de *waypoints*, y el bucle de "puede haber más intrusas" sale de combinar `Repeat` y `FailureIsSuccess` sin estados nuevos. Si ampliáis la tarea con cosas que pueden pasar **en cualquier momento** (batería baja, persona delante, botón de emergencia), el BT escala mejor: basta una condición cerca de la raíz.

Ideas para ampliar:

* **Detectar también en marcha.** Sustituir `IR_A_WAYPOINT` por un estado propio que lance el *goal* con un `ActionClient` y lo cancele si aparece una intrusa (o en el BT, un `Parallel` "Ir a WP" ‖ "¿intrusa?", como el "Buscar rojo" del ejemplo).
* **Localizar la fruta en el mapa** usando la profundidad de la cámara 3D (como en la P1, apartado 4) y guardarla en el informe.
* **Modelo propio.** Entrenar YOLO con vuestras frutas/objetos y pasar `modelo:=mis_pesos.pt` y `clases:=[...]`. Añadid las traducciones en `NOMBRES_YOLO` de `logica.py`.

---

## Apéndice: poner el código en marcha

### Instalación

```bash
# Dependencias ROS (además de mvsim y Nav2 de la práctica 2)
sudo apt install ros-jazzy-nav2-simple-commander ros-jazzy-py-trees-ros ros-jazzy-cv-bridge \
                 ros-jazzy-yasmin ros-jazzy-yasmin-ros ros-jazzy-yasmin-viewer

# YOLO (solo para detector_frutas). En Ubuntu 24.04 pip pide --break-system-packages.
# Forzad numpy < 2: cv_bridge de jazzy está compilado con numpy 1.x.
pip install ultralytics "numpy<2" --break-system-packages
# La primera vez que se ejecute, ultralytics descargará yolov8n.pt (6 MB).

# Compilar
cd VUESTRO_WORKSPACE/src
cp -r /ruta/a/patrulla_frutas .
cd .. && colcon build --symlink-install --packages-select patrulla_frutas
source install/setup.bash
```

> Si `import cv2` da problemas después de instalar ultralytics (choque entre el OpenCV de pip y el del sistema), desinstalad el de pip: `pip uninstall opencv-python --break-system-packages` y dejad solo `python3-opencv`.

### Probar en simulación (sin YOLO)

```bash
# 1. Simulador + Nav2 con el mapa. Con el mundo del ejemplo (desde su carpeta world/):
ros2 launch buscar_rojo preparar_sim.launch.py
#    o con vuestro mundo y mapa de la práctica 2:
#    ros2 launch mvsim launch_world.launch.py world_file:=... do_fake_localization:=false
#    ros2 launch nav2_bringup bringup_launch.py map:=./mimapa.yaml params_file:=./nav2.yaml

# 2. Pose inicial (o "2D Pose Estimate" en rviz2)
ros2 run patrulla_frutas pose_inicial --ros-args -p x:=-10.0 -p y:=10.0 -p yaw:=-90.0

# 3. Capacidades, con el detector simulado
ros2 launch patrulla_frutas capacidades.launch.py simulado:=true

# 4. UN coordinador (no los dos a la vez)
ros2 run patrulla_frutas fsm_yasmin
ros2 run patrulla_frutas bt_pytrees
#    con otra misión:  --ros-args -p mision:=/ruta/a/otra_mision.yaml

# Opcional: ver la FSM en el navegador (http://localhost:5000)
ros2 run yasmin_viewer yasmin_viewer_node
```

Con la misión de ejemplo el robot debería encontrar un plátano intruso en la primera estantería y otro en la tercera, ir a la zona de los plátanos y volver cada vez.

### Probar la navegación con el mapa del laboratorio

Ejecuta cada bloque en una terminal distinta, desde la raíz del repositorio.

1. **Arranca el mundo en MVSim.** El simulador publica `/clock` y AMCL se encarga de la localización.

   ```bash
   source activate.sh
   ros2 launch mvsim launch_world.launch.py \
     world_file:="$PWD/patrulla_frutas/worlds/laboratorio.world.xml" \
     do_fake_localization:=false disable_sim_time_clock:=false use_rviz:=false
   ```

2. **Arranca Nav2** con el mapa del laboratorio y el tiempo de simulación.

   ```bash
   source activate.sh
   ros2 launch nav2_bringup bringup_launch.py \
     map:="$PWD/patrulla_frutas/maps/mapaclaselimpio.yaml" \
     params_file:="$PWD/patrulla_frutas/config/nav2.yaml" \
     use_sim_time:=true
   ```

3. **Abre RViz y configura las visualizaciones.**

   ```bash
   source activate.sh
   rviz2
   ```

   En **Global Options**, pon **Fixed Frame** en `map`. Añade el display **Map** desde **By topic → /map** y cambia **Topic → Durability Policy** a **Transient Local** para recibir el mapa aunque se haya publicado antes de abrir RViz.

   Pulsa **2D Pose Estimate** y marca la pose inicial del robot en el mapa, `(2.0, 2.0)`, con la flecha hacia el eje `+X`. Con la pose inicial, AMCL empieza a publicar la transformación `map → odom`.

   | Qué quieres ver | Display y tópico | Ajustes |
   |---|---|---|
   | Pose estimada e incertidumbre | **By topic → /amcl_pose → PoseWithCovariance** | **Durability Policy** = **Transient Local** |
   | Nube de partículas | **By display type → nav2_rviz_plugins → ParticleCloud**, tópico `/particle_cloud` | **Reliability** = **Best Effort**, **Durability** = **Volatile** |
   | Ruta calculada por Nav2 | **By topic → /plan → Path** | Aparece cuando Nav2 calcula una ruta |

   Si la nube de partículas tarda en aparecer, mueve un poco el robot en el simulador para que AMCL actualice la estimación.

### Arrancar la navegación en el TurtleBot del laboratorio

Ejecuta estos pasos en orden, cada uno en una sesión SSH distinta abierta en el TurtleBot. Deja las sesiones abiertas. En el robot, `mapaclaselimpio.yaml` y `mapaclaselimpio.pgm` deben estar juntos en `~/Documentos`.

1. **Arranca la base Kobuki y la cámara Astra.**

   ```bash
   ros2 launch kobuki kobuki.launch.py astra:=true
   ```

2. **Arranca el láser.**

   ```bash
   ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered
   ```

3. **Publica la transformación estática entre la base y el láser.**

   ```bash
   ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser
   ```

4. **Arranca la navegación con el mapa del laboratorio.**

   ```bash
   cd ~/Documentos
   ros2 launch kobuki-mod navigation-mod.launch.py map:=mapaclaselimpio.yaml rviz:=false
   ```

### Probar con YOLO

En simulación: `capacidades.launch.py` sin `simulado:=true` (el mundo de mvsim no tiene frutas reconocibles, así que no detectará nada, pero sirve para comprobar que el nodo arranca y publica `''`). Para probar YOLO de verdad, en el **Turtlebot real** o con una webcam:

```bash
ros2 launch patrulla_frutas capacidades.launch.py topic_imagen:=/camera/color/image_raw
```

Comprobad el nombre del topic de la cámara con `ros2 topic list | grep image`. En el robot real recordad lo visto en la P1: la iluminación de la sala afecta mucho a la cámara.

### Parámetros más útiles

| Nodo | Parámetro | Por defecto | Para qué |
|---|---|---|---|
| `detector_frutas` | `confianza_minima` | 0.5 | Bajadlo si no detecta, subidlo si hay falsos positivos |
| | `area_minima` | 1500 px | Distancia máxima "efectiva" de detección |
| | `frames_confirmacion` | 3 | Frames seguidos para dar una fruta por vista |
| | `frecuencia` | 5.0 Hz | Inferencias por segundo (CPU) |
| `detector_simulado` | `distancia_max`, `campo_vision` | 2.5 m, 60º | Qué "ve" el robot simulado |
| coordinadores | `tiempo_observacion` | 6 s | Tiempo parado en cada estantería |
| | `max_intentos` | 3 | Reintentos de Nav2 por *waypoint* |
| `bt_pytrees` | `max_intrusas` | 5 | Intrusas gestionadas como mucho por visita |

Las fotos se guardan en `~/patrulla_frutas/fotos` y los informes en `~/patrulla_frutas/informe_*.csv`.

### Estructura del paquete

```
patrulla_frutas/
├── patrulla_frutas/
│   ├── logica.py             lógica SIN ROS: decisión, misión, geometría, informe (con tests)
│   ├── comun.py              nombres de topics/servicios, crear_pose()
│   ├── detector_frutas.py    percepción con YOLO
│   ├── detector_simulado.py  percepción "de mentira" para mvsim (misma interfaz)
│   ├── fotografo.py          servicio para guardar la foto de la incidencia
│   ├── pose_inicial.py       fijar la pose inicial de AMCL por código
│   ├── fsm_yasmin.py         coordinador con máquina de estados
│   └── bt_pytrees.py         coordinador con behavior tree
├── config/mision.yaml        ruta, frutas esperadas, zonas y frutas simuladas
├── launch/capacidades.launch.py
└── test/test_logica.py       tests con pytest (no necesitan ROS)
```

Versiones de referencia: ROS 2 Jazzy, YASMIN 6.x, py_trees_ros 2.x (las de `apt`), ultralytics 8.x.

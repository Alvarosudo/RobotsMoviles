# Ejecutar la patrulla de frutas

## Preparar el entorno

Desde la raíz del repositorio, con ROS 2 Jazzy, MVSim y uv instalados, ejecuta una vez:

```bash
./setup.sh
source activate.sh
```

El instalador compila el paquete principal desde `patrulla_frutas/`. La [variante con inventario](../variantes/patrulla_frutas_v2/README.md) tiene el mismo nombre ROS y se compila por separado.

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
     map:="$PWD/patrulla_frutas/maps/mimapa.yaml" \
     params_file:="$PWD/patrulla_frutas/config/nav2.yaml" \
     use_sim_time:=true
   ```

3. **Abre RViz y configura las visualizaciones.**

   ```bash
   source activate.sh
   rviz2
   ```

   En **Global Options**, pon **Fixed Frame** en `map`. Añade el display **Map** desde **By topic → /map** y cambia **Topic → Durability Policy** a **Transient Local** para recibir el mapa aunque se haya publicado antes de abrir RViz.

   Pulsa **2D Pose Estimate** y marca la pose inicial del robot en el mapa, `(6.0, 5.0)`, con la flecha hacia el eje `+X`. Con la pose inicial, AMCL empieza a publicar la transformación `map → odom`.

   | Qué quieres ver | Display y tópico | Ajustes |
   |---|---|---|
   | Pose estimada e incertidumbre | **By topic → /amcl_pose → PoseWithCovariance** | **Durability Policy** = **Transient Local** |
   | Nube de partículas | **By display type → nav2_rviz_plugins → ParticleCloud**, tópico `/particle_cloud` | **Reliability** = **Best Effort**, **Durability** = **Volatile** |
   | Ruta calculada por Nav2 | **By topic → /plan → Path** | Aparece cuando Nav2 calcula una ruta |

   Si la nube de partículas tarda en aparecer, mueve un poco el robot en el simulador para que AMCL actualice la estimación.

### Iniciar el detector y la misión en simulación

Con AMCL localizado, abre una terminal para las capacidades y otra para el coordinador. Activa el entorno en cada una.

```bash
source activate.sh
ros2 launch patrulla_frutas capacidades.launch.py simulado:=true
```

En la otra terminal elige **un** coordinador:

```bash
source activate.sh
ros2 run patrulla_frutas fsm_yasmin
# Alternativa con árbol de comportamiento:
# ros2 run patrulla_frutas bt_pytrees
```

Antes de iniciar la patrulla completa, revisa [la misión](config/mision.yaml). Parte de las coordenadas son del mundo de ejemplo. Las [mediciones en mimapa](maps/estanterias_mimapa.yaml) y su [plano](maps/estanterias_mimapa.png) sirven para ajustar las paradas del laboratorio.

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

### Comprobar los nodos por separado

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

### Carpetas del paquete

| Carpeta | Contenido |
|---|---|
| `config/` | Misión, parámetros de navegación, localización y SLAM. |
| `maps/` | Mapas de ocupación y mediciones de estanterías. |
| `worlds/` | Mundo MVSim del laboratorio. |
| `launch/` | Arranque del detector y el fotógrafo. |
| `patrulla_frutas/` | Nodos Python, coordinadores y lógica compartida. |
| `resource/` | Registro del paquete en el índice de ROS 2. |
| `test/` | Pruebas unitarias de la lógica de la misión. |

Consulta la [descripción de la arquitectura](../README.md) para entender las decisiones de los coordinadores.

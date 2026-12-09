# Patrulla de frutas con YOLO, FSM y *behavior trees*

**Robots Móviles. Universidad de Alicante. Proyecto**

**La tarea:**

1. **Barrido.** El robot recorre una ruta de *waypoints* (cestas). En cada una se para, **cuenta** con **YOLO** cuántas frutas hay de cada tipo y lo apunta en el inventario. Si ve una fruta que **no** es de las esperadas, le hace una foto, **navega hasta la zona de esa fruta**, **vuelve** a la cesta y **continúa con su ruta**.
2. **Reposición (simulada).** Al terminar el primer barrido, compara lo contado con los **mínimos** que ha puesto el usuario en la misión. Para cada fruta que falte, va a su **almacén** a "recogerla" y la lleva a las cestas donde falta.

Mientras tanto mantiene un **inventario en tiempo real** (`~/patrulla_frutas/inventario.txt`) con lo que hay en cada cesta, las frutas mal colocadas, lo que falta y la reposición. Al terminar (o al pulsar Ctrl-C) guarda además una copia con fecha del inventario y un informe CSV de las frutas mal colocadas.

El paquete sigue la misma estructura que `buscar_rojo`: cada nodo hace **una sola cosa**, y un **coordinador** (FSM con YASMIN *o* BT con py_trees_ros) decide qué hacer en cada momento. Se apoya en lo hecho en las prácticas:

| Práctica | Qué se reutiliza aquí |
|---|---|
| P1 (sensores, odometría, mapa de un rayo) | La idea de **no fiarse de una sola medida** (el detector confirma en varios frames) y de probar primero en simulación y luego en el real |
| P2 (slam_toolbox, AMCL, Nav2) | El **mapa** (`.yaml` + `.pgm`), el `nav2.yaml` y AMCL. Toda la navegación es la acción `/navigate_to_pose` de Nav2 |
| Ejemplo `buscar_rojo` | Arquitectura de nodos, `comun.py`, estados YASMIN y *behaviours* de py_trees_ros |

> **Interpretación de la tarea.** El Turtlebot no tiene brazo, así que "llevar la fruta a su zona" significa **ir hasta la zona** (para avisar/reponer) y registrar la incidencia con foto. Si tuvierais brazo, solo habría que añadir un estado "coger" antes de `IR_A_ZONA` y "dejar" al llegar.

---

## Ejecutar esta variante

Desde la raíz del repositorio, prepara primero las dependencias con `./setup.sh`. Abre una terminal nueva y compila la v2 en un workspace independiente para seleccionar la implementación correcta de `patrulla_frutas`:

```bash
raiz="$PWD"
source "$raiz/.venv/bin/activate"
source /opt/ros/jazzy/setup.bash
mkdir -p build/workspace_v2
cd build/workspace_v2
colcon build --symlink-install --base-paths "$raiz/variantes/patrulla_frutas_v2"
source install/setup.bash
ros2 pkg prefix patrulla_frutas
```

En cada terminal adicional, desde la raíz, ejecuta `source activate.sh` y después `source build/workspace_v2/install/setup.bash`. Con Nav2 y AMCL activos, lanza `ros2 launch patrulla_frutas capacidades.launch.py simulado:=true` y en otra terminal `ros2 run patrulla_frutas fsm_yasmin` o `ros2 run patrulla_frutas bt_pytrees`. Ajusta la misión de esta variante al mapa utilizado antes de enviar el robot. Las secciones siguientes describen el inventario, la reposición y las pruebas.

## 1. Arquitectura

```mermaid
flowchart LR
  CAM[/Cámara/] --> DET[detector_frutas<br/>YOLO]
  DET -- "/detector_frutas/frutas<br/>String 'manzana:3,platano:1'" --> COORD
  DET -- "/detector_frutas/anotada<br/>Image" --> FOTO[fotografo]
  COORD{{Coordinador<br/>fsm_yasmin O bt_pytrees}} -- "srv /fotografo/hacer_foto" --> FOTO
  COORD -- "acción /navigate_to_pose" --> NAV2[Nav2 + AMCL<br/>de la práctica 2]
  COORD -- "escribe en cada cambio" --> INV[(inventario.txt)]
  SIM[detector_simulado<br/>TF + posiciones del YAML] -. "mismo topic,<br/>mismo formato" .-> COORD
```

| Nodo | Tipo | Qué hace | Interfaz |
|---|---|---|---|
| `detector_frutas` | Percepción | YOLO sobre la cámara. Publica **siempre** (también `''`) las frutas confirmadas **y cuántas hay de cada una** | Publica `/detector_frutas/frutas` (`std_msgs/String`) y `/detector_frutas/anotada` (`Image`) |
| `detector_simulado` | Percepción (de mentira) | Igual interfaz que el anterior, pero calcula qué frutas "ve" a partir de la pose del robot (TF `map→base_link`) y las posiciones del YAML | Publica `/detector_frutas/frutas` |
| `fotografo` | Acción puntual | Guarda la última imagen. Devuelve la ruta del fichero | Servicio `/fotografo/hacer_foto` (`std_srvs/Trigger`) |
| Nav2 | Navegación | Planifica y sigue la ruta | Acción `/navigate_to_pose` |
| Coordinador | Coordinación | Recorre la ruta, decide si hay intrusa, gestiona la ida/vuelta, lleva el inventario y la reposición. **No** procesa imágenes ni publica en `/cmd_vel` | `fsm_yasmin` **o** `bt_pytrees` |

Decisiones de diseño en las que conviene fijarse:

**El detector no conoce la misión.** Solo dice *qué ve*. Quien decide si una fruta está fuera de sitio es el coordinador, con la función `buscar_intrusa()` de `logica.py`. Así el detector se puede reutilizar en cualquier otra tarea, y la lógica de decisión es la misma en la FSM y en el BT.

**YOLO no se ejecuta en el *callback* de la imagen.** El *callback* solo guarda la última imagen; un *timer* a 5 Hz ejecuta YOLO. Una inferencia puede tardar 100–300 ms en CPU: si se hiciera en el *callback*, el nodo se quedaría atascado y se acumularían imágenes viejas (es el error típico de la sección 1.5 del ejemplo).

**Filtros contra falsos positivos.** Una fruta solo cuenta si aparece en `frames_confirmacion` imágenes seguidas, con confianza ≥ `confianza_minima` y con una caja de al menos `area_minima` píxeles. Esto último descarta frutas lejanas de *otras* estanterías (salen en gris en la imagen anotada). Es lo mismo que vimos en la P1: una sola medida no es fiable.

**Contar frutas.** La cantidad de cada fruta es el número de cajas de YOLO. Para que un frame con una caja de más o de menos no cambie el resultado, el detector publica la **mediana** de los últimos `frames_confirmacion` frames (`confirmar_conteo()` en `logica.py`). Mientras observa la cesta, el coordinador se queda con el **máximo** de cada fruta (`max_conteo()`): si en un momento una fruta tapa a otra, en otro momento se verán todas. Ojo: con frutas muy amontonadas YOLO puede juntar dos en una caja, así que el conteo es una **estimación por defecto**.

**Interfaz sin mensajes propios.** Las frutas viajan como texto `'manzana:3,platano:1'` en un `std_msgs/String` (un nombre sin `:n` cuenta como 1, así que el formato antiguo `'manzana,platano'` sigue valiendo). Con un mensaje propio (`vision_msgs/Detection2DArray`, o uno vuestro) tendríais más información (cajas, confianza), pero haría falta un paquete `ament_cmake` de interfaces. Para lo que necesita el coordinador ("¿qué frutas veo?") basta con esto.

**Se observa parado, no en marcha.** El detector solo se escucha en el estado `OBSERVAR`, con el robot quieto en el *waypoint* y mirando a la estantería. Así: (1) las imágenes no salen movidas, (2) no hay ambigüedad sobre a qué estantería pertenece una fruta, y (3) las frutas que el robot ve mientras va o vuelve de una zona no disparan nada.

**Memoria de frutas ya gestionadas.** Como el robot no puede llevarse la fruta, al volver al *waypoint* la volvería a ver y entraría en un bucle infinito. Por eso cada *waypoint* recuerda qué intrusas ya ha gestionado (`gestionadas`).

**Toda la lógica que no depende de ROS está en `logica.py`** y tiene tests con pytest (`test/test_logica.py`). Se pueden ejecutar en cualquier ordenador, sin simulador:

```bash
cd variantes/patrulla_frutas_v2 && python3 -m pytest test/ -v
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
reponer: true              # reponer (simulado) tras el PRIMER barrido
ruta:
  - nombre: estanteria_manzanas
    x: -10.0
    y: 5.0
    yaw: 180.0             # grados: hacia dónde mira el robot (hacia la cesta)
    frutas_esperadas:      # fruta: cuántas DEBERÍA haber como mínimo
      manzana: 5
  - nombre: estanteria_fruta_variada
    # ...
    frutas_esperadas: {manzana: 2, naranja: 3}
zonas:                     # zona de cada fruta = adonde se llevan las mal colocadas
  platano: {x: -5.0, y: -6.0, yaw: 0.0}     #   y ALMACÉN del que se repone
frutas_simuladas:          # solo para detector_simulado
  - {fruta: manzana, x: -11.5, y: 5.0, cantidad: 3}
  - {fruta: platano, x: -11.5, y: 5.5}      # cantidad por defecto: 1
```

`frutas_esperadas` admite también la forma antigua, una lista (`[manzana, naranja]`): entonces se comprueba qué frutas hay, pero no cuántas, y esa cesta nunca se repone.

Al arrancar, el coordinador **valida** el fichero (como `sm.validate()` en YASMIN): *waypoints* sin coordenadas, nombres repetidos, cantidades negativas o frutas esperadas sin zona/almacén se avisan antes de mover el robot.

Con la misión de ejemplo y el detector simulado, el robot encuentra un plátano mal colocado en la primera y en la tercera cesta, ve que faltan 2 manzanas en la primera y 2 naranjas en la tercera, y al final del barrido hace: almacén de manzanas → `estanteria_manzanas` → almacén de naranjas → `estanteria_fruta_variada`.

---

## 2b. Inventario en tiempo real

El inventario es un objeto `Inventario` (en `logica.py`, sin ROS) que tienen los dos coordinadores. Cada vez que pasa algo (empieza la visita a una cesta, termina una observación, aparece una intrusa, se hace la foto, se completa un paso de la reposición) **reescribe entero** `~/patrulla_frutas/inventario.txt`. Para verlo mientras el robot trabaja:

```bash
watch -n 1 cat ~/patrulla_frutas/inventario.txt
```

El fichero se escribe primero en un `.tmp` y luego se renombra (`os.replace`), así quien lo está leyendo nunca ve un fichero a medio escribir. Al terminar se guarda una copia con fecha (`inventario_20261209_114512.txt`) para que la siguiente ejecución no la machaque.

Así queda al final de la misión de ejemplo:

```
INVENTARIO DE FRUTAS
Inicio: 2026-12-09 11:41:58    Actualizado: 2026-12-09 11:45:12
Estado: misión terminada
========================================================================

[estanteria_manzanas]  revisada (11:42:30)
  fruta        vistas  repuestas  total  mínimo   estado
  manzana           3          2      5       5   OK (repuesta)
  platano           1          -      1       -   MAL COLOCADA

[estanteria_platanos]  revisada (11:43:05)
  fruta        vistas  repuestas  total  mínimo   estado
  platano           4          -      4       4   OK

[estanteria_fruta_variada]  revisada (11:43:50)
  fruta        vistas  repuestas  total  mínimo   estado
  manzana           2          -      2       2   OK
  naranja           1          2      3       3   OK (repuesta)
  platano           1          -      1       -   MAL COLOCADA

------------------------------------------------------------------------
TOTAL POR FRUTA (cestas revisadas, vistas + repuestas)
  manzana: 7   naranja: 3   platano: 6

FRUTAS MAL COLOCADAS (2)
  11:42:12  platano en estanteria_manzanas (esperadas: manzana) -> llevada a su zona
            foto: /home/alumno/patrulla_frutas/fotos/foto_20261209_114212_31.jpg
  11:43:38  platano en estanteria_fruta_variada (esperadas: manzana naranja) -> llevada a su zona
            foto: /home/alumno/patrulla_frutas/fotos/foto_20261209_114338_02.jpg

FALTAN (según los mínimos de la misión)
  nada

REPOSICIÓN (simulada: el robot no tiene brazo)
  Plan:
    1. recoger 2 manzana en el almacén de manzana
    2. entregar 2 manzana en estanteria_manzanas
    3. recoger 2 naranja en el almacén de naranja
    4. entregar 2 naranja en estanteria_fruta_variada
  Hecho:
    11:44:10  recogidas 2 manzana en el almacén de manzana
    11:44:31  repuestas 2 manzana en estanteria_manzanas
    11:44:52  recogidas 2 naranja en el almacén de naranja
    11:45:12  repuestas 2 naranja en estanteria_fruta_variada
```

Las cestas que todavía no se han visitado salen como `pendiente` con lo que se espera en ellas; las que Nav2 no alcanza, como `inalcanzable`.

**¿Por qué un objeto y no un nodo aparte?** Se podría hacer un nodo `inventario` que escuche eventos en un topic, pero el inventario necesita saber *en qué cesta está el robot* y *qué se espera allí*, y eso solo lo sabe el coordinador. Además el plan de reposición se calcula a partir del inventario. Por eso es un objeto Python que se pasa a los estados al construirlos (en la FSM **no** va en el *blackboard*: así no hay que preocuparse de si YASMIN copia los objetos).

---

## 2c. Reposición simulada

El Turtlebot no puede coger fruta, así que la reposición es un **recorrido**: el robot va de verdad al almacén y a las cestas, y el inventario apunta las frutas como `repuestas`. Si tuvierais brazo, solo habría que añadir "coger" al llegar al almacén y "dejar" al llegar a la cesta.

Cómo se calcula el plan (`plan_reposicion()` en `logica.py`):

1. Para cada cesta **revisada**, `faltan = mínimo − vistas`. Las cestas no revisadas (inalcanzables) no se reponen a ciegas.
2. Se agrupa **por fruta**: un solo viaje al almacén de manzanas recoge todas las manzanas que faltan en cualquier cesta, y luego se reparten en el orden de la ruta. Así se ahorran viajes.
3. Si una fruta no tiene zona/almacén, se anota en el inventario y no se repone.

Fallos: si Nav2 no llega a una cesta, esa entrega se apunta como `NO repuestas` y se sigue. Si no llega al **almacén**, se cancelan todas las entregas de esa fruta, porque no se ha recogido nada. La reposición solo se hace tras el **primer** barrido; en las vueltas siguientes (`vueltas: 2` o `0`) el robot solo patrulla. Con `reponer: false` no se repone nunca.

La clase `PlanReposicion` tiene tres métodos que la FSM y el BT usan igual: `preparar()` calcula el plan, `siguiente()` devuelve el próximo paso, y `terminar(ok)` lo apunta en el inventario.

> Las coordenadas de ejemplo son para el mundo de `buscar_rojo`. **Ajustadlas a vuestro mapa**: en rviz2, herramienta *Publish Point* y `ros2 topic echo /clicked_point`. Un *waypoint* dentro de un obstáculo, o demasiado pegado a una pared, hace que Nav2 falle (ver la nota sobre el margen de seguridad en la P2).

---

## 3. Coordinar con una máquina de estados (YASMIN)

```mermaid
stateDiagram-v2
  [*] --> SIGUIENTE_WAYPOINT
  SIGUIENTE_WAYPOINT --> IR_A_WAYPOINT: navegar
  SIGUIENTE_WAYPOINT --> PLANIFICAR_REPOSICION: fin_barrido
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
  PLANIFICAR_REPOSICION --> SIGUIENTE_PASO: reponer
  PLANIFICAR_REPOSICION --> FIN_VUELTA: nada
  SIGUIENTE_PASO --> IR_A_PASO: navegar
  SIGUIENTE_PASO --> FIN_VUELTA: fin
  IR_A_PASO --> PASO_HECHO: succeeded
  IR_A_PASO --> PASO_FALLIDO: aborted
  PASO_HECHO --> SIGUIENTE_PASO
  PASO_FALLIDO --> SIGUIENTE_PASO
  FIN_VUELTA --> SIGUIENTE_WAYPOINT: otra
  FIN_VUELTA --> completada: fin
```

(Los `canceled` de todos los estados van a `cancelada`; no se dibujan para no liar.)

Código: [`fsm_yasmin.py`](patrulla_frutas/fsm_yasmin.py).

| Necesito… | Clase YASMIN | Estados |
|---|---|---|
| Lanzar una acción y esperar su resultado | `ActionState` | `IR_A_WAYPOINT`, `IR_A_ZONA`, `VOLVER`, `IR_A_PASO` (**una sola clase**, `NavegarA(clave)`) |
| Llamar a un servicio | `ServiceState` | `HACER_FOTO` |
| Esperar un evento **con tiempo límite** | Estado propio (`State`) | `OBSERVAR` |
| Cálculo rápido / decisión | `CbState` | `SIGUIENTE_WAYPOINT`, `AVANZAR`, `COMPROBAR_INTENTOS`, `ANOTAR_*`, `PLANIFICAR_REPOSICION`, `SIGUIENTE_PASO`, `PASO_*`, `FIN_VUELTA` |

**Un mismo estado para tres navegaciones.** `NavegarA('wp_actual')` y `NavegarA('zona_destino')` solo se diferencian en de qué variable del *blackboard* sacan el destino. `VOLVER` es literalmente "ir otra vez al *waypoint* actual", que sigue guardado en `wp_actual` mientras el robot está en la zona: ese es el "retorne" de la tarea.

**La reposición reutiliza las piezas.** `IR_A_PASO` es otro `NavegarA`, esta vez con la clave `paso_destino`. `SIGUIENTE_PASO` saca el próximo paso del plan y deja su punto en el *blackboard*. El bucle `SIGUIENTE_PASO → IR_A_PASO → PASO_* → SIGUIENTE_PASO` termina cuando no quedan pasos. Las funciones de los `CbState` están definidas dentro de `crear_maquina()` (*closures*), así pueden usar el inventario y el plan sin meterlos en el *blackboard*.

**`OBSERVAR` es `EsperarRojo` con *timeout*.** Crea la suscripción al entrar, espera con `Event.wait(timeout=...)` y la destruye al salir. Mientras tanto va acumulando el conteo de frutas, que apunta en el inventario al salir. Si el *callback* encuentra una intrusa, levanta la bandera y el estado sale con `intrusa`; si se agota el tiempo, sale con `despejado`. El inventario se escribe desde `execute()` y no desde el *callback*, que corre en otro hilo. Ignora el primer segundo (`asentamiento`) porque justo al llegar el robot aún está frenando.

**Tras volver se observa otra vez**, no se pasa directamente al siguiente *waypoint*: en la misma estantería puede haber más de una fruta fuera de sitio. Gracias a `gestionadas` no se repite la misma.

**Fallos.** Si un *waypoint* es inalcanzable tras `max_intentos`, se salta (la patrulla no se para por una estantería bloqueada). Si la foto falla se sigue igual. Si la zona es inalcanzable se anota y se vuelve.

**El *blackboard*: leer, modificar y volver a escribir.** En YASMIN 4+ el *blackboard* está implementado en C++; no contéis con que `blackboard['lista'].append(x)` se conserve. El código hace siempre `l = bb['lista']; l.append(x); bb['lista'] = l`.

---

## 4. Coordinar con un *behavior tree* (py_trees_ros)

```mermaid
flowchart TD
  R["⇉ Raíz<br/>SuccessOnSelected(Misión)"] --> BB["Frutas → BB<br/>(ToBlackboard)"]
  R --> V["↻ Vueltas (Repeat)"]
  V --> VU["→ Vuelta"]
  VU --> NV["Nueva vuelta"]
  VU --> RUTA["→ Barrido (Sequence)"]
  VU --> REP2["→ Reposición"]
  REP2 --> PP["Preparar plan"]
  REP2 --> HT["FailureIsSuccess<br/>Hasta terminar"] --> PA["↻ Pasos"] --> PASO["→ Paso"]
  PASO --> SP["Siguiente paso<br/>FAILURE = no quedan"]
  PASO --> IRP["? Ir"]
  IRP --> IRP1["→ Ir a paso (FromBlackboard) + Paso hecho"]
  IRP --> IRP2["Paso fallido"]
  RUTA --> WP1["? WP estantería_manzanas"]
  RUTA --> WP2["? WP …"]
  WP1 --> VIS["→ Visitar"]
  WP1 --> SAL["Inalcanzable<br/>(inventario)"]
  VIS --> EV["Empezar visita"]
  VIS --> RET["Retry x3"] --> IR["Ir a WP<br/>(acción Nav2)"]
  VIS --> HD["FailureIsSuccess<br/>Hasta despejar"] --> REP["↻ Repetir"] --> G["→ Gestionar intrusa"]
  G --> OBS["Observar (cuenta)<br/>SUCCESS=intrusa<br/>FAILURE=en orden"]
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

**`Accion`: el `CbState` de py_trees.** Un *behaviour* genérico que ejecuta una función instantánea y devuelve `SUCCESS`. Se usa para todo lo que es apuntar en el inventario o avanzar el plan: `Accion('Paso hecho', lambda: plan.terminar(True))`.

**La reposición es la misma idea que "Hasta despejar".** `Siguiente paso` devuelve `FAILURE` cuando el plan está vacío. Eso hace fallar `Repeat` y `FailureIsSuccess` lo convierte en "reposición terminada". `Preparar plan` solo calcula algo la primera vez, así que en las vueltas siguientes la rama termina enseguida sin mover el robot.

**Cada `Observar` tiene su memoria.** Hay una instancia por *waypoint*, así que el conjunto `gestionadas` vive dentro del *behaviour*. No hace falta un diccionario global como en la FSM.

**Ctrl-C.** `arbol.root.stop(Status.INVALID)` llama al `terminate()` de todo lo que está en marcha, lo que cancela el *goal* de Nav2. Para que dé tiempo a enviar la cancelación, `rclpy` se inicia **sin** su manejador de señales (`SignalHandlerOptions.NO`); si no, Ctrl-C apaga ROS antes y el robot seguiría navegando.

---

## 5. ¿FSM o BT para esta tarea?

Esta tarea es casi una **secuencia** (ir → mirar → [ir a zona → volver] → siguiente), así que la FSM se lee muy bien. El BT gana en dos cosas: el árbol se construye solo a partir de la lista de *waypoints*, y el bucle de "puede haber más intrusas" sale de combinar `Repeat` y `FailureIsSuccess` sin estados nuevos. Si ampliáis la tarea con cosas que pueden pasar **en cualquier momento** (batería baja, persona delante, botón de emergencia), el BT escala mejor: basta una condición cerca de la raíz.

Ideas para ampliar:

* **Detectar también en marcha.** Sustituir `IR_A_WAYPOINT` por un estado propio que lance el *goal* con un `ActionClient` y lo cancele si aparece una intrusa (o en el BT, un `Parallel` "Ir a WP" ‖ "¿intrusa?", como el "Buscar rojo" del ejemplo).
* **Capacidad del robot.** Ahora en un viaje al almacén se recoge todo lo que falta de esa fruta. Con un límite (`capacidad: 6`) habría que partir los viajes en `plan_reposicion()`; ni la FSM ni el BT cambiarían.
* **Localizar la fruta en el mapa** usando la profundidad de la cámara 3D (como en la P1, apartado 4) y guardarla en el informe.
* **Modelo propio.** Entrenar YOLO con vuestras frutas/objetos y pasar `modelo:=mis_pesos.pt` y `clases:=[...]`. Añadid las traducciones en `NOMBRES_YOLO` de `logica.py`.

---

## Apéndice: poner el código en marcha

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

# 4. UN coordinador (no los dos a la vez). En otra terminal:  watch -n 1 cat ~/patrulla_frutas/inventario.txt
ros2 run patrulla_frutas fsm_yasmin
ros2 run patrulla_frutas bt_pytrees
#    con otra misión:  --ros-args -p mision:=/ruta/a/otra_mision.yaml

# Opcional: ver la FSM en el navegador (http://localhost:5000)
ros2 run yasmin_viewer yasmin_viewer_node
```

Con la misión de ejemplo el robot debería encontrar un plátano intruso en la primera estantería y otro en la tercera, e ir a la zona de los plátanos y volver cada vez. Al terminar el barrido repone 2 manzanas y 2 naranjas (sección 2).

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
| | `fichero_inventario` | `~/patrulla_frutas/inventario.txt` | Dónde se escribe el inventario en tiempo real |
| `bt_pytrees` | `max_intrusas` | 5 | Intrusas gestionadas como mucho por visita |

Las fotos se guardan en `~/patrulla_frutas/fotos`, el inventario en `~/patrulla_frutas/inventario.txt` (con copia `inventario_<fecha>.txt` al terminar) y el informe de frutas mal colocadas en `~/patrulla_frutas/informe_*.csv`.

### Estructura del paquete

```
patrulla_frutas/
├── patrulla_frutas/
│   ├── logica.py             lógica SIN ROS: decisión, conteo, misión, inventario,
│   │                         plan de reposición, informe (con tests)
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

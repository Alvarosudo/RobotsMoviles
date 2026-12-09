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

## Módulos y guías

| Carpeta | Contenido |
|---|---|
| [patrulla_frutas](patrulla_frutas/README.md) | Patrulla principal, simulación en el mapa del laboratorio, robot físico, detección y registro de incidencias. |
| [variantes/patrulla_frutas_v2](variantes/patrulla_frutas_v2/README.md) | Variante de la patrulla con recuento por cesta, inventario y reposición simulada. |
| [hito1](hito1/README.md) | Selección de cesta con gestos, navegación e inspección con YOLO. |
| [vision](vision/README.md) | Pruebas independientes de webcam y pesos del detector en `modelos/`. |

La raíz contiene `setup.sh` y `activate.sh` para preparar y activar el entorno ROS 2 Jazzy, junto con la configuración de Python y el bloqueo de dependencias de uv. Para empezar en el laboratorio, sigue la [guía de ejecución](patrulla_frutas/README.md).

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

## 2. La misión de la patrulla principal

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

Código: [`fsm_yasmin.py`](patrulla_frutas/patrulla_frutas/fsm_yasmin.py).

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

Código: [`bt_pytrees.py`](patrulla_frutas/patrulla_frutas/bt_pytrees.py).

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

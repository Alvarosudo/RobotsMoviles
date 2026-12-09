# Hito 1 · Inspección de cestas por gestos

El operador elige una cesta mostrando los dedos ante la cámara. El robot navega hasta ella con Nav2 y comprueba qué frutas detecta al llegar.

1. `camara_portatil.py` publica imágenes de la webcam en `/color/image_raw`. Los nodos de gestos y frutas pueden escuchar también la cámara del robot mediante el parámetro `image_topic`.
2. `nodo_gestos.py` usa MediaPipe y cuenta los dedos índice, medio y anular levantados. Un dedo selecciona plátano, dos seleccionan naranja y tres seleccionan manzana. Tras 12 imágenes consecutivas con el mismo conteo y con un intervalo mínimo de cuatro segundos entre órdenes, publica la selección en `/orden_cesta`.
3. `coordinador.py` inicializa la pose, espera a Nav2 y AMCL y envía el objetivo de la cesta. Las coordenadas de la pose inicial y de los tres destinos están en `waypoints.json`, con posiciones en metros y orientación en radianes.
4. `nodo_yolo.py` usa `best.pt` por defecto y publica los tipos de fruta detectados en `/frutas_detectadas`. Al llegar, el coordinador recoge detecciones durante tres segundos y publica en `/alerta_cesta` si solo vio la fruta esperada, si encontró otras o si no detectó ninguna.

La entrega incluye el mapa de ocupación (`mimapa.yaml` y `mimapa.pgm`), el modelo de manos `hand_landmarker.task` y los pesos de YOLO `best.pt` y `yolo11s.pt`. El coordinador requiere una instalación de Nav2 y AMCL ya en marcha.

## Ejecución

Arranca Nav2 y AMCL con el mapa de la práctica y revisa que la pose inicial y los destinos de `waypoints.json` correspondan al escenario. Estos scripts requieren ROS 2, cv_bridge, OpenCV, Ultralytics y MediaPipe con la API Tasks. Desde la raíz, ejecuta `source activate.sh` en cada terminal. Si falta MediaPipe en ese entorno, instálalo con `uv pip install mediapipe`.

Ejecuta cada línea en una terminal independiente:

```bash
python hito1/camara_portatil.py
python hito1/nodo_yolo.py
python hito1/nodo_gestos.py
python hito1/coordinador.py
ros2 topic echo /alerta_cesta
```

El primer nodo proporciona imágenes para las pruebas con webcam. Si la cámara del robot ya publica imágenes, configura los dos detectores con `--ros-args -p image_topic:=/nombre/del/topic`. Muestra uno, dos o tres dedos para iniciar la inspección.

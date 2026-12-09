from pathlib import Path

import cv2
from ultralytics import YOLO

model = YOLO(str(Path(__file__).resolve().parent / "modelos" / "Version3.pt"))
cap = cv2.VideoCapture(0)

while cap.isOpened():
    ret, frame = cap.read()
    if not ret:
        break

    # Ejecutar detección en el fotograma actual
    results = model(frame, conf=0.6, verbose=False)

    # Imprimir en consola las frutas detectadas
    for box in results[0].boxes:
        clase_id = int(box.cls[0])
        nombre_fruta = model.names[clase_id]
        confianza = float(box.conf[0])
        print(f"Detectado: {nombre_fruta} ({confianza:.2f})")

    # Mostrar ventana con resultados
    annotated_frame = results[0].plot()
    cv2.imshow("Prueba Almacen YOLO - Pulsa Q para salir", annotated_frame)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()

# Probar YOLO con una webcam

Desde la raíz del proyecto, activa el entorno y ejecuta una de las dos pruebas:

```bash
source activate.sh
python vision/camara.py
# Alternativa con guardado de resultados:
python vision/prueba.py
```

`camara.py` muestra las detecciones e imprime clase y confianza. Pulsa Q para salir. `prueba.py` abre la webcam mediante Ultralytics y guarda las predicciones. Ambos cargan `modelos/Version3.pt`. La carpeta `modelos/` reúne las cuatro versiones de pesos del equipo.

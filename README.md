# Sistema de Auditoría de Inventario con TurtleBot y YOLO11

Sistema de visión artificial e inspección autónoma desarrollado para un robot **TurtleBot**, diseñado para navegar por un entorno de almacén simulado (aula) y auditar el stock de frutas en estanterías predefinidas mediante detección de objetos en tiempo real.

---

## Descripción del Proyecto

El sistema combina navegación por coordenadas conocidas en un mapa previamente levantado con inferencia de visión artificial basada en **YOLO11**. El robot se desplaza secuencialmente hacia las distintas secciones de las estanterías, captura imágenes de los productos disponibles y contabiliza las unidades detectadas para verificar el inventario.

### Clases Detectadas
El modelo ha sido entrenado y optimizado para identificar las frutas objetivo del almacén:
* **Manzana roja** (`Red apple`)
* **Plátano** (`bananas`)
* **Pepino** (`cucumber`)
* **Berenjena** (`eggplant`)
* **Naranja** (`orange`)

---

## Estructura del Repositorio

```text
├── models/
│   ├── best.pt              # Pesos entrenados del modelo YOLO11
├── scripts/
│   └── prueba.py          # Script de verificación en tiempo real mediante webcam/OpenCv
├── pyproject.toml           # Configuración del proyecto y dependencias gestionadas con uv
├── uv.lock                  # Archivo de bloqueo de versiones exactas
└── README.md

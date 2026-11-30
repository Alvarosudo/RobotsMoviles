"""Lógica de la misión SIN dependencias de ROS.

Todo lo que hay aquí son funciones "puras": reciben datos y devuelven datos.
Por eso se pueden probar con pytest sin lanzar ni simulador ni Nav2
(ver test/test_logica.py). Tanto la FSM como el behavior tree usan estas
mismas funciones, así que la decisión "¿esta fruta está fuera de sitio?"
se toma igual en los dos coordinadores.
"""
import csv
import math
import os
from datetime import datetime

import yaml

# YOLO (modelo COCO) devuelve los nombres en inglés. Los traducimos para que
# el fichero de misión pueda escribirse en castellano. Si entrenáis vuestro
# propio modelo con otras clases, añadidlas aquí (o usad directamente el
# nombre que devuelva el modelo: lo que no está en el diccionario se deja igual).
NOMBRES_YOLO = {
    'apple': 'manzana',
    'banana': 'platano',
    'orange': 'naranja',
}


def traducir(nombre_yolo: str) -> str:
    return NOMBRES_YOLO.get(nombre_yolo, nombre_yolo)


# --------------------------------------------------------------------------
# Mensajes del detector
# --------------------------------------------------------------------------
def frutas_a_texto(frutas) -> str:
    """Conjunto de frutas -> texto del mensaje std_msgs/String ('manzana,platano')."""
    return ','.join(sorted(frutas))


def parsear_frutas(texto: str) -> set:
    """Texto del mensaje std_msgs/String -> conjunto de frutas. '' -> set()."""
    return {f.strip() for f in texto.split(',') if f.strip()}


# --------------------------------------------------------------------------
# Decisión principal de la tarea
# --------------------------------------------------------------------------
def buscar_intrusa(vistas, esperadas, gestionadas):
    """Devuelve la primera fruta vista que NO se espera aquí y que todavía no
    se ha gestionado, o None si todo está en orden.

    'gestionadas' evita un bucle infinito: el robot no tiene brazo, así que
    cuando vuelve al waypoint la fruta intrusa sigue ahí y la volvería a ver.
    """
    for fruta in sorted(vistas):            # sorted: resultado determinista
        if fruta not in esperadas and fruta not in gestionadas:
            return fruta
    return None


# --------------------------------------------------------------------------
# Fichero de misión
# --------------------------------------------------------------------------
class ErrorMision(ValueError):
    pass


def _punto(d, donde):
    try:
        return {'x': float(d['x']), 'y': float(d['y']),
                'yaw': math.radians(float(d.get('yaw', 0.0)))}
    except (KeyError, TypeError, ValueError) as e:
        raise ErrorMision(f'{donde}: hacen falta x, y (y opcionalmente yaw en grados): {e}')


def cargar_mision(ruta_fichero: str) -> dict:
    """Lee y valida el YAML de la misión. Los yaw se devuelven en RADIANES.

    Validamos al arrancar por la misma razón que YASMIN tiene sm.validate():
    mejor un error claro ahora que un fallo raro a mitad de la patrulla.
    """
    with open(ruta_fichero, encoding='utf-8') as f:
        datos = yaml.safe_load(f) or {}
    return validar_mision(datos)


def validar_mision(datos: dict) -> dict:
    if not datos.get('ruta'):
        raise ErrorMision('La misión no tiene ningún waypoint en "ruta"')

    ruta = []
    nombres = set()
    for i, wp in enumerate(datos['ruta']):
        nombre = wp.get('nombre', f'wp{i}')
        if nombre in nombres:
            raise ErrorMision(f'Waypoint repetido: {nombre}')
        nombres.add(nombre)
        punto = _punto(wp, f'waypoint {nombre}')
        punto['nombre'] = nombre
        punto['frutas_esperadas'] = sorted(wp.get('frutas_esperadas', []))
        ruta.append(punto)

    zonas = {fruta: _punto(p, f'zona de {fruta}')
             for fruta, p in (datos.get('zonas') or {}).items()}

    simuladas = []
    for i, s in enumerate(datos.get('frutas_simuladas') or []):
        if 'fruta' not in s:
            raise ErrorMision(f'frutas_simuladas[{i}] no tiene campo "fruta"')
        simuladas.append({'fruta': s['fruta'], 'x': float(s['x']), 'y': float(s['y'])})

    return {
        'vueltas': int(datos.get('vueltas', 1)),
        'ruta': ruta,
        'zonas': zonas,
        'frutas_simuladas': simuladas,
    }


def frutas_sin_zona(mision: dict) -> set:
    """Frutas que se esperan en algún waypoint pero no tienen zona: si aparecen
    fuera de sitio el robot no sabrá a dónde llevarlas. Sirve para avisar al arrancar."""
    esperadas = {f for wp in mision['ruta'] for f in wp['frutas_esperadas']}
    return esperadas - set(mision['zonas'])


# --------------------------------------------------------------------------
# Geometría (para el detector simulado)
# --------------------------------------------------------------------------
def normalizar_angulo(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def frutas_visibles(x, y, yaw, frutas, distancia_max, campo_vision):
    """Frutas dentro de un 'cono' delante del robot. campo_vision en radianes (total)."""
    vistas = set()
    for f in frutas:
        dx, dy = f['x'] - x, f['y'] - y
        if math.hypot(dx, dy) > distancia_max:
            continue
        if abs(normalizar_angulo(math.atan2(dy, dx) - yaw)) <= campo_vision / 2:
            vistas.add(f['fruta'])
    return vistas


# --------------------------------------------------------------------------
# Informe final
# --------------------------------------------------------------------------
CAMPOS_INFORME = ['hora', 'waypoint', 'fruta', 'esperadas', 'zona_x', 'zona_y', 'estado', 'foto']


def nueva_incidencia(waypoint: dict, fruta: str, zona) -> dict:
    return {
        'hora': datetime.now().strftime('%H:%M:%S'),
        'waypoint': waypoint['nombre'],
        'fruta': fruta,
        'esperadas': ' '.join(waypoint['frutas_esperadas']),
        'zona_x': '' if zona is None else round(zona['x'], 2),
        'zona_y': '' if zona is None else round(zona['y'], 2),
        'estado': 'detectada' if zona is not None else 'sin_zona',
        'foto': '',
    }


def guardar_informe(incidencias, carpeta: str) -> str:
    carpeta = os.path.expanduser(carpeta)
    os.makedirs(carpeta, exist_ok=True)
    ruta = os.path.join(carpeta, datetime.now().strftime('informe_%Y%m%d_%H%M%S.csv'))
    with open(ruta, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS_INFORME)
        w.writeheader()
        w.writerows(incidencias)
    return ruta

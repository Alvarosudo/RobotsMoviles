"""Tests de la lógica de la misión. No necesitan ROS:

    cd patrulla_frutas && python3 -m pytest test/ -v
    (o, dentro del workspace:  colcon test --packages-select patrulla_frutas)
"""
import math
import os

import pytest

from patrulla_frutas.logica import (ErrorMision, buscar_intrusa, cargar_mision,
                                    frutas_a_texto, frutas_sin_zona,
                                    frutas_visibles, guardar_informe,
                                    nueva_incidencia, parsear_frutas,
                                    validar_mision)

MISION = os.path.join(os.path.dirname(__file__), '..', 'config', 'mision.yaml')


# ---- Formato del mensaje del detector ----
def test_ida_y_vuelta_del_mensaje():
    assert parsear_frutas(frutas_a_texto({'platano', 'manzana'})) == {'manzana', 'platano'}


def test_mensaje_vacio_es_nada():
    assert parsear_frutas('') == set()
    assert parsear_frutas(' , ') == set()


# ---- Decisión principal ----
def test_todo_en_orden():
    assert buscar_intrusa({'manzana'}, {'manzana'}, set()) is None


def test_detecta_intrusa():
    assert buscar_intrusa({'manzana', 'platano'}, {'manzana'}, set()) == 'platano'


def test_no_repite_una_intrusa_ya_gestionada():
    # tras volver de la zona el plátano sigue ahí: no hay que ir otra vez
    assert buscar_intrusa({'manzana', 'platano'}, {'manzana'}, {'platano'}) is None


def test_varias_intrusas_de_una_en_una():
    vistas, esperadas, gestionadas = {'naranja', 'platano'}, {'manzana'}, set()
    primera = buscar_intrusa(vistas, esperadas, gestionadas)
    gestionadas.add(primera)
    segunda = buscar_intrusa(vistas, esperadas, gestionadas)
    assert {primera, segunda} == {'naranja', 'platano'}
    gestionadas.add(segunda)
    assert buscar_intrusa(vistas, esperadas, gestionadas) is None


# ---- Fichero de misión ----
def test_mision_del_paquete_es_valida():
    m = cargar_mision(MISION)
    assert len(m['ruta']) >= 1
    assert frutas_sin_zona(m) == set()
    assert math.isclose(m['ruta'][0]['yaw'], math.pi)   # 180º -> radianes


def test_mision_sin_ruta():
    with pytest.raises(ErrorMision):
        validar_mision({'zonas': {}})


def test_waypoint_repetido():
    wp = {'nombre': 'a', 'x': 0, 'y': 0}
    with pytest.raises(ErrorMision):
        validar_mision({'ruta': [wp, wp]})


def test_waypoint_sin_coordenadas():
    with pytest.raises(ErrorMision):
        validar_mision({'ruta': [{'nombre': 'a', 'x': 0}]})


def test_frutas_sin_zona():
    m = validar_mision({'ruta': [{'x': 0, 'y': 0, 'frutas_esperadas': ['kiwi']}]})
    assert frutas_sin_zona(m) == {'kiwi'}


# ---- Detector simulado ----
FRUTAS = [{'fruta': 'manzana', 'x': 2.0, 'y': 0.0}, {'fruta': 'platano', 'x': -2.0, 'y': 0.0}]


def test_ve_lo_que_tiene_delante():
    assert frutas_visibles(0, 0, 0.0, FRUTAS, 2.5, math.radians(60)) == {'manzana'}


def test_no_ve_lo_que_tiene_detras_al_girar():
    assert frutas_visibles(0, 0, math.pi, FRUTAS, 2.5, math.radians(60)) == {'platano'}


def test_no_ve_lo_lejano():
    assert frutas_visibles(0, 0, 0.0, FRUTAS, 1.0, math.radians(60)) == set()


def test_mision_simulada_tiene_intrusas_visibles():
    """Con la misión de ejemplo, en el primer waypoint se debe ver un plátano intruso."""
    m = cargar_mision(MISION)
    wp = m['ruta'][0]
    vistas = frutas_visibles(wp['x'], wp['y'], wp['yaw'], m['frutas_simuladas'],
                             2.5, math.radians(60))
    assert buscar_intrusa(vistas, set(wp['frutas_esperadas']), set()) == 'platano'


# ---- Informe ----
def test_informe(tmp_path):
    wp = {'nombre': 'wp', 'frutas_esperadas': ['manzana']}
    inc = [nueva_incidencia(wp, 'platano', {'x': 1.0, 'y': 2.0}),
           nueva_incidencia(wp, 'kiwi', None)]
    assert inc[1]['estado'] == 'sin_zona'
    ruta = guardar_informe(inc, str(tmp_path))
    lineas = open(ruta, encoding='utf-8').read().splitlines()
    assert lineas[0].startswith('hora,waypoint,fruta')
    assert len(lineas) == 3

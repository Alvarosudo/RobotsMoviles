"""Tests de la lógica de la misión. No necesitan ROS:

    cd patrulla_frutas && python3 -m pytest test/ -v
    (o, dentro del workspace:  colcon test --packages-select patrulla_frutas)
"""
import math
import os

import pytest

from patrulla_frutas.logica import (ErrorMision, Inventario, PlanReposicion,
                                    buscar_intrusa, cargar_mision,
                                    confirmar_conteo, conteo_visible,
                                    frutas_a_texto, frutas_sin_zona,
                                    frutas_visibles, guardar_informe,
                                    max_conteo, nueva_incidencia,
                                    parsear_conteo, parsear_frutas,
                                    plan_reposicion, validar_mision)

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


# =========================================================================
# Conteo de frutas
# =========================================================================
def test_mensaje_con_cantidades():
    texto = frutas_a_texto({'platano': 1, 'manzana': 3})
    assert texto == 'manzana:3,platano:1'
    assert parsear_conteo(texto) == {'manzana': 3, 'platano': 1}
    assert parsear_frutas(texto) == {'manzana', 'platano'}


def test_formato_antiguo_sigue_valiendo():
    assert parsear_conteo('manzana,platano') == {'manzana': 1, 'platano': 1}
    assert parsear_conteo('') == {}
    assert frutas_a_texto({'manzana': 0}) == ''


def test_max_conteo():
    assert max_conteo({'manzana': 3}, {'manzana': 2, 'naranja': 1}) == {'manzana': 3, 'naranja': 1}


def test_confirmar_conteo_mediana():
    historial = [{'manzana': 3}, {'manzana': 5, 'platano': 1}, {'manzana': 3}]
    # platano no está en los 3 frames; manzana: mediana de 3, 5, 3 = 3
    assert confirmar_conteo(historial, 3) == {'manzana': 3}


def test_confirmar_conteo_pocos_frames():
    assert confirmar_conteo([{'manzana': 2}], 3) == {}
    assert confirmar_conteo([{'manzana': 2}], 1) == {'manzana': 2}


def test_conteo_visible_suma_cantidades():
    frutas = [{'fruta': 'manzana', 'x': 1.0, 'y': 0.0, 'cantidad': 3},
              {'fruta': 'manzana', 'x': 1.0, 'y': 0.2, 'cantidad': 2}]
    assert conteo_visible(0, 0, 0.0, frutas, 2.5, math.radians(60)) == {'manzana': 5}


# =========================================================================
# Mínimos en la misión
# =========================================================================
def test_frutas_esperadas_con_cantidades():
    m = validar_mision({'ruta': [{'x': 0, 'y': 0, 'frutas_esperadas': {'manzana': 5, 'kiwi': 0}}]})
    wp = m['ruta'][0]
    assert wp['frutas_esperadas'] == ['kiwi', 'manzana']
    assert wp['minimos'] == {'manzana': 5, 'kiwi': 0}


def test_frutas_esperadas_lista_sin_minimos():
    m = validar_mision({'ruta': [{'x': 0, 'y': 0, 'frutas_esperadas': ['manzana']}]})
    assert m['ruta'][0]['minimos'] == {}


def test_cantidad_negativa():
    with pytest.raises(ErrorMision):
        validar_mision({'ruta': [{'x': 0, 'y': 0, 'frutas_esperadas': {'manzana': -1}}]})


# =========================================================================
# Plan de reposición
# =========================================================================
def mision_dos_cestas():
    return validar_mision({
        'ruta': [{'nombre': 'a', 'x': 0, 'y': 0, 'frutas_esperadas': {'manzana': 5}},
                 {'nombre': 'b', 'x': 1, 'y': 0,
                  'frutas_esperadas': {'manzana': 2, 'naranja': 3, 'kiwi': 1}}],
        'zonas': {'manzana': {'x': 9, 'y': 9}, 'naranja': {'x': 8, 'y': 8}},
    })


def test_plan_agrupa_por_fruta():
    pasos, sin_almacen = plan_reposicion(mision_dos_cestas(),
                                         {'a': {'manzana': 3}, 'b': {'naranja': 1, 'kiwi': 1}})
    resumen = [(p['tipo'], p['fruta'], p['cesta'], p['cantidad']) for p in pasos]
    assert resumen == [
        ('recoger', 'manzana', None, 4),       # 2 para 'a' + 2 para 'b', un solo viaje
        ('entregar', 'manzana', 'a', 2),
        ('entregar', 'manzana', 'b', 2),
        ('recoger', 'naranja', None, 2),
        ('entregar', 'naranja', 'b', 2),
    ]
    assert sin_almacen == []


def test_plan_sin_almacen_y_cesta_no_revisada():
    # 'a' no se revisó (no está en conteos): no se repone a ciegas. El kiwi no tiene almacén.
    pasos, sin_almacen = plan_reposicion(mision_dos_cestas(),
                                         {'b': {'manzana': 2, 'naranja': 3}})
    assert pasos == []
    assert sin_almacen == [('b', 'kiwi', 1)]


def test_almacen_inalcanzable_cancela_sus_entregas(tmp_path):
    m = mision_dos_cestas()
    inv = Inventario(m, str(tmp_path / 'inv.txt'))
    inv.registrar_observacion('a', {'manzana': 3})
    inv.registrar_observacion('b', {'naranja': 1, 'kiwi': 1})
    plan = PlanReposicion(m, inv)
    assert plan.preparar() == 5
    assert plan.siguiente()['tipo'] == 'recoger'
    plan.terminar(False)                       # no se llega al almacén de manzanas
    siguiente = plan.siguiente()
    assert (siguiente['tipo'], siguiente['fruta']) == ('recoger', 'naranja')
    assert plan.preparar() == 0                # solo se planifica una vez


def test_reponer_desactivado(tmp_path):
    datos = {'reponer': False,
             'ruta': [{'nombre': 'a', 'x': 0, 'y': 0, 'frutas_esperadas': {'manzana': 5}}],
             'zonas': {'manzana': {'x': 1, 'y': 1}}}
    m = validar_mision(datos)
    inv = Inventario(m, None)
    inv.registrar_observacion('a', {})
    assert PlanReposicion(m, inv).preparar() == 0


# =========================================================================
# Inventario
# =========================================================================
def test_inventario_se_escribe_en_cada_cambio(tmp_path):
    fichero = tmp_path / 'inventario.txt'
    m = mision_dos_cestas()
    inv = Inventario(m, str(fichero))
    assert 'pendiente' in fichero.read_text(encoding='utf-8')
    inv.empezar_visita('a')
    inv.registrar_observacion('a', {'manzana': 3, 'platano': 1})
    texto = fichero.read_text(encoding='utf-8')
    assert 'FALTAN 2' in texto
    assert 'MAL COLOCADA' in texto


def test_inventario_tras_reponer(tmp_path):
    m = mision_dos_cestas()
    inv = Inventario(m, str(tmp_path / 'inv.txt'))
    inv.registrar_observacion('a', {'manzana': 3})
    inv.registrar_observacion('b', {'manzana': 2, 'naranja': 3, 'kiwi': 1})
    plan = PlanReposicion(m, inv)
    plan.preparar()
    while plan.siguiente():
        plan.terminar(True)
    filas = {f: est for f, *_, est in inv.filas('a')}
    assert filas == {'manzana': 'OK (repuesta)'}
    assert 'repuestas 2 manzana en a' in inv.texto()


def test_registrar_observacion_combina_con_maximo(tmp_path):
    inv = Inventario(mision_dos_cestas(), None)
    inv.registrar_observacion('a', {'manzana': 2})
    inv.registrar_observacion('a', {'manzana': 4})
    inv.registrar_observacion('a', {'manzana': 3})
    assert inv.conteos()['a'] == {'manzana': 4}
    inv.empezar_visita('a')                     # nueva vuelta: se empieza de cero
    assert 'a' not in inv.conteos()


# =========================================================================
# Escenario completo con la misión de ejemplo (sin ROS)
# =========================================================================
def test_mision_de_ejemplo_completa(tmp_path):
    """Hace a mano lo que hace el coordinador: visita cada cesta, mira con el detector
    simulado, apunta intrusas, y luego repone. Comprueba el resultado esperado."""
    m = cargar_mision(MISION)
    inv = Inventario(m, str(tmp_path / 'inventario.txt'))
    inv.nueva_vuelta()
    for wp in m['ruta']:
        inv.empezar_visita(wp['nombre'])
        conteo = conteo_visible(wp['x'], wp['y'], wp['yaw'], m['frutas_simuladas'],
                                2.5, math.radians(60))
        inv.registrar_observacion(wp['nombre'], conteo)
        fruta = buscar_intrusa(set(conteo), set(wp['frutas_esperadas']), set())
        if fruta:
            inv.nueva_incidencia(wp, fruta, m['zonas'][fruta])
            inv.actualizar_incidencia('estado', 'llevada_a_zona')

    assert [(i['waypoint'], i['fruta']) for i in inv.incidencias] == [
        ('estanteria_manzanas', 'platano'), ('estanteria_fruta_variada', 'platano')]

    plan = PlanReposicion(m, inv)
    assert plan.preparar() == 4
    recorrido = []
    while (paso := plan.siguiente()):
        recorrido.append(paso['punto']['nombre'])
        plan.terminar(True)
    assert recorrido == ['almacén de manzana', 'estanteria_manzanas',
                         'almacén de naranja', 'estanteria_fruta_variada']

    texto = (tmp_path / 'inventario.txt').read_text(encoding='utf-8')
    assert 'FALTAN' not in texto.split('FALTAN (')[0]      # todas las cestas completas
    assert 'repuestas 2 naranja en estanteria_fruta_variada' in texto

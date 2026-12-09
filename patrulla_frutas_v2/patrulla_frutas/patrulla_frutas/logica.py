"""Lógica de la misión SIN dependencias de ROS.

Todo lo que hay aquí son funciones y clases "puras": reciben datos y devuelven datos
(como mucho escriben un fichero). Por eso se pueden probar con pytest sin lanzar ni
simulador ni Nav2 (ver test/test_logica.py). La FSM y el behavior tree usan estas
mismas piezas, así que las decisiones ("¿esta fruta está fuera de sitio?", "¿qué hay
que reponer?") se toman igual en los dos coordinadores.

Contenido:
  * Mensajes del detector        'manzana:3,platano:1'  <->  {'manzana': 3, 'platano': 1}
  * Decisión principal           buscar_intrusa()
  * Fichero de misión            cargar_mision() / validar_mision()
  * Geometría (detector simulado)
  * Inventario                   clase Inventario: escribe el .txt en tiempo real
  * Reposición                   plan_reposicion() y clase PlanReposicion
  * Informe CSV final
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


def ahora() -> str:
    return datetime.now().strftime('%H:%M:%S')


# --------------------------------------------------------------------------
# Mensajes del detector
# --------------------------------------------------------------------------
def frutas_a_texto(frutas) -> str:
    """{'manzana': 3, 'platano': 1} -> 'manzana:3,platano:1' (texto del std_msgs/String).

    También acepta un conjunto de nombres (cada uno cuenta como 1)."""
    if not isinstance(frutas, dict):
        frutas = {f: 1 for f in frutas}
    return ','.join(f'{f}:{n}' for f, n in sorted(frutas.items()) if n > 0)


def parsear_conteo(texto: str) -> dict:
    """'manzana:3,platano:1' -> {'manzana': 3, 'platano': 1}.  '' -> {}.

    Un nombre sin ':n' cuenta como 1, así que el formato antiguo ('manzana,platano')
    sigue funcionando."""
    conteo = {}
    for trozo in texto.split(','):
        nombre, _, cantidad = trozo.strip().partition(':')
        nombre = nombre.strip()
        if not nombre:
            continue
        try:
            n = int(cantidad) if cantidad.strip() else 1
        except ValueError:
            n = 1
        if n > 0:
            conteo[nombre] = conteo.get(nombre, 0) + n
    return conteo


def parsear_frutas(texto: str) -> set:
    """Texto del mensaje -> conjunto de nombres de fruta (sin cantidades)."""
    return set(parsear_conteo(texto))


def max_conteo(a: dict, b: dict) -> dict:
    """Combina dos conteos quedándose con el máximo de cada fruta.

    Se usa durante la observación: en cada imagen puede taparse alguna fruta, así que
    nos quedamos con la imagen en la que se ven más (el detector ya filtra falsos
    positivos exigiendo varios frames seguidos)."""
    return {f: max(a.get(f, 0), b.get(f, 0)) for f in set(a) | set(b)}


def confirmar_conteo(historial, n: int) -> dict:
    """historial: conteos de los últimos frames procesados (el más reciente al final).

    Una fruta se da por vista si aparece en los n últimos frames seguidos, y su cantidad
    es la MEDIANA de esos n frames (un frame en el que YOLO cuenta una de más o de menos
    no cambia el resultado)."""
    n = max(1, int(n))
    if len(historial) < n:
        return {}
    ultimos = list(historial)[-n:]
    comunes = set(ultimos[0]).intersection(*ultimos[1:])
    return {f: sorted(h[f] for h in ultimos)[n // 2] for f in comunes}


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


def _minimos(esperadas, donde) -> dict:
    """frutas_esperadas puede ser una lista (sin mínimos) o un diccionario fruta: cantidad."""
    if not isinstance(esperadas, dict):
        return {}
    minimos = {}
    for fruta, cantidad in esperadas.items():
        try:
            c = int(cantidad if cantidad is not None else 0)
        except (TypeError, ValueError):
            raise ErrorMision(f'{donde}: la cantidad de {fruta} debe ser un número entero')
        if c < 0:
            raise ErrorMision(f'{donde}: la cantidad de {fruta} no puede ser negativa')
        minimos[fruta] = c
    return minimos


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
        esperadas = wp.get('frutas_esperadas') or []
        punto['nombre'] = nombre
        punto['frutas_esperadas'] = sorted(esperadas)        # lista o claves del diccionario
        punto['minimos'] = _minimos(esperadas, f'waypoint {nombre}')
        ruta.append(punto)

    zonas = {fruta: _punto(p, f'zona de {fruta}')
             for fruta, p in (datos.get('zonas') or {}).items()}

    simuladas = []
    for i, s in enumerate(datos.get('frutas_simuladas') or []):
        if 'fruta' not in s:
            raise ErrorMision(f'frutas_simuladas[{i}] no tiene campo "fruta"')
        simuladas.append({'fruta': s['fruta'], 'x': float(s['x']), 'y': float(s['y']),
                          'cantidad': int(s.get('cantidad', 1))})

    return {
        'vueltas': int(datos.get('vueltas', 1)),
        'reponer': bool(datos.get('reponer', True)),
        'ruta': ruta,
        'zonas': zonas,
        'frutas_simuladas': simuladas,
    }


def frutas_sin_zona(mision: dict) -> set:
    """Frutas que se esperan en algún waypoint pero no tienen zona: si aparecen
    fuera de sitio el robot no sabrá a dónde llevarlas, y si faltan no sabrá de
    dónde reponerlas. Sirve para avisar al arrancar."""
    esperadas = {f for wp in mision['ruta'] for f in wp['frutas_esperadas']}
    return esperadas - set(mision['zonas'])


# --------------------------------------------------------------------------
# Geometría (para el detector simulado)
# --------------------------------------------------------------------------
def normalizar_angulo(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def conteo_visible(x, y, yaw, frutas, distancia_max, campo_vision) -> dict:
    """Frutas (con su cantidad) dentro de un 'cono' delante del robot.
    campo_vision en radianes (ángulo total)."""
    conteo = {}
    for f in frutas:
        dx, dy = f['x'] - x, f['y'] - y
        if math.hypot(dx, dy) > distancia_max:
            continue
        if abs(normalizar_angulo(math.atan2(dy, dx) - yaw)) <= campo_vision / 2:
            conteo[f['fruta']] = conteo.get(f['fruta'], 0) + f.get('cantidad', 1)
    return conteo


def frutas_visibles(x, y, yaw, frutas, distancia_max, campo_vision) -> set:
    """Como conteo_visible() pero solo los nombres."""
    return set(conteo_visible(x, y, yaw, frutas, distancia_max, campo_vision))


# --------------------------------------------------------------------------
# Incidencias (frutas mal colocadas)
# --------------------------------------------------------------------------
CAMPOS_INFORME = ['hora', 'waypoint', 'fruta', 'esperadas', 'zona_x', 'zona_y', 'estado', 'foto']

ESTADOS_INCIDENCIA = {
    'detectada': 'detectada',
    'llevada_a_zona': 'llevada a su zona',
    'zona_inalcanzable': 'NO se pudo llegar a su zona',
    'sin_zona': 'sin zona definida en la misión',
}


def nueva_incidencia(waypoint: dict, fruta: str, zona) -> dict:
    return {
        'hora': ahora(),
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


# --------------------------------------------------------------------------
# Reposición
# --------------------------------------------------------------------------
def calcular_faltas(mision: dict, conteos: dict) -> list:
    """Lista de (waypoint, fruta, cuántas faltan), en el orden de la ruta.

    conteos: {nombre_waypoint: {fruta: vistas}}. Los waypoints que no aparecen en
    'conteos' (no revisados, p.ej. inalcanzables) se ignoran: no sabemos qué hay."""
    faltas = []
    for wp in mision['ruta']:
        if wp['nombre'] not in conteos:
            continue
        vistas = conteos[wp['nombre']]
        for fruta, minimo in sorted(wp['minimos'].items()):
            falta = minimo - vistas.get(fruta, 0)
            if falta > 0:
                faltas.append((wp, fruta, falta))
    return faltas


def plan_reposicion(mision: dict, conteos: dict):
    """Convierte las faltas en una lista de pasos de navegación.

    Se agrupa por fruta: UN viaje al almacén de cada fruta (su 'zona') para recoger
    todo lo que hace falta, y luego se entrega en cada cesta, en el orden de la ruta.
    Devuelve (pasos, sin_almacen) donde sin_almacen son las faltas de frutas que no
    tienen zona/almacén en la misión y por tanto no se pueden reponer.

    Cada paso: {'tipo': 'recoger'|'entregar', 'fruta', 'cantidad', 'punto', 'cesta'}
    """
    por_fruta = {}
    for wp, fruta, falta in calcular_faltas(mision, conteos):
        por_fruta.setdefault(fruta, []).append((wp, falta))

    pasos, sin_almacen = [], []
    for fruta in sorted(por_fruta):
        entregas = por_fruta[fruta]
        almacen = mision['zonas'].get(fruta)
        if almacen is None:
            sin_almacen += [(wp['nombre'], fruta, n) for wp, n in entregas]
            continue
        pasos.append({'tipo': 'recoger', 'fruta': fruta, 'cesta': None,
                      'cantidad': sum(n for _, n in entregas),
                      'punto': dict(almacen, nombre=f'almacén de {fruta}')})
        for wp, n in entregas:
            pasos.append({'tipo': 'entregar', 'fruta': fruta, 'cesta': wp['nombre'],
                          'cantidad': n,
                          'punto': {'x': wp['x'], 'y': wp['y'], 'yaw': wp['yaw'],
                                    'nombre': wp['nombre']}})
    return pasos, sin_almacen


def describir_paso(paso: dict) -> str:
    if paso['tipo'] == 'recoger':
        return f'recoger {paso["cantidad"]} {paso["fruta"]} en el {paso["punto"]["nombre"]}'
    return f'entregar {paso["cantidad"]} {paso["fruta"]} en {paso["cesta"]}'


class PlanReposicion:
    """Cola de pasos de la reposición simulada. La FSM y el BT la recorren igual:

        preparar()  -> una sola vez, al terminar el PRIMER barrido
        siguiente() -> paso a ejecutar (o None si no quedan)
        terminar(ok)-> apunta el resultado en el inventario; si no se pudo llegar a un
                       almacén, se cancelan las entregas de esa fruta (no se lleva nada)
    """

    def __init__(self, mision: dict, inventario):
        self.mision = mision
        self.inv = inventario
        self.pasos = []
        self.actual = None
        self.preparado = False

    def preparar(self) -> int:
        """Calcula el plan a partir del inventario. Devuelve el nº de pasos.
        Solo la primera vez: en vueltas posteriores devuelve 0."""
        if self.preparado or not self.mision.get('reponer', True):
            return 0
        self.preparado = True
        self.pasos, sin_almacen = plan_reposicion(self.mision, self.inv.conteos())
        self.inv.registrar_plan(self.pasos, sin_almacen)
        return len(self.pasos)

    def siguiente(self):
        self.actual = self.pasos.pop(0) if self.pasos else None
        if self.actual is not None:
            self.inv.set_fase(f'reposición simulada: {describir_paso(self.actual)}')
        return self.actual

    def terminar(self, ok: bool):
        paso = self.actual
        if paso is None:
            return
        self.inv.registrar_paso(paso, ok)
        if not ok and paso['tipo'] == 'recoger':
            cancelados = [p for p in self.pasos
                          if p['tipo'] == 'entregar' and p['fruta'] == paso['fruta']]
            self.pasos = [p for p in self.pasos if p not in cancelados]
            for p in cancelados:
                self.inv.registrar_paso(p, False, motivo='no se recogió en el almacén')
        self.actual = None


# --------------------------------------------------------------------------
# Inventario en tiempo real
# --------------------------------------------------------------------------
class Inventario:
    """Estado de las cestas + incidencias + reposición. Cada cambio reescribe el .txt.

    Para verlo mientras el robot trabaja:   watch -n 1 cat ~/patrulla_frutas/inventario.txt

    El fichero se escribe en uno temporal y luego se renombra (os.replace), así quien
    lo esté leyendo nunca ve un fichero a medio escribir.
    """

    def __init__(self, mision: dict, fichero: str = None):
        self.mision = mision
        self.fichero = os.path.expanduser(fichero) if fichero else None
        self.esperadas = {wp['nombre']: wp for wp in mision['ruta']}
        self.cestas = {wp['nombre']: {'estado': 'pendiente', 'hora': '', 'vistas': {},
                                      'repuestas': {}}
                       for wp in mision['ruta']}
        self.incidencias = []
        self.reposicion = []           # (hora, texto)
        self.plan_texto = []           # faltas detectadas al preparar la reposición
        self.vuelta = 0
        self.fase = 'arrancando'
        self.inicio = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        if self.fichero:
            os.makedirs(os.path.dirname(self.fichero) or '.', exist_ok=True)
        self.escribir()

    # ---- Eventos (los llaman los coordinadores) ----
    def nueva_vuelta(self):
        self.vuelta += 1
        self.set_fase(f'barrido, vuelta {self.vuelta}')

    def set_fase(self, texto: str):
        self.fase = texto
        self.escribir()

    def empezar_visita(self, cesta: str):
        c = self.cestas[cesta]
        c['estado'], c['vistas'] = 'revisando', {}
        self.set_fase(f'barrido, vuelta {max(self.vuelta, 1)}: revisando {cesta}')

    def registrar_observacion(self, cesta: str, conteo: dict):
        """Se puede llamar varias veces en la misma visita (p.ej. antes y después de ir a
        una zona): se combina con max_conteo()."""
        c = self.cestas[cesta]
        c['vistas'] = max_conteo(c['vistas'], conteo)
        c['estado'], c['hora'] = 'revisada', ahora()
        self.escribir()

    def marcar_inalcanzable(self, cesta: str):
        c = self.cestas[cesta]
        c['estado'], c['hora'] = 'inalcanzable', ahora()
        self.escribir()

    def nueva_incidencia(self, waypoint: dict, fruta: str, zona):
        self.incidencias.append(nueva_incidencia(waypoint, fruta, zona))
        self.escribir()

    def actualizar_incidencia(self, campo: str, valor):
        if self.incidencias:
            self.incidencias[-1][campo] = valor
            self.escribir()

    def registrar_plan(self, pasos, sin_almacen):
        self.plan_texto = [describir_paso(p) for p in pasos]
        self.plan_texto += [f'{cesta}: faltan {n} {fruta} pero no hay almacén de {fruta}'
                            for cesta, fruta, n in sin_almacen]
        self.set_fase(f'reposición simulada: {len(pasos)} pasos' if pasos
                      else 'reposición: no hace falta reponer nada')

    def registrar_paso(self, paso: dict, ok: bool, motivo: str = ''):
        if paso['tipo'] == 'recoger':
            texto = (f'recogidas {paso["cantidad"]} {paso["fruta"]} en el {paso["punto"]["nombre"]}'
                     if ok else f'NO se pudo llegar al {paso["punto"]["nombre"]}: '
                                f'se cancelan sus entregas')
        elif ok:
            rep = self.cestas[paso['cesta']]['repuestas']
            rep[paso['fruta']] = rep.get(paso['fruta'], 0) + paso['cantidad']
            texto = f'repuestas {paso["cantidad"]} {paso["fruta"]} en {paso["cesta"]}'
        else:
            texto = (f'NO repuestas {paso["cantidad"]} {paso["fruta"]} en {paso["cesta"]}: '
                     f'{motivo or "no se pudo llegar a la cesta"}')
        self.reposicion.append((ahora(), texto))
        self.escribir()

    # ---- Consultas ----
    def conteos(self) -> dict:
        """{cesta: {fruta: vistas}} solo de las cestas revisadas."""
        return {n: dict(c['vistas']) for n, c in self.cestas.items() if c['estado'] == 'revisada'}

    def filas(self, cesta: str):
        """(fruta, vistas, repuestas, mínimo, estado) de una cesta."""
        wp, c = self.esperadas[cesta], self.cestas[cesta]
        esperadas, minimos = set(wp['frutas_esperadas']), wp['minimos']
        filas = []
        for fruta in sorted(esperadas | set(c['vistas'])):
            vistas = c['vistas'].get(fruta, 0)
            rep = c['repuestas'].get(fruta, 0)
            minimo = minimos.get(fruta)
            if fruta not in esperadas:
                estado = 'MAL COLOCADA'
            elif minimo is None or vistas >= minimo:
                estado = 'OK'
            elif vistas + rep >= minimo:
                estado = 'OK (repuesta)'
            else:
                estado = f'FALTAN {minimo - vistas - rep}'
            filas.append((fruta, vistas, rep, minimo, estado))
        return filas

    # ---- Salida ----
    def texto(self) -> str:
        L = []
        L.append('INVENTARIO DE FRUTAS')
        L.append(f'Inicio: {self.inicio}    Actualizado: '
                 f'{datetime.now().strftime("%Y-%m-%d %H:%M:%S")}')
        L.append(f'Estado: {self.fase}')
        L.append('=' * 72)

        totales = {}
        for nombre, c in self.cestas.items():
            cabecera = f'[{nombre}]  {c["estado"]}'
            if c['hora']:
                cabecera += f' ({c["hora"]})'
            L.append('')
            L.append(cabecera)
            if c['estado'] in ('pendiente', 'inalcanzable'):
                esp = self.esperadas[nombre]
                txt = ', '.join(f'{f} x{esp["minimos"][f]}' if f in esp['minimos'] else f
                                for f in esp['frutas_esperadas']) or '(nada)'
                L.append(f'  esperadas: {txt}')
                continue
            L.append(f'  {"fruta":<12}{"vistas":>7}{"repuestas":>11}{"total":>7}'
                     f'{"mínimo":>8}   estado')
            for fruta, vistas, rep, minimo, estado in self.filas(nombre):
                L.append(f'  {fruta:<12}{vistas:>7}{rep or "-":>11}{vistas + rep:>7}'
                         f'{"-" if minimo is None else minimo:>8}   {estado}')
                totales[fruta] = totales.get(fruta, 0) + vistas + rep

        L.append('')
        L.append('-' * 72)
        L.append('TOTAL POR FRUTA (cestas revisadas, vistas + repuestas)')
        L.append('  ' + ('   '.join(f'{f}: {n}' for f, n in sorted(totales.items()))
                         or '(todavía nada)'))

        L.append('')
        L.append(f'FRUTAS MAL COLOCADAS ({len(self.incidencias)})')
        if not self.incidencias:
            L.append('  ninguna')
        for i in self.incidencias:
            linea = (f'  {i["hora"]}  {i["fruta"]} en {i["waypoint"]} '
                     f'(esperadas: {i["esperadas"] or "-"}) -> '
                     f'{ESTADOS_INCIDENCIA.get(i["estado"], i["estado"])}')
            if i['foto']:
                linea += f'\n            foto: {i["foto"]}'
            L.append(linea)

        L.append('')
        L.append('FALTAN (según los mínimos de la misión)')
        faltan = [(n, f, est) for n in self.cestas for f, _, _, _, est in self.filas(n)
                  if self.cestas[n]['estado'] == 'revisada' and est.startswith('FALTAN')]
        if not faltan:
            L.append('  nada' if self.conteos() else '  (todavía no se ha revisado ninguna cesta)')
        for cesta, fruta, est in faltan:
            L.append(f'  {cesta}: {est.lower()} {fruta}')

        L.append('')
        L.append('REPOSICIÓN (simulada: el robot no tiene brazo)')
        if not self.plan_texto and not self.reposicion:
            L.append('  se planifica al terminar el primer barrido')
        if self.plan_texto:
            L.append('  Plan:')
            L += [f'    {i + 1}. {p}' for i, p in enumerate(self.plan_texto)]
        if self.reposicion:
            L.append('  Hecho:')
            L += [f'    {h}  {t}' for h, t in self.reposicion]
        return '\n'.join(L) + '\n'

    def escribir(self):
        if not self.fichero:
            return
        tmp = self.fichero + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(self.texto())
        os.replace(tmp, self.fichero)

    def guardar_copia(self) -> str:
        """Copia con fecha al terminar, para que la siguiente ejecución no la machaque."""
        if not self.fichero:
            return ''
        base, ext = os.path.splitext(self.fichero)
        ruta = f'{base}_{datetime.now().strftime("%Y%m%d_%H%M%S")}{ext or ".txt"}'
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write(self.texto())
        return ruta

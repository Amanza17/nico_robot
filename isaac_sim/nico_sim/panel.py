"""Window to launch, drive and debug Nico. Start it with ./panel.sh; it opens nothing by itself."""
import json
import math
from pathlib import Path
import shlex
import signal
import sys
import time

import psutil
from PyQt5.QtCore import QPointF, QProcess, QProcessEnvironment, QRectF, Qt, QTimer, QUrl
from PyQt5.QtGui import QColor, QDesktopServices, QFont, QImage, QKeySequence, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit,
    QMainWindow, QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QShortcut, QSplitter, QTableWidget,
    QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget)
from yaml import safe_load as load_yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = ROOT/'ros2_ws/src/robot_nico'
SOURCE = ('source /opt/ros/jazzy/setup.bash; '
          f'source "{ROOT}/ros2_ws/install/setup.bash"; ')
SCENES = [
    ('voz', 'Voz · hablar, JSON de los modos y respuesta'),
    ('interior', 'Ligero · Casa 2D'),
    ('cruce', 'Ligero · Cruce 2D: tú mandas en la calle'),
    ('exterior', 'Ligero · Exterior: ruta real'),
    ('mision', 'Ligero · Exterior: ruta fija con cruce'),
    ('casa', 'Isaac Sim · Casa'),
    ('semaforo', 'Isaac Sim · Semáforo que parpadea'),
    ('cede', 'Isaac Sim · Un coche cede el paso'),
    ('calle', 'Isaac Sim · Calle real (Cesium)'),
]
LIGHT = ('voz', 'interior', 'cruce', 'mision', 'exterior')
OUTDOOR = ('mision', 'exterior')
ISAAC_MEMORY = 8.0
BENCH = f'cd "{PACKAGE}/tests"; unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=70; '
TESTS = [
    ('Pruebas unitarias (todas)', f'cd "{PACKAGE}/tests"; r=0; for t in test_*.py; do echo "== $t"; '
                                  'python3 "$t" 2>&1 | tail -4; [ ${PIPESTATUS[0]} = 0 ] || r=1; done; exit $r'),
    *((f'Bucle cerrado: {text}', BENCH+f'KEEP_LOGS= python3 check_closed_loop.py {name}') for name, text in (
        ('estop', 'parada de emergencia'), ('guided', 'pseudo-guiado'), ('sudden', 'obstáculo repentino'),
        ('turn', 'destino a la espalda'), ('crossing', 'cruce sin árbol'), ('crosswalk', 'cruce con el árbol'), ('search', 'búsqueda de objetos'))),
    ('Anillo al arrancar el simulador', BENCH+'python3 check_ring_start.py'),
    ('Misión exterior con paso de cebra', BENCH+'python3 check_outdoor_mission.py crossing'),
    ('Reinicio de Nav2', BENCH+'python3 check_nav2_restart.py'),
    ('Monte Carlo de cruces (400)', f'cd "{PACKAGE}/tests"; python3 montecarlo_crossing.py 400'),
]
COMMANDS = [
    ('Panel', f'{HERE}/panel.sh'),
    ('Terminal, casa 2D', f'{HERE}/probar.sh interior'),
    ('Terminal, cruce 2D', f'{HERE}/probar.sh cruce'),
    ('Terminal, solo voz', f'{HERE}/probar.sh voz'),
    ('Terminal, exterior con ruta real', f'{HERE}/probar.sh exterior --salida "40.298871, -3.837774"'),
    ('Terminal, Isaac con anillo y voz', f'{HERE}/probar.sh casa --anillo --voz --ventana'),
    ('Terminal, calle real con Cesium', f'{HERE}/probar.sh calle'),
    ('Ver el estado de Nico', 'ros2 topic echo /nico/motion/state'),
    ('Ver por qué espera en un cruce', 'ros2 topic echo /nico/crossing/status'),
    ('Ver el anillo', 'ros2 topic echo /nico/ring/joy'),
    ('Velocidad que recibe el robot', 'ros2 topic echo /cmd_vel'),
    ('Robot real: opciones (lee antes docs/real_robot.md)', 'ros2 launch robot_nico go2_real.launch.py --show-args'),
]
REASONS = dict(no_command='sin orden de avanzar', crossing_waiting='esperando en el cruce',
               crossing_blind='sin imagen de la cámara: no avanza')
STOPS = dict(user='botón', ring_lost='anillo sin señal')
ACTIVE = ('inspect', 'waiting', 'ready', 'crossing')
PHASES = dict(clear='sin cruce', leaving='sin cruce', blind='sin cámara', inspect='mirando a los lados',
              waiting='esperando', ready='ofrece cruzar: pulsa A', crossing='cruzando')
LIGHTS = dict(none='no hay', unknown='no se distingue', red='rojo', green='verde', conflict='contradictorio')
STYLE = '''
* { font-size: 13px; }
QMainWindow, QWidget { background: #f5f6f8; color: #1c2430; }
QGroupBox { border: 1px solid #d5dae1; border-radius: 6px; margin-top: 9px; padding: 8px 6px 6px; background: #ffffff; }
QGroupBox::title { subcontrol-origin: margin; left: 9px; padding: 0 3px; font-weight: 600; }
QGroupBox QLabel, QGroupBox QCheckBox { background: transparent; }
QPushButton { background: #ffffff; border: 1px solid #b9c1cc; border-radius: 5px; padding: 6px 10px; }
QPushButton:hover { background: #eaf2fe; } QPushButton:pressed { background: #cfe1fd; }
QPushButton:focus { border: 2px solid #257de0; padding: 5px 9px; }
QPushButton:disabled { color: #9aa3af; background: #f0f1f3; }
QPushButton#start { background: #1d6cc7; color: white; font-weight: 600; } QPushButton#start:disabled { background: #a9c4e4; }
QPushButton#stop { background: #c62f2f; color: white; font-weight: 700; padding: 12px; } QPushButton#stop:disabled { background: #e2b4b4; }
QCheckBox::indicator { width: 14px; height: 14px; border: 1px solid #7b8794; border-radius: 3px; background: #ffffff; }
QCheckBox::indicator:checked { background: #1d6cc7; border: 3px solid #cfe1fd; }
QCheckBox::indicator:disabled { background: #e4e7ec; border-color: #c3c9d1; }
QCheckBox:disabled { color: #9aa3af; }
QPlainTextEdit, QLineEdit, QComboBox, QTableWidget { background: #ffffff; border: 1px solid #cdd3db; border-radius: 4px; padding: 3px; }
'''


def bash(command):
    return ['-c', SOURCE+command]


class Map(QWidget):
    """Left click: go there. Right click: put an obstacle (light simulator only)."""

    def __init__(self, order):
        super().__init__()
        self.order, self.image, self.light = order, None, False
        self.state, self.trail, self.street, self.follow = {}, [], None, False
        self.setMinimumSize(420, 380)
        self.clear()

    def clear(self):
        self.state, self.trail, self.image, self.points, self.tiles = {}, [], None, [], {}
        self.origin, self.size = (-2.0, -7.0), (14.0, 14.0)
        self.update()

    def show_route(self, data):
        self.points = data['points']
        for path in data['maps']:
            if path not in self.tiles and Path(path).exists():
                self.tiles[path] = self.read(path, data['shift'])
        self.update()

    def look_at(self):
        """The whole route, or 30 m around Nico."""
        if not self.points or not self.state:
            return
        x, y = self.state['pose'][:2]
        if self.follow:
            self.origin, self.size = (x-15, y-15), (30.0, 30.0)
            return
        xs, ys = zip(*self.points, (x, y))
        self.origin = (min(xs)-10, min(ys)-10)
        self.size = (max(xs)-min(xs)+20, max(ys)-min(ys)+20)

    @staticmethod
    def read(yaml, shift=(0.0, 0.0)):
        fields = load_yaml(Path(yaml).read_text())
        name = fields['image']
        image = QImage(str(Path(yaml).parent/name))
        resolution = float(fields['resolution'])
        x, y = fields['origin'][:2]
        return image, (x-shift[0], y-shift[1]), (image.width()*resolution, image.height()*resolution)

    def load(self, yaml):
        self.image, self.origin, self.size = self.read(yaml)
        self.update()

    def show_state(self, state):
        self.state = state
        point = tuple(state['pose'][:2])
        if self.trail and math.dist(self.trail[-1], point) > 1.0:
            self.trail = []  # moved by hand to the beginning
        if not self.trail or math.dist(self.trail[-1], point) > 0.05:
            self.trail = (self.trail+[point])[-3000:]
        self.update()

    def scale(self):
        return min(self.width()/self.size[0], self.height()/self.size[1])

    def corner(self):
        s = self.scale()
        return (self.width()-s*self.size[0])/2, (self.height()+s*self.size[1])/2

    def pixel(self, x, y):
        s, (left, bottom) = self.scale(), self.corner()
        return QPointF(left+s*(x-self.origin[0]), bottom-s*(y-self.origin[1]))

    def mousePressEvent(self, event):
        if not self.state:
            return
        s, (left, bottom) = self.scale(), self.corner()
        x, y = self.origin[0]+(event.x()-left)/s, self.origin[1]+(bottom-event.y())/s
        if event.button() == Qt.LeftButton:
            self.order(f'ir {x:.2f} {y:.2f}')
        elif event.button() == Qt.RightButton and self.light:
            self.order(f'obstaculo {x:.2f} {y:.2f}')

    def paint_road(self, p, x, y, yaw, near, width):
        c, n = math.cos(yaw), math.sin(yaw)

        def band(a, b, half, colour):
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(colour))
            p.drawPolygon(QPolygonF([self.pixel(x+u*c-v*n, y+u*n+v*c) for u, v in ((a, -half), (b, -half), (b, half), (a, half))]))
        band(near, near+width, 8.0, '#9aa3af')
        for k in range(int(width)):
            band(near+k+0.25, near+k+0.75, 1.5, 'white')

    def paintEvent(self, _):
        self.look_at()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#e4e7ec'))
        s = self.scale()
        area = QRectF(self.pixel(self.origin[0], self.origin[1]+self.size[1]),
                      self.pixel(self.origin[0]+self.size[0], self.origin[1]))
        p.fillRect(area, QColor('white'))
        if self.points:
            for image, origin, size in self.tiles.values():
                p.drawImage(QRectF(self.pixel(origin[0], origin[1]+size[1]), self.pixel(origin[0]+size[0], origin[1])), image)
        elif self.image:
            p.drawImage(area, self.image)
        if self.state.get('road') and not self.street:
            self.paint_road(p, *self.state['road'])
        if self.street and self.state:
            near, far = self.street
            p.fillRect(QRectF(self.pixel(near, self.origin[1]+self.size[1]), self.pixel(far, self.origin[1])),
                       QColor('#9aa3af'))
            x = near+0.25
            while x < far:
                p.fillRect(QRectF(self.pixel(x, 1.5), self.pixel(x+0.5, -1.5)), QColor('white'))
                x += 1.0
        if not self.state:
            p.setPen(QColor('#4b5563'))
            p.drawText(self.rect(), Qt.AlignCenter, 'Elige una escena y pulsa «Lanzar»')
            return
        state = self.state
        if self.points:
            p.setPen(QPen(QColor('#6b3fa0'), 3))
            p.drawPolyline(QPolygonF([self.pixel(*q) for q in self.points]))
            p.setBrush(QColor('#6b3fa0'))
            p.drawEllipse(self.pixel(*self.points[-1]), 7, 7)
        p.setPen(QPen(QColor('#f47230'), 3))
        for x, y in state['scan']:
            p.drawPoint(self.pixel(x, y))
        for points, colour, style in ((self.trail, '#8fb8ec', Qt.SolidLine), (state['route'], '#00915f', Qt.DashLine)):
            p.setPen(QPen(QColor(colour), 2, style))
            p.drawPolyline(QPolygonF([self.pixel(*q) for q in points]))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#7a4a21'))
        for x, y in state.get('obstacles', []):
            p.drawEllipse(self.pixel(x, y), max(4, 0.15*s), max(4, 0.15*s))
        if state.get('target'):
            x, y = state['target']
            p.setBrush(QColor('#00b894'))
            p.drawRect(QRectF(self.pixel(x-0.25, y+0.25), self.pixel(x+0.25, y-0.25)))
            p.setPen(QColor('#1c2430'))
            p.drawText(self.pixel(x+0.35, y-0.1), 'silla')
            p.setPen(Qt.NoPen)
        if state.get('car') and (abs(state['car'][1]) < 7 or self.points):
            x, y = state['car']
            p.setBrush(QColor('#c62f2f'))
            p.drawRoundedRect(QRectF(self.pixel(x-0.9, y+1), self.pixel(x+0.9, y-1)) if state.get('road', [0])[0] else QRectF(self.pixel(x-0.9, y), self.pixel(x+0.9, y-4)), 5, 5)
        x, y, yaw, _ = state['pose']
        c, n = math.cos(yaw), math.sin(yaw)
        p.setBrush(QColor('#c62f2f' if state['motion'].get('estop') else '#257de0'))
        p.setPen(QPen(QColor('white'), 1.5))
        k = max(1.0, 14/s/0.35)
        p.drawPolygon(QPolygonF([self.pixel(x+k*(a*c-b*n), y+k*(a*n+b*c)) for a, b in (
            (0.4, 0), (0.15, 0.17), (-0.35, 0.17), (-0.35, -0.17), (0.15, -0.17))]))


class Panel(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Nico · lanzar y depurar')
        self.setStyleSheet(STYLE)
        self.process, self.test, self.folder, self.ready, self.buffer = None, None, None, False, b''
        self.closing, self.picture_time = False, 0
        self.stt = self.mode_ms = None
        self.map = Map(self.order)
        left, right = QWidget(), QTabWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(8, 8, 4, 8)
        self.state = self.state_box()
        for part in (self.launch_box(), self.control_box(), self.scene_box(), self.state):
            column.addWidget(part)
        column.addStretch()
        scroll = QScrollArea()  # small screens
        scroll.setWidget(left)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(424)
        self.voice = self.text_box()
        middle = QSplitter(Qt.Vertical)
        holder = QWidget()
        box = QVBoxLayout(holder)
        box.setContentsMargins(0, 0, 0, 0)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        box.addWidget(self.map, 1)
        self.comparisons = QLabel()
        self.comparisons.setStyleSheet('background: #ffffff; padding: 4px;')
        self.comparisons.hide()
        box.addWidget(self.hint)
        box.addWidget(self.comparisons)
        middle.addWidget(holder)
        middle.addWidget(self.voice)
        middle.setSizes([540, 200])
        right.addTab(middle, 'Prueba')
        self.voice_tab = self.voice_page()
        right.addTab(self.voice_tab, 'Voz')
        right.addTab(self.log_tab(), 'Registros')
        self.camera = QLabel('La cámara solo se ve con Isaac Sim.')
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(320, 180)
        right.addTab(self.camera, 'Cámara')
        right.addTab(self.test_tab(), 'Pruebas')
        right.addTab(self.command_tab(), 'Comandos')
        self.tabs = right
        body = QWidget()
        row = QHBoxLayout(body)
        row.setContentsMargins(0, 0, 8, 8)
        row.addWidget(scroll)
        row.addWidget(right, 1)
        self.setCentralWidget(body)
        self.resize(1180, 800)
        QShortcut(QKeySequence('Escape'), self, lambda: self.order('p'))
        timer = QTimer(self)
        timer.timeout.connect(self.tick)
        timer.start(500)
        self.scene_changed()
        self.enable()
        self.tick()

    # --- pieces -------------------------------------------------------------------------
    @staticmethod
    def text_box():
        text = QPlainTextEdit()
        text.setReadOnly(True)
        text.setMaximumBlockCount(3000)
        text.setFont(QFont('monospace'))
        return text

    @staticmethod
    def button(text, action, name='', tip=''):
        b = QPushButton(text)
        b.clicked.connect(lambda: action())
        b.setObjectName(name)
        b.setToolTip(tip)
        return b

    def launch_box(self):
        box = QGroupBox('Lanzar')
        grid = QGridLayout(box)
        self.scene = QComboBox()
        for key, text in SCENES:
            self.scene.addItem(text, key)
        self.scene.currentIndexChanged.connect(self.scene_changed)
        self.ring = QCheckBox('Anillo real')
        self.speech = QCheckBox('Voz')
        self.window = QCheckBox('Ver ventana de Isaac')
        for option in (self.ring, self.speech, self.window):
            option.toggled.connect(self.scene_changed)
        self.start_button = self.button('Lanzar', self.start, 'start')
        self.end_button = self.button('Cerrar prueba', self.end)
        self.memory = QLabel()
        self.memory.setWordWrap(True)
        grid.addWidget(self.scene, 0, 0, 1, 3)
        for i, option in enumerate((self.ring, self.speech, self.window)):
            grid.addWidget(option, 1, i)
        row = QHBoxLayout()
        row.addWidget(self.start_button, 2)
        row.addWidget(self.end_button, 1)
        grid.addLayout(row, 2, 0, 1, 3)
        grid.addWidget(self.memory, 3, 0, 1, 3)
        self.place_box = QWidget()
        form = QGridLayout(self.place_box)
        form.setContentsMargins(0, 0, 0, 0)
        self.start_place = QLineEdit('40.298871, -3.837774')
        self.start_place.setToolTip('«latitud, longitud» o una dirección de la Comunidad de Madrid')
        self.city = QLineEdit('Fuenlabrada')
        self.city.setToolTip('Donde se busca lo que no está a menos de 1,5 km de la salida')
        for i, (name, field) in enumerate((('Salida', self.start_place), ('Ciudad', self.city))):
            form.addWidget(QLabel(name), i, 0)
            form.addWidget(field, i, 1)
            field.textChanged.connect(self.scene_changed)
        grid.addWidget(self.place_box, 4, 0, 1, 3)
        return box

    def control_box(self):
        self.controls = box = QGroupBox('Mandar (como el anillo)')
        grid = QGridLayout(box)
        grid.addWidget(self.button('PARAR  (Esc)', lambda: self.order('p'), 'stop'), 0, 0, 1, 4)
        for i, (text, key, tip) in enumerate((('A · Seguir', 'a', 'Confirma un cruce o reanuda tras parar'),
                                              ('B · Guiado', 'b', 'Entra y sale del modo pseudo-guiado'),
                                              ('C · Cancelar', 'c', 'Cancela el destino'),
                                              ('D · Estado', 'd', 'Nico dice qué está haciendo'))):
            grid.addWidget(self.button(text, lambda key=key: self.order(key), tip=tip), 1, i)
        self.arrows = QWidget()
        cross = QGridLayout(self.arrows)
        cross.setContentsMargins(0, 0, 0, 0)
        for text, name, r, c in (('▲ Adelante', 'adelante', 0, 1), ('◀ Izquierda', 'izquierda', 1, 0),
                                 ('▼ Atrás', 'atras', 1, 1), ('Derecha ▶', 'derecha', 1, 2)):
            b = QPushButton(text)
            b.setToolTip('Mantén pulsado para andar, en modo guiado')
            b.pressed.connect(lambda name=name: self.order(f'{name} 60'))
            b.released.connect(lambda: self.order('soltar'))
            cross.addWidget(b, r, c)
        grid.addWidget(self.arrows, 2, 0, 1, 4)
        return box

    def scene_box(self):
        self.extras = QWidget()
        column = QVBoxLayout(self.extras)
        column.setContentsMargins(0, 0, 0, 0)
        self.search_box = QGroupBox('Buscar un objeto')
        row = QHBoxLayout(self.search_box)
        self.target = QLineEdit('silla')
        search = lambda: self.target.text().strip() and self.order('busca '+self.target.text().strip())  # noqa: E731
        self.target.returnPressed.connect(search)
        row.addWidget(self.target)
        row.addWidget(self.button('Buscar', search))
        self.talk_box = QGroupBox('Hablar con Nico (escrito)')
        column_box = QVBoxLayout(self.talk_box)
        row = QHBoxLayout()
        self.phrase = QLineEdit('Llévame a la farmacia')
        self.phrase.returnPressed.connect(self.say)
        row.addWidget(self.phrase)
        row.addWidget(self.button('Decir', self.say))
        column_box.addLayout(row)
        row = QHBoxLayout()
        for answer in ('Sí', 'No'):
            row.addWidget(self.button(answer, lambda answer=answer: self.order('di '+answer)))
        column_box.addLayout(row)
        row = QHBoxLayout()
        self.listen_button = self.button('Hablar por el micrófono', lambda: self.order('escucha'), 'start')
        self.repeat_button = self.button('Que lo lea', lambda: self.order('repite '+self.phrase.text().strip()),
                                         tip='Solo la voz de Nico: lee lo que hay escrito')
        row.addWidget(self.listen_button, 2)
        row.addWidget(self.repeat_button, 1)
        column_box.addLayout(row)
        self.talk_note = QLabel()
        self.talk_note.setWordWrap(True)
        column_box.addWidget(self.talk_note)
        self.follow = QCheckBox('Seguir a Nico (si no, se ve toda la ruta)')
        self.follow.toggled.connect(lambda on: (setattr(self.map, 'follow', on), self.map.update()))
        self.road_button = self.button('Poner un paso de cebra delante', lambda: self.order('cruce'))
        column_box.addWidget(self.road_button)
        column_box.addWidget(self.follow)
        self.street_box = QGroupBox('Calle')
        grid = QGridLayout(self.street_box)
        grid.addWidget(QLabel('Semáforo'), 0, 0)
        for i, (text, value) in enumerate((('Rojo', 'rojo'), ('Verde', 'verde'), ('Parpadea', 'parpadea'), ('No hay', 'ninguno'))):
            grid.addWidget(self.button(text, lambda value=value: self.order(f'semaforo {value}')), 0, i+1)
        grid.addWidget(QLabel('Coche'), 1, 0)
        for i, (text, value) in enumerate((('Pasa', 'pasa'), ('Cede', 'cede'), ('Quitar', 'ninguno'))):
            grid.addWidget(self.button(text, lambda value=value: self.order(f'coche {value}')), 1, i+1)
        self.cross_button = self.button('Ir al otro lado', lambda: self.order('ir 10.5 0'))
        grid.addWidget(self.cross_button, 2, 0, 1, 5)
        self.light_box = QWidget()
        row = QHBoxLayout(self.light_box)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(self.button('Volver al inicio', lambda: (self.order('c'), self.order('inicio'))))
        row.addWidget(self.button('Quitar obstáculos', lambda: self.order('limpiar')))
        self.city_box = QGroupBox('Calle real')
        box = QVBoxLayout(self.city_box)
        note = QLabel('Solo para pasear y mirar. Nico no ve ni esquiva nada: atraviesa coches y edificios. '
                      'La imagen está en «Cámara». Necesita internet.')
        note.setWordWrap(True)
        box.addWidget(note)
        box.addWidget(self.button('Caminar 15 m en línea recta', self.stroll))
        for part in (self.talk_box, self.search_box, self.street_box, self.city_box, self.light_box):
            column.addWidget(part)
        return self.extras

    def say(self):
        if self.phrase.text().strip():
            self.order('di '+self.phrase.text().strip())

    def stroll(self):
        if self.map.state:
            x, y, yaw, _ = self.map.state['pose']
            self.order(f'ir {x+15*math.cos(yaw):.1f} {y+15*math.sin(yaw):.1f}')

    def state_box(self):
        box = QGroupBox('Estado')
        grid = QGridLayout(box)
        grid.setColumnStretch(1, 1)
        self.values = {}
        for i, name in enumerate(('Situación', 'Modo', 'Velocidad', 'Posición', 'Anillo', 'Cruce', 'Procesos')):
            grid.addWidget(QLabel(name), i, 0, Qt.AlignTop)
            self.values[name] = value = QLabel('—')
            value.setWordWrap(True)
            grid.addWidget(value, i, 1)
        return box

    def voice_page(self):
        page = QWidget()
        column = QVBoxLayout(page)
        self.phase = QLabel('Elige la escena «Voz» y pulsa «Lanzar»')
        self.phase.setStyleSheet('font-size: 22px; font-weight: 600;')
        self.heard = QLabel('—')
        self.heard.setWordWrap(True)
        self.heard.setStyleSheet('font-size: 17px; background: white; padding: 8px;')
        self.answer = QLabel('—')
        self.answer.setWordWrap(True)
        self.answer.setStyleSheet('font-size: 17px; background: white; padding: 8px;')
        column.addWidget(self.phase)
        column.addWidget(QLabel('Lo que ha entendido el micrófono'))
        column.addWidget(self.heard)
        row = QHBoxLayout()
        self.json = {}
        for key, title in (('clasificador', 'Clasificador rápido'), ('qwen', 'qwen2.5:3b'), ('final', 'Decisión final')):
            side = QVBoxLayout()
            name = QLabel(title)
            name.setWordWrap(True)
            self.json[key] = name, title, self.text_box()
            side.addWidget(name)
            side.addWidget(self.json[key][2])
            row.addLayout(side)
        column.addLayout(row, 1)
        column.addWidget(QLabel('Lo que contesta Nico'))
        column.addWidget(self.answer)
        self.times = QLabel()
        column.addWidget(self.times)
        note = QLabel('Modos: guiado · pseudo_guiado · busqueda · deteccion · reconocimiento (describir) · reposo. '
                      '«desconocido» es que no era una orden.')
        note.setWordWrap(True)
        column.addWidget(note)
        return page

    def show_voice(self, data):
        if 'fase' in data:
            self.phase.setText(data['fase'])
        if 'texto' in data:
            self.heard.setText(data['texto'])
            self.stt = data.get('stt_ms')
        if 'detalles' in data:
            d = data['detalles']
            values = dict(clasificador=d.get('clasificador'), qwen=d.get('qwen'), final=dict(data['final'], pregunta=data['pregunta']))
            notes = dict(clasificador=f'{d.get("clasificador_ms")} ms', final=f'{data["modo_ms"]} ms',
                         qwen=f'{d.get("qwen_ms")} ms'+(', no hacía falta' if d.get('qwen_de_mas') else ''))
            for key, (name, title, box) in self.json.items():
                name.setText(f'{title} ({notes[key]})' if values[key] else title)
                box.setPlainText(json.dumps(values[key], ensure_ascii=False, indent=2) if values[key] else
                                 f'Respuesta a la pregunta: {d.get("respuesta", "—")}')
            self.answer.setText(data['respuesta'])
            self.mode_ms = data['modo_ms']
        if 'tts_ms' in data:
            parts = (('voz a texto (con lo que tardas en hablar)', self.stt), ('elegir modo', self.mode_ms), ('preparar la voz', data['tts_ms']))
            self.times.setText('Tiempos: '+' · '.join(f'{name} {ms/1000:.1f} s' for name, ms in parts if ms is not None))

    def log_tab(self):
        page = QWidget()
        column = QVBoxLayout(page)
        row = QHBoxLayout()
        self.log_name = QComboBox()
        self.only_errors = QCheckBox('Solo avisos y errores')
        self.log_name.currentIndexChanged.connect(self.show_log)
        self.only_errors.toggled.connect(self.show_log)
        row.addWidget(self.log_name, 1)
        row.addWidget(self.only_errors)
        row.addWidget(self.button('Abrir carpeta', self.open_folder))
        self.log = self.text_box()
        self.log.setLineWrapMode(QPlainTextEdit.NoWrap)
        column.addLayout(row)
        column.addWidget(self.log)
        return page

    def test_tab(self):
        page = QWidget()
        column = QVBoxLayout(page)
        row = QHBoxLayout()
        self.test_name = QComboBox()
        for name, command in TESTS:
            self.test_name.addItem(name, command)
        self.test_button = self.button('Ejecutar', self.run_test, 'start')
        self.test_end = self.button('Detener', self.end_test)
        self.test_end.setEnabled(False)
        row.addWidget(self.test_name, 1)
        row.addWidget(self.test_button)
        row.addWidget(self.test_end)
        self.test_log = self.text_box()
        column.addWidget(QLabel('Ninguna abre Isaac. Se ejecutan de una en una.'))
        column.addLayout(row)
        column.addWidget(self.test_log)
        return page

    def command_tab(self):
        page = QWidget()
        column = QVBoxLayout(page)
        note = QLabel('Para usarlos en un terminal. Los «ros2 topic» necesitan antes esta línea, '
                      'que entra en la misma red que la prueba:')
        note.setWordWrap(True)
        column.addWidget(note)
        rows = [('Preparar el terminal', SOURCE+'export ROS_DOMAIN_ID=69'), *COMMANDS]
        table = QTableWidget(len(rows), 3)
        table.setHorizontalHeaderLabels(['Para qué', 'Comando', ''])
        table.verticalHeader().hide()
        table.setEditTriggers(QTableWidget.NoEditTriggers)
        for i, (name, command) in enumerate(rows):
            for j, text in enumerate((name, command)):
                table.setItem(i, j, QTableWidgetItem(text))
                table.item(i, j).setToolTip(text)
            table.setCellWidget(i, 2, self.button('Copiar', lambda command=command: QApplication.clipboard().setText(command)))
            table.setRowHeight(i, 40)
        table.setColumnWidth(0, 270)
        table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        column.addWidget(table)
        self.current = QLineEdit()
        self.current.setReadOnly(True)
        row = QHBoxLayout()
        row.addWidget(QLabel('Lo que lanza el panel ahora:'))
        row.addWidget(self.current, 1)
        column.addLayout(row)
        return page

    # --- launching ----------------------------------------------------------------------
    def key(self):
        return self.scene.currentData()

    def arguments(self):
        light = self.key() in LIGHT
        return [self.key(), *(['--anillo'] if self.ring.isChecked() else []),
                *(['--voz'] if self.speech.isChecked() else []),
                *(['--salida', self.start_place.text().strip(), '--ciudad', self.city.text().strip()]
                  if self.key() == 'exterior' else []),
                *(['--ventana'] if self.window.isChecked() and not light else [])]

    def scene_changed(self, *_):
        key = self.key()
        light = key in LIGHT
        self.window.setEnabled(not light and not self.process)
        self.search_box.setVisible(key in ('interior', 'casa'))
        self.street_box.setVisible(key in ('cruce', *OUTDOOR))
        self.cross_button.setVisible(key == 'cruce')
        self.talk_box.setVisible(key in ('voz', *OUTDOOR))
        self.place_box.setVisible(key == 'exterior')
        for part in (self.listen_button, self.repeat_button):
            part.setVisible(key == 'voz')
        for part in (self.follow, self.road_button):
            part.setVisible(key == 'exterior')
        for part in (self.ring, self.speech):
            part.setVisible(key != 'voz')
        self.controls.setVisible(key != 'voz')
        self.state.setVisible(key != 'voz')
        self.talk_note.setText(dict(
            voz='Micrófono real. El audio se manda a Gemini para pasarlo a texto; lo demás es local.',
            mision='La ruta es siempre la misma: 12 m, con un paso de cebra, y 4 m a la izquierda.',
            exterior='Dirección, ruta y mapas reales. Sin cámara: solo ve los cruces que pongas tú.').get(key, ''))
        self.light_box.setVisible(light and key != 'voz')
        self.city_box.setVisible(key == 'calle')
        self.map.light = light
        self.map.street = dict(cruce=(3.0, 9.0), mision=(4.0, 9.0), semaforo=(5.0, 11.0), cede=(5.0, 11.0)).get(key)
        self.map.update()
        self.hint.setText(('' if key in OUTDOOR else 'Clic izquierdo: ir ahí.')+(' Clic derecho: poner un obstáculo.' if light else '')
                          + ('' if key == 'calle' else ' Naranja: LiDAR.')+' Verde: ruta. Azul: camino hecho.'+(' Morado: ruta completa. Fondo: edificios en negro, zona para andar en gris, sin datos en blanco.' if key == 'exterior' else ''))
        self.current.setText(shlex.join([str(HERE/'probar.sh'), *self.arguments()]))

    def enable(self):
        running = self.process is not None
        for w in (self.scene, self.ring, self.speech, self.place_box):
            w.setEnabled(not running)
        self.window.setEnabled(not running and self.key() not in LIGHT)
        self.start_button.setEnabled(not running and self.test is None)
        self.end_button.setEnabled(running and not self.closing)
        self.controls.setEnabled(self.ready)
        self.extras.setEnabled(self.ready)
        self.arrows.setEnabled(self.ready and not self.ring.isChecked())
        self.test_button.setEnabled(not running and self.test is None)
        self.start_button.setText('Lanzar' if not running else 'Cerrando…' if self.closing else 'En marcha' if self.ready else 'Arrancando…')

    def start(self):
        if self.process or self.test:
            return
        arguments = self.arguments()
        if self.key() not in LIGHT:
            free = psutil.virtual_memory().available/2**30
            text = 'Isaac Sim usa casi toda la memoria y la gráfica, y el ordenador puede ir muy lento.\n'
            text += f'Ahora hay {free:.1f} GB libres; hacen falta unos {ISAAC_MEMORY:.0f}.\n\n¿Lo abro?'
            if QMessageBox.question(self, 'Abrir Isaac Sim', text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) != QMessageBox.Yes:
                return
            if free < ISAAC_MEMORY:
                arguments.append('--forzar')  # the warning above already said it
        self.map.clear()
        self.voice.clear()
        self.log_name.clear()
        self.camera.setText('Esperando a la cámara…' if self.key() not in LIGHT else 'La cámara solo se ve con Isaac Sim.')
        self.folder, self.ready, self.closing, self.buffer, self.picture_time = None, False, False, b'', 0
        self.process = p = QProcess(self)
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(self.read)
        p.finished.connect(self.finished)
        p.start(str(HERE/'probar.sh'), [*arguments, '--panel'])
        self.enable()

    def end(self):
        if self.process and not self.closing:
            self.closing = True
            self.ready = False
            self.process.terminate()  # the engine closes everything it started
            self.enable()

    def finished(self, *_):
        self.read()
        self.process, self.ready, self.closing = None, False, False
        for value in self.values.values():
            value.setText('—')
        self.comparisons.hide()
        self.enable()

    def order(self, text):
        if self.process and self.ready:
            self.process.write((text+'\n').encode())

    def read(self):
        self.buffer += bytes(self.process.readAllStandardOutput())
        *lines, self.buffer = self.buffer.split(b'\n')
        for line in lines:
            text = line.decode(errors='replace')
            if text.startswith('@estado '):
                self.show_state(json.loads(text[8:]))
            elif text.startswith('@voz '):
                self.show_voice(json.loads(text[5:]))
            elif text.startswith('@ruta '):
                self.map.show_route(json.loads(text[6:]))
            elif text.startswith('@carpeta '):
                self.folder = Path(text[9:])
            elif text.startswith('@mapa '):
                self.map.load(text[6:])
            elif text == '@listo':
                self.ready = True
                self.voice.appendPlainText('Listo.')
                if self.key() == 'voz':
                    self.phase.setText('Listo')
                    self.tabs.setCurrentWidget(self.voice_tab)
                if self.key() == 'calle' and not self.window.isChecked():
                    self.tabs.setCurrentWidget(self.camera)
                self.enable()
            elif text.strip():
                self.voice.appendPlainText(f'{time.strftime("%H:%M:%S")}  {text.strip()}')

    def show_state(self, state):
        self.map.show_state(state)
        motion, crossing = state['motion'], state['crossing']
        limit = motion.get('limit', '')
        self.values['Situación'].setText(
            f'PARADO por emergencia ({STOPS.get(motion.get("stop_reason"), motion.get("stop_reason"))}). Pulsa A.' if motion.get('estop')
            else ('En misión' if state['mission'] else 'Sin destino')+(f' · {REASONS.get(limit, limit)}' if limit else ''))
        self.values['Modo'].setText({'auto': 'Automático', 'guided': 'Pseudo-guiado'}.get(motion.get('mode'), str(motion.get('mode', '—'))))
        self.values['Velocidad'].setText(f'{state["speed"][0]:.2f} m/s · giro {state["speed"][1]:.2f} rad/s')
        x, y, yaw, _ = state['pose']
        self.values['Posición'].setText(f'x {x:.2f} · y {y:.2f} · {math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))):.0f}°')
        self.values['Anillo'].setText(('Conectado' if self.ring.isChecked() else 'Simulado por el panel') if motion.get('ring') else 'SIN SEÑAL')
        phase = crossing.get('phase', '')
        self.values['Cruce'].setText('—' if not crossing else PHASES.get(phase, phase) if phase not in ACTIVE else
                                     f'{PHASES[phase]} (decide el '
                                     + ('árbol)' if crossing.get('decider') == 'tree' else 'supervisor)'))
        if phase in ACTIVE:
            self.values['Modo'].setText('PASO DE CEBRA')
        self.show_comparisons(crossing.get('facts') or {}, phase)
        self.values['Procesos'].setText('Caídos: '+', '.join(state['dead']) if state['dead'] else 'Todos en marcha')

    def show_comparisons(self, f, phase):
        """The rows of behaviors/crosswalk_mode.xml, with the values it is comparing."""
        self.comparisons.setVisible(phase in ACTIVE[:3] and 'light' in f)
        if self.comparisons.isHidden():
            return
        if f['light'] == 'none':
            rows = [('Un coche cede, o ve lo bastante lejos', f['yielding'] == 1 or f['sight_m'] >= f['needed_m'],
                     'cede' if f['yielding'] else f've {f["sight_m"]:.0f} m, hacen falta {f["needed_m"]:.0f}')]
        else:
            rows = [('Semáforo en verde', f['light'] == 'green', LIGHTS.get(f['light'], f['light'])),
                    ('No parpadea', f['blinking'] == 0, 'parpadea' if f['blinking'] else 'fijo'),
                    ('Recién cambiado, o 3 s fijo', f['green_new'] == 1 or f['green_for'] >= 3,
                     'recién cambiado' if f['green_new'] else f'{f["green_for"]:.1f} s')]
        rows += [('Sin coches en el paso ni acercándose', f['traffic'] == '',
                  {'': 'ninguno', 'vehicle_in_crossing': 'en el paso', 'vehicle_approaching': 'se acerca',
                   'evaluating_vehicle': 'comprobando'}.get(f['traffic'], f['traffic'])),
                 ('Despejado 3 s', f['clear_for'] >= 3, f'{f["clear_for"]:.1f} s'),
                 ('Ve los dos lados (55°)', f['view_deg'] >= 55, f'{f["view_deg"]:.0f}°')]
        self.comparisons.setText('<b>Comparaciones del árbol</b>'+''.join(
            f'<br>{"✓" if ok else "✗"} {name}: {value}' for name, ok, value in rows))

    # --- debugging ----------------------------------------------------------------------
    def tick(self):
        memory = psutil.virtual_memory()
        free = memory.available/2**30
        warning = '' if free >= ISAAC_MEMORY else '  Poca para Isaac; los modos ligeros sí valen.'
        self.memory.setText(f'Memoria libre {free:.1f} de {memory.total/2**30:.0f} GB · CPU {psutil.cpu_percent():.0f} %.{warning}')
        if not self.folder or not self.folder.exists():
            return
        names = sorted(p.name for p in self.folder.glob('*.log'))
        for name in names:
            if self.log_name.findText(name) < 0:
                self.log_name.addItem(name)
        if self.tabs.currentIndex() == 2:
            self.show_log()
        picture = self.folder/'camara.jpg'
        if picture.exists() and picture.stat().st_mtime != self.picture_time:
            self.picture_time = picture.stat().st_mtime
            pixmap = QPixmap(str(picture))
            if not pixmap.isNull():
                self.camera.setPixmap(pixmap.scaled(self.camera.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def show_log(self, *_):
        if not self.folder or not self.log_name.currentText():
            return
        path = self.folder/self.log_name.currentText()
        if not path.exists():
            return
        with open(path, 'rb') as file:
            file.seek(max(0, path.stat().st_size-60000))
            text = file.read().decode(errors='replace')
        if self.only_errors.isChecked():
            words = ('warn', 'error', 'fatal', 'traceback', 'exception')
            text = '\n'.join(line for line in text.splitlines() if any(w in line.lower() for w in words))
        if text != self.log.toPlainText():
            bar = self.log.verticalScrollBar()
            bottom, position = bar.value() >= bar.maximum()-3, bar.value()
            self.log.setPlainText(text)
            bar.setValue(bar.maximum() if bottom else position)

    def open_folder(self):
        if self.folder and self.folder.exists():
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.folder)))

    def run_test(self):
        if self.process or self.test:
            return
        self.test_log.setPlainText(f'{self.test_name.currentText()}…')
        self.stopped = False
        self.test = p = QProcess(self)
        p.setProcessChannelMode(QProcess.MergedChannels)
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert('PYTHONUNBUFFERED', '1')
        p.setProcessEnvironment(environment)
        p.readyReadStandardOutput.connect(
            lambda: self.test_log.appendPlainText(bytes(p.readAllStandardOutput()).decode(errors='replace').rstrip()))
        p.finished.connect(self.test_finished)
        p.start('setsid', ['bash', *bash(self.test_name.currentData())])
        self.test_end.setEnabled(True)
        self.enable()

    def end_test(self):
        """Ctrl+C for the Python test, whose own cleaning closes the nodes it opened."""
        if not self.test:
            return
        self.stopped = True
        root = psutil.Process(self.test.processId())  # bash, or the test itself if it was the last command
        for process in [root, *root.children(recursive=True)]:
            try:
                if process.name() == 'bash' and process == root:
                    process.terminate()  # do not go on with the next test
                elif any(x.endswith('.py') and '/' not in x for x in process.cmdline()):
                    process.send_signal(signal.SIGINT)
            except psutil.Error:
                pass

    def test_finished(self, code, _):
        self.test_log.appendPlainText('\nDETENIDA' if self.stopped else '\nSUPERADA' if code == 0 else f'\nNO SUPERADA (código {code})')
        self.test = None
        self.test_end.setEnabled(False)
        self.enable()

    def closeEvent(self, event):
        self.end_test()
        self.end()
        for p in (self.test, self.process):
            if p:
                p.waitForFinished(60000)
        event.accept()


if __name__ == '__main__':
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    application = QApplication(sys.argv)
    panel = Panel()
    panel.show()
    sys.exit(application.exec_())

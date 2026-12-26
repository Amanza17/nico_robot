"""Try and debug Nico by hand. panel.py is the window for this; it also works alone in a terminal.

  ./probar.sh interior    light 2D simulator: two rooms, a chair and guided mode
  ./probar.sh cruce       light 2D simulator: crossing whose light and cars you control
  ./probar.sh voz         no robot: microphone -> text -> JSON of both models -> spoken answer
  ./probar.sh mision      light 2D simulator: the whole outdoor mission over a short fixed route with a crossing
  ./probar.sh exterior    light 2D simulator: the same with real address, pedestrian route and maps
  ./probar.sh casa        Isaac Sim: the house
  ./probar.sh semaforo    Isaac Sim: pedestrian light that blinks
  ./probar.sh cede        Isaac Sim: zebra crossing where a car stops
  ./probar.sh calle       Isaac Sim with Cesium: real street, only to walk and look
Options: --anillo (use the real ring), --voz, --ventana (show Isaac's window), --forzar (ignore memory).
Nothing is saved in the scenes.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

import psutil

LIGHT = ('voz', 'interior', 'cruce', 'mision', 'exterior')
OUTDOOR = ('mision', 'exterior')
STREETS = dict(semaforo='calle_semaforo.json', cede='calle_cede.json')
SCENES = (*LIGHT, 'casa', *STREETS, 'calle')
CONTROL = dict(a='confirm', b='mode', c='cancel', d='describe', p='stop')
AXES = dict(adelante=(0.0, 1.0), atras=(0.0, -1.0), izquierda=(1.0, 0.0), derecha=(-1.0, 0.0))
HERE = Path(__file__).resolve().parent
ISAAC_MEMORY, LAST_MEMORY = 8.0, 1.2  # GB free to open Isaac, and to close it before the computer freezes


def free_memory():
    return psutil.virtual_memory().available/2**30


def map_file(scene, folder):
    if scene != 'casa':
        return Path(folder)/'map.yaml'
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('robot_nico'))/'maps/aws_house_world.yaml'


def go_xml(folder, x, y):
    """Navigation that is interrupted by the crosswalk mode, like the outdoor route. Without crossings it changes nothing."""
    from ament_index_python.packages import get_package_share_directory
    mode = Path(get_package_share_directory('robot_nico'))/'behaviors/crosswalk_mode.xml'
    path = Path(folder)/'ir.xml'
    path.write_text(f'<root BTCPP_format="4" main_tree_to_execute="Go"><include path="{mode}"/><BehaviorTree ID="Go">'
                    f'<CrosswalkInterrupt><NavigateTo x="{x}" y="{y}" yaw="0.0" frame_id="World" timeout="600.0"/>'
                    '<SubTree ID="CrosswalkMode" _autoremap="true"/></CrosswalkInterrupt></BehaviorTree></root>')
    return path


def light_session(a, folder):
    sys.path.insert(0, str(HERE.parents[1]/'ros2_ws/src/robot_nico/tests'))
    os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    from check_closed_loop import Bench
    import numpy as np
    from std_msgs.msg import String
    import rclpy
    rclpy.init()

    fixed = dict(cruce=(0.0, 0.0, 0.0, 3.0, 6.0), mision=(0.0, 0.0, 0.0, 4.0, 5.0)).get(a.escena)

    class Session(Bench):
        """Kinematic robot; the light, the cars and the obstacles are whatever the user says."""

        def __init__(self):
            self.start()
            self.node = self.world
            self.world.ring_on = not a.anillo
            self.signal, self.car = 'rojo', None
            self.road = fixed  # where it was put (x, y, yaw), metres to the kerb and width
            if a.escena == 'interior':
                self.world.object = (7.0, 1.5)
            else:
                self.run('cruce', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py', '--ros-args',
                         '-p', f'global_frame:={"outdoor_odom" if a.escena in OUTDOOR else "World"}')
                self.pubs = [self.world.create_publisher(String, f'/nico/crossing/{t}', 10)
                             for t in ('observation', 'vehicles', 'scan_state')]
                self.world.create_timer(0.1, self.street)

        def start(self):
            super().__init__(folder, a.escena == 'interior', ['ring:=true'] if a.anillo else [])

        def until(self, condition, timeout, what):
            return super().until(condition, 3*timeout, what)  # the computer may be busy

        def alive(self):
            return True

        def now(self):
            return time.monotonic()

        def street(self):
            """Road across the way, seen as the real perception would report it."""
            now, w = time.monotonic(), self.world
            x, y, yaw, road, width = self.road or (0.0, 0.0, 0.0, 0.0, 0.0)
            c, n = math.cos(yaw), math.sin(yaw)
            along, side = (w.x-x)*c+(w.y-y)*n, (w.y-y)*c-(w.x-x)*n
            distance = road-along-0.4
            turn = math.atan2(math.sin(w.yaw-yaw), math.cos(w.yaw-yaw))
            ahead = bool(self.road) and 0 < distance < 5 and abs(turn) < 1.0 and abs(side) < 6
            colour = dict(rojo='red', verde='green', parpadea='green').get(self.signal, 'unknown')
            dark = self.signal == 'parpadea' and now % 1.0 < 0.5
            self.pubs[0].publish(String(data=json.dumps(dict(
                crosswalk_confirmed=ahead, crosswalk_distance=distance if ahead else None,
                crossing_length=width+max(0, distance), signal=colour, raw_signal='unknown' if dark else colour,
                light_evidence=self.signal != 'ninguno', signal_distance=None, half_fov=1.4))))
            tracks = []
            if self.car:
                kind, begin, samples = self.car
                t, speed, brake = now-begin, 7.0, 2.5
                v = -30+speed*t
                if kind == 'cede':
                    cruise = (24-speed**2/2/brake)/speed
                    tau = min(max(0.0, t-cruise), speed/brake)
                    v = -30+speed*min(t, cruise)+speed*tau-brake*tau*tau/2
                samples.append((now, x+(road+1.6)*c-v*n, y+(road+1.6)*n+v*c))
                self.car = (kind, begin, samples[-15:]) if v < 40 else None
                tracks = [dict(id=1, kind='car', samples=samples[-15:], heights=[])]
            self.pubs[1].publish(String(data=json.dumps(dict(traffic_light=False, tracks=tracks))))
            self.pubs[2].publish(String(data='complete' if w.phase == 'inspect' else ''))

        def pose(self):
            return self.world.x, self.world.y, self.world.yaw, 0.32

        def steer(self, axes):
            self.world.axes = axes

        def command(self, words):
            """What only this simulator can do."""
            if words[0] == 'semaforo' and len(words) == 2:
                self.signal = words[1]
            elif words[0] == 'coche' and len(words) == 2:
                self.car = None if words[1] == 'ninguno' else (words[1], time.monotonic(), [])
            elif words[0] == 'obstaculo' and len(words) == 3:
                self.world.extra = np.vstack([self.world.extra, [float(words[1]), float(words[2])]])
            elif words == ['limpiar']:
                self.world.extra = np.empty((0, 2))
            elif words == ['cruce']:
                self.road = (self.world.x, self.world.y, self.world.yaw, 6.0, 5.0)
                print('  Hay un paso de cebra 6 m por delante de Nico.', flush=True)
            elif words == ['inicio']:
                self.world.x = self.world.y = self.world.yaw = self.world.v = self.world.w = 0.0
            else:
                return False
            return True

        def extras(self):
            car = self.car[2][-1][1:] if self.car and self.car[2] else None
            return dict(obstacles=self.world.extra.tolist(), car=car,
                        signal=self.signal if self.road else None, road=self.road, target=self.world.object)
    return outdoor_session(a, folder, Session) if a.escena in OUTDOOR else Session()


def start_point(text):
    """'latitude, longitude' or an address -> (lat, lon) inside the area of the local pedestrian network."""
    try:
        lat, lon = (float(x) for x in text.split(','))
    except ValueError:
        import urllib.parse
        import urllib.request
        url = 'https://nominatim.openstreetmap.org/search?format=jsonv2&limit=1&q='+urllib.parse.quote(text)
        with urllib.request.urlopen(urllib.request.Request(url, headers={'User-Agent': 'robot_nico/1.0'}), timeout=10) as answer:
            found = json.load(answer)
        if not found:
            raise RuntimeError(f'No encuentro la salida "{text}"') from None
        lat, lon = float(found[0]['lat']), float(found[0]['lon'])
        print(f'  Salida: {found[0]["display_name"]}', flush=True)
    if not (39.85 < lat < 41.2 and -4.6 < lon < -3.0):
        raise RuntimeError('La salida está fuera de la Comunidad de Madrid, que es la red de calles que tienes descargada')
    return lat, lon


def voice_session(a, folder):
    """The voice services of the robot and nothing else. Same steps as dummy_idle.xml, without the wake word."""
    from check_closed_loop import Bench
    import rclpy
    from simple_hri_interfaces.srv import Extract, Speech
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    import wave
    rclpy.init()

    class Voice(Bench):
        def __init__(self):  # pylint: disable=super-init-not-called
            self.directory, self.processes, self.logs, self.said, self.details = Path(folder), [], [], [], None
            self.node = self.world = rclpy.create_node('nico_voz')
            self.world.said = self.said
            self.node.create_subscription(String, '/nico/intent/details',
                                          lambda m: setattr(self, 'details', json.loads(m.data)), 10)
            self.clients = dict(oido=self.node.create_client(SetBool, '/stt_service'),
                                voz=self.node.create_client(Speech, '/tts_service'),
                                modo=self.node.create_client(Extract, '/extract_service'),
                                qwen=self.node.create_client(Extract, '/extract_service_llm'))
            self.run('voz', 'ros2', 'launch', 'robot_nico', 'robot_nico_services.launch.py')
            end = time.monotonic()+60
            while missing := [n for n, c in self.clients.items() if not c.service_is_ready()]:
                self.spin(0.2)
                if time.monotonic() > end:
                    if missing != ['oido']:
                        raise RuntimeError(f'No arrancan los servicios: {", ".join(missing)}. Mira voz.log')
                    print('  El micrófono no arranca (mira voz.log). Puedes escribir las frases.', flush=True)
                    break
            self.ask('qwen', Extract.Request(interest='acción, lugar y entorno', text='hola'), 60)  # loads the model

        def alive(self):
            return True

        def now(self):
            return time.monotonic()

        def pose(self):
            return 0.0, 0.0, 0.0, 0.32

        def steer(self, _):
            pass

        def extras(self):
            return {}

        def tell(self, **data):
            """To the panel, or readable in a terminal."""
            if a.panel:
                print('@voz '+json.dumps(data, ensure_ascii=False), flush=True)
            elif 'fase' not in data:
                print(json.dumps(data, ensure_ascii=False, indent=1), flush=True)

        def ask(self, name, request, timeout):
            begin, future = time.monotonic(), self.clients[name].call_async(request)
            while not future.done():
                self.spin(0.02)
                if time.monotonic()-begin > timeout:
                    raise TimeoutError(name)
            return future.result(), round(1000*(time.monotonic()-begin))

        def say(self, text):
            answer, ms = self.ask('voz', Speech.Request(text=text), 35)
            print(f'  NICO: {text}', flush=True)
            if not answer.success:
                print(f'  No suena: {answer.debug}', flush=True)
                return ms
            path = Path(answer.debug.rsplit(': ', 1)[-1])
            with wave.open(str(path)) as audio:
                self.spin(audio.getnframes()/audio.getframerate()+0.4)  # do not hear itself
            path.unlink(missing_ok=True)
            return ms

        def understand(self, text, stt_ms=None):
            """Returns whether Nico asked something."""
            self.details = None
            self.tell(fase='Entendiendo…', texto=text, stt_ms=stt_ms)
            answer, ms = self.ask('modo', Extract.Request(interest='acción, lugar y entorno', text=text), 20)
            self.spin(0.1)
            details, final = self.details or {}, json.loads(answer.result)
            if details.get('qwen') is None and 'clasificador' in details:
                # The robot does not wait for it here, but it is worth seeing what it would have said.
                raw, qwen_ms = self.ask('qwen', Extract.Request(interest='acción, lugar y entorno', text=text), 20)
                try:
                    details.update(qwen=json.loads(raw.result), qwen_ms=qwen_ms, qwen_de_mas=True)
                except ValueError:
                    details.update(qwen=dict(error=raw.result), qwen_de_mas=True)
            question = final.pop('question', '')
            speech = question or ' '.join(('He entendido:', final['action'].replace('_', ' '),
                                           *(('con destino', final['place']) if final['place'] else ())))
            self.tell(fase='Hablando…', texto=text, stt_ms=stt_ms, detalles=details, final=final, pregunta=question, modo_ms=ms,
                      respuesta=speech)
            self.tell(fase='Listo', tts_ms=self.say(speech))
            return bool(question)

        def command(self, words):
            try:
                if words == ['escucha']:
                    again = True
                    while again:  # after a question it listens again, like the robot
                        self.tell(fase='Habla ahora')
                        heard, ms = self.ask('oido', SetBool.Request(data=True), 60)
                        if not heard.success:
                            print(f'  No te he oído: {heard.message or "silencio"}', flush=True)
                            self.tell(fase='No te he oído')
                            return True
                        again = self.understand(heard.message, ms)
                elif words[0] == 'di' and len(words) > 1:
                    self.understand(' '.join(words[1:]))
                elif words[0] == 'repite' and len(words) > 1:
                    self.tell(fase='Hablando…')
                    self.tell(fase='Listo', tts_ms=self.say(' '.join(words[1:])))
                else:
                    print('  Aquí solo hay voz: escucha | di FRASE | repite FRASE | salir', flush=True)
            except TimeoutError as error:
                self.tell(fase='Sin respuesta')
                print(f'  No responde el servicio «{error}». Mira voz.log', flush=True)
            return True
    return Voice()


def outdoor_session(a, folder, Light):
    """The real mission program, voice understanding, route server, localization and Nav2 of the street.

    Simulated in both: the microphone (you type), the robot, its LiDAR and the GPS.
    'exterior' uses the real address search (Nominatim), OSRM and map generator, so it needs Internet.
    'mision' replaces them: always 12 m ahead across a zebra crossing and 4 m to the left, on empty maps.
    """
    real = a.escena == 'exterior'
    from check_closed_loop import ORIGIN, RES
    import check_outdoor_mission as outdoor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from simple_hri_interfaces.srv import AnalyzeImage
    from std_msgs.msg import String
    outdoor.CORNERS = ((0, 0), (12, 0), (12, 4))

    if real:
        outdoor.LAT, outdoor.LON = start_point(a.salida)

    class Outdoor(Light, outdoor.OutdoorBench):
        shift = outdoor.TO_UTM.transform(outdoor.LON, outdoor.LAT)  # the plan comes in UTM

        def start(self):
            self.phrase, self.phrase_time, self.busy = '', 0.0, False
            outdoor.OutdoorBench.__init__(self, folder)
            self.world.destroy_service(self.extractor)  # the real one answers here
            grid = self.world.grid
            (self.directory/'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % grid.shape+bytes([254])*grid.size)
            (self.directory/'map.yaml').write_text(f'image: map.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n')
            self.world.create_service(AnalyzeImage, '/analyze_image_service', self.look)
            self.world.create_subscription(
                String, '/nico/modo', lambda m: setattr(self, 'busy', m.data != 'escuchando'),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.trace, self.maps_ready = None, -1
            if real:
                self.generator.destroy()
                self.real_services()
            else:
                self.server = outdoor.HTTPServer(('127.0.0.1', 5001), outdoor.Router)
                threading.Thread(target=self.server.serve_forever, daemon=True).start()
            for name, *command in (
                    ('modelo', 'ros2', 'launch', 'ros2_llm_manager', 'llm_manager.launch.py'),
                    ('segunda_opinion', 'ros2', 'run', 'simple_hri', 'extract_service_dialostack', '--ros-args',
                     '-r', 'extract_service:=/extract_service_llm', '-p', 'provider:=ollama', '-p', 'model:=qwen2.5:3b'),
                    ('eleccion_de_modo', 'ros2', 'run', 'robot_nico', 'intent_service.py', '--ros-args', '-p', 'entorno:=out'),
                    ('localizacion', 'ros2', 'launch', 'robot_nico', 'outdoor_localization.launch.py', 'use_sim_time:=false'),
                    ('nav2', 'ros2', 'launch', 'robot_nico', 'debug_outdoor_route.launch.py', 'use_sim_time:=false',
                     f'ring:={str(a.anillo).lower()}', 'debug_bt:=false', 'crossings:=false', 'bootstrap_radius:=15.0', f'output_root:={folder}/routes')):
                self.run(name, *command)
            self.until(self.nav_ready, 90 if real else 60, 'Nav2 active')
            if real:
                self.run('mision', 'ros2', 'run', 'robot_nico', 'robot_nico_main', '--ros-args',
                         '-r', '/gps_location:=/outdoor/gps/location', '-p', 'log_transitions:=false',
                         '-p', f'outdoor_city:={a.ciudad}')
                return
            mission = outdoor.mission_files(folder)
            guide = Path(folder)/'guide.xml'
            guide.write_text(guide.read_text().replace("full_name := 'Ayuntamiento'", 'full_name := place'))
            self.run('mision', 'ros2', 'run', 'robot_nico', 'robot_nico_main', str(mission), '--ros-args',
                     '-r', '/gps_location:=/outdoor/gps/location', '-p', 'log_transitions:=false')

        def real_services(self):
            tfg = HERE.parents[1]
            with socket.socket() as probe:
                if probe.connect_ex(('127.0.0.1', 5001)) == 0:
                    print('  Uso el OSRM que ya tienes abierto en el puerto 5001.', flush=True)
                else:
                    self.run('osrm', 'docker', 'run', '--rm', '--name', 'nico_osrm_prueba', '-p', '127.0.0.1:5001:5000',
                             '-v', f'{tfg}/osm-foot:/data:ro', 'osrm/osrm-backend',
                             'osrm-routed', '--algorithm', 'mld', '/data/madrid-latest.osrm')
            self.run('mapas', 'python3', str(tfg/'map_creator/action_server_map.py'), '--ros-args',
                     '-p', f'output_root:={folder}/mapas')

        def follow_route(self):
            """What the route server writes in route.json: the whole trace and the maps already made."""
            files = sorted(Path(folder).glob('routes/*/route.json'), key=lambda f: f.stat().st_mtime)
            if not files:
                return
            try:
                data = json.loads(files[-1].read_text())
            except ValueError:
                return  # half written
            ready = sum(m.get('status') == 'ready' for m in data['maps'])
            state = files[-1], data['status'], ready
            if state == self.trace:
                return
            new, self.trace = self.trace is None or self.trace[0] != files[-1], state
            to_utm = outdoor.TO_UTM.transform
            points = [[round(p-q, 2) for p, q in zip(to_utm(m['longitude'], m['latitude']), self.shift)] for m in data['maps']]
            length = sum(math.dist(p, q) for p, q in zip(points, points[1:]))
            if new:
                print(f'  Ruta de {length:.0f} m con {len(points)} puntos. Hago un mapa de cada uno.', flush=True)
            elif data['status'] in ('failed', 'canceled'):
                print(f'  Ruta {"cancelada" if data["status"] == "canceled" else "fallida"}: {data.get("message", "")}', flush=True)
            if a.panel:
                print('@ruta '+json.dumps(dict(points=points, status=data['status'], ready=ready, shift=self.shift, length=length,
                                               maps=[m['map_yaml_path'] for m in data['maps'] if m.get('map_yaml_path')])), flush=True)

        def close(self):
            self.generator_executor.shutdown()
            super().close()
            if real:
                subprocess.run(['docker', 'stop', '-t', '2', 'nico_osrm_prueba'], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, check=False)

        def look(self, _, response):
            response.result = 'En este simulador no tengo cámara, así que no puedo describir lo que hay.'
            return response

        def listen(self, _, response):
            """The microphone: fails after a while in silence, as the real one; the tree listens again."""
            fresh = time.monotonic()-self.phrase_time < 6.0
            response.success, response.message = bool(self.phrase and fresh), self.phrase if fresh else 'silencio'
            self.phrase = ''
            return response

        def command(self, words):
            if words[0] == 'di' and len(words) > 1:
                if self.busy:
                    print('  Nico está en una misión y no escucha. Cancélala con C para pedir otra cosa.', flush=True)
                    return True
                self.phrase, self.phrase_time = ' '.join(words[1:]), time.monotonic()
                print(f'  TÚ: {self.phrase}', flush=True)
                self.wake.publish(outdoor.Wakeword(word='nico', stamp=self.world.get_clock().now().to_msg()))
            elif words[0] in ('ir', 'busca'):
                print('  En exterior no se manda con el mapa: escríbele a Nico lo que quieres.', flush=True)
            elif words == ['inicio'] and self.extras()['mission']:
                print('  Cancela antes la misión con C.', flush=True)
            else:
                return super().command(words)
            return True

        def extras(self):
            if real:
                self.follow_route()
            return dict(super().extras(), mission=self.busy)
    return Outdoor()



def isaac_base(a, folder):
    """What every Isaac scene shares; open() starts the programs of each one."""
    from isaac_mission import Mission
    import rclpy
    from sensor_msgs.msg import Joy

    class Session(Mission):
        def __init__(self):
            super().__init__('prueba', folder, 7200)
            self.axes = (0.0, 0.0)
            if not a.anillo:
                joy = self.node.create_publisher(Joy, '/nico/ring/joy', 10)

                def ring():  # its own thread: a busy moment here must not look like a lost ring
                    while rclpy.ok():
                        try:
                            joy.publish(Joy(axes=list(self.axes), buttons=[0]*12))
                        except Exception:  # the node is closing
                            return
                        time.sleep(0.05)
                threading.Thread(target=ring, daemon=True).start()
            try:
                self.open()
            except BaseException:
                self.close()
                raise

        @property
        def pose_now(self):
            return self.__dict__.get('pose')

        def until(self, condition, wall, what):
            def check():
                if free_memory() < LAST_MEMORY:
                    raise MemoryError('Queda muy poca memoria')
                return condition()
            return super().until(check, wall, what)

        def camera(self, topic):
            import cv2
            import numpy as np
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            last = [0.0]

            def save(msg):
                if time.monotonic()-last[0] < 1.0:
                    return
                last[0] = time.monotonic()
                image = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, -1)
                if msg.encoding.startswith('rgb'):
                    image = image[:, :, 2::-1]
                cv2.imwrite(str(folder/'camara_.jpg'), cv2.resize(image[:, :, :3], (640, 360)))
                os.replace(folder/'camara_.jpg', folder/'camara.jpg')
            self.node.create_subscription(Image, topic, save, qos_profile_sensor_data)

        def speak(self, request, response):
            self.said.append((self.now(), request.text))  # the console prints it
            response.success = True
            return response

        def alive(self):
            return self.processes[0].poll() is None

        def steer(self, axes):
            self.axes = axes

        def command(self, words):
            return False

        def extras(self):
            return {}
    return Session


def isaac_session(a, folder):
    from isaac_mission import GAIT_SETUP

    class Scene(isaac_base(a, folder)):
        def open(self):
            street = a.escena in STREETS
            chase = '-5,5,3' if a.escena == 'cede' else '-3.4,-2.0,2.0' if street else '-2.6,-1.6,1.8'
            self.run('isaac', HERE/'run_scene.sh', *(['--gui'] if a.ventana else []),
                     '--stop-file', self.stop_file, '--seconds', self.limit, f'--chase={chase}',
                     '--scene', 'out' if street else 'in',
                     *(['--world', HERE/STREETS[a.escena]] if street else []))
            self.run('marcha', 'bash', '-c', f'source "{GAIT_SETUP}" && '
                     'exec ros2 launch go2_cmdvel_controller controller.launch.py')
            self.until(lambda: self.pose_now, 240, 'Isaac no publica la posición del robot')
            print('Arrancando navegación y visión...', flush=True)
            launch = ['ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py',
                      f'ring:={"true" if a.anillo else "false"}']
            if street:
                side = 600
                (folder/'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (side, side)+b'\xfe'*side*side)
                (folder/'map.yaml').write_text(
                    'image: map.pgm\nresolution: 0.05\norigin: [-8.0, -15.0, 0.0]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
                launch += ['crossings:=true', f'map:={folder}/map.yaml']
            else:
                self.run('objetos', 'ros2', 'launch', 'robot_nico', 'object_perception.launch.py')
            self.run('nav2', *launch)
            self.camera('/nico/crossing/debug_image' if street else '/nico/objects/debug_image')
            self.until(self.nav_ready, 240, 'Nav2 no arranca')
    return Scene()


def city_session(a, folder):
    """Real street with Google 3D tiles. Google forbids their machine analysis, so there is no robot camera,
    LiDAR, Nav2 or detector: Nico obeys the ring or walks straight to a point, and does not avoid anything."""
    from isaac_mission import GAIT_SETUP
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Twist, Vector3
    from std_msgs.msg import Empty, String

    class City(isaac_base(a, folder)):
        def open(self):
            self.goal, self.direction, self.heading, self.motion = None, (0, 0), 0.0, {}
            side = 600
            (folder/'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (side, side)+b'\xfe'*side*side)
            (folder/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [-30.0, -30.0, 0.0]\n')
            self.run('isaac', HERE/'run_scene.sh', '--scene', 'out', '--tiles', '--no-camera', '--chase=-4.2,-1.6,2.3',
                     *(['--gui'] if a.ventana else ['--preview', folder/'camara.jpg']),
                     '--stop-file', self.stop_file, '--seconds', self.limit)
            self.run('marcha', 'bash', '-c', f'source "{GAIT_SETUP}" && '
                     'exec ros2 launch go2_cmdvel_controller controller.launch.py')
            self.until(lambda: self.pose_now, 330, 'Isaac no publica la posición del robot')
            ring = Path(get_package_share_directory('robot_nico'))/'config/ring_joystick.yaml'
            self.run('motion_gate', 'ros2', 'run', 'robot_nico', 'motion_gate.py', '--ros-args', '-p', 'use_sim_time:=true',
                     '-p', f'ring_config:={ring}', '-p', 'require_lidar:=false',
                     '-p', 'points_topic:=/nico/no_lidar')  # not even to brake: it would be scanning the tiles
            if a.anillo:
                self.run('anillo', 'ros2', 'run', 'joy', 'joy_node', '--ros-args', '-r', 'joy:=/nico/ring/joy',
                         '-p', "device_name:='Magicsee R1'", '-p', 'autorepeat_rate:=20.0')
            self.drive = self.node.create_publisher(Twist, '/nico/cmd_vel_nav', 10)
            self.node.create_subscription(Vector3, '/nico/ring/direction', self.point, 10)
            self.node.create_subscription(Empty, '/nico/motion/cancel', lambda _: setattr(self, 'goal', None), 10)
            self.node.create_subscription(String, '/nico/motion/state',
                                          lambda m: setattr(self, 'motion', json.loads(m.data)), 10)
            self.node.create_timer(0.05, self.walk)
            self.until(lambda: self.motion, 60, 'motion_gate no arranca')

        def point(self, msg):
            """The heading is fixed when the joystick moves, as in the pseudo-guided mode."""
            direction = (msg.x, msg.y)
            if direction != self.direction:
                self.direction = direction
                self.heading = self.pose[2]+math.atan2(msg.y, msg.x)

        def walk(self):
            x, y, yaw, _ = self.pose
            guided = self.motion.get('mode') == 'guided'
            if guided and self.direction != (0, 0):
                heading = self.heading
            elif not guided and self.goal:
                dx, dy = self.goal[0]-x, self.goal[1]-y
                if math.hypot(dx, dy) < 0.4:
                    self.goal = None
                    self.said.append((self.now(), 'Hemos llegado.'))
                    return
                heading = math.atan2(dy, dx)
            else:
                return  # without orders motion_gate keeps it still
            error = math.atan2(math.sin(heading-yaw), math.cos(heading-yaw))
            order = Twist()
            order.angular.z = max(-0.8, min(0.8, 1.5*error))
            order.linear.x = 0.6 if abs(error) < 0.5 else 0.0
            self.drive.publish(order)

        def command(self, words):
            if words[0] == 'ir' and len(words) == 3:
                self.goal = (float(words[1]), float(words[2]))
                print(f'  Voy en línea recta a ({words[1]}, {words[2]})', flush=True)
            elif words[0] == 'busca':
                print('  En la calle real no se buscan objetos: Google no permite analizar sus imágenes.', flush=True)
            else:
                return False
            return True

        def extras(self):
            return dict(mission=bool(self.goal), route=[self.pose[:2], self.goal] if self.goal else [])
    return City()


class Console:
    """Reads orders, says and prints what Nico says, and reports the state to the panel."""

    def __init__(self, a, session, folder):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Path as Route
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        self.a, self.s, self.folder, self.String = a, session, folder, String
        self.bt, self.held, self.fallen, self.reported = None, 0.0, False, 0.0
        self.motion, self.crossing, self.speed, self.route, self.scan = {}, {}, (0, 0), [], []
        node, shift = session.node, getattr(session, 'shift', (0.0, 0.0))
        self.control = node.create_publisher(String, '/nico/control', 10)
        node.create_subscription(String, '/nico/motion/state',
                                 lambda m: setattr(self, 'motion', json.loads(m.data)), 10)
        node.create_subscription(String, '/nico/crossing/status',
                                 lambda m: setattr(self, 'crossing', json.loads(m.data)), 10)
        node.create_subscription(Twist, '/cmd_vel', lambda m: setattr(
            self, 'speed', (round(m.linear.x, 2), round(m.angular.z, 2))), 10)
        node.create_subscription(Route, '/plan', lambda m: setattr(self, 'route', [
            (round(p.pose.position.x-shift[0], 2), round(p.pose.position.y-shift[1], 2)) for p in m.poses[::8]]), 10)
        node.create_subscription(LaserScan, '/scan', self.see, qos_profile_sensor_data)

    def where(self):
        pose = self.s.pose
        return pose() if callable(pose) else pose

    def see(self, msg):
        x, y, yaw, _ = self.where()
        step = max(1, len(msg.ranges)//180)
        self.scan = [(round(x+r*math.cos(yaw+t), 2), round(y+r*math.sin(yaw+t), 2)) for r, t in (
            (msg.ranges[i], msg.angle_min+i*msg.angle_increment) for i in range(0, len(msg.ranges), step))
            if math.isfinite(r) and r < 9]

    def go(self, xml, **parameters):
        """Start a mission; the previous one is cancelled first."""
        if self.bt and self.bt.poll() is None:
            self.control.publish(self.String(data='cancel'))
            end = time.monotonic()+8
            while self.bt.poll() is None and time.monotonic() < end:
                self.s.spin(0.1)
            if self.bt.poll() is None:
                self.bt.terminate()
                self.bt.wait()
            self.s.spin(1.0)
        self.bt = self.s.tree(xml, **parameters)

    def order(self, text):
        """Returns False to finish."""
        words = text.split()
        if not words:
            return True
        words[0] = words[0].lower()
        if words[0] != 'di':
            text = text.lower()
            words = text.split()
        try:
            if text == 'salir':
                return False
            if text in CONTROL:
                self.control.publish(self.String(data=CONTROL[text]))
            elif words[0] in AXES:
                if self.a.anillo:
                    print('  Con --anillo la dirección se da con el joystick.', flush=True)
                else:
                    self.s.steer(AXES[words[0]])
                    self.held = time.monotonic()+(float(words[1]) if len(words) > 1 else 3.0)
            elif text == 'soltar':
                self.held = 0.0
                self.s.steer((0.0, 0.0))
            elif self.s.command(words):
                pass
            elif words[0] == 'ir' and len(words) == 3:
                print(f'  Voy a ({words[1]}, {words[2]})', flush=True)
                self.go(go_xml(self.folder, float(words[1]), float(words[2])))
            elif words[0] == 'busca' and len(words) > 1:
                from ament_index_python.packages import get_package_share_directory
                target = text.split(maxsplit=1)[1]
                print(f'  Buscando: {target}', flush=True)
                self.go(Path(get_package_share_directory('robot_nico'))/'behaviors/debug_object_navigation.xml',
                        target_object=target)
            else:
                print(f'  No entiendo "{text}"', flush=True)
        except ValueError:
            print(f'  Número incorrecto en "{text}"', flush=True)
        return True

    def step(self):
        self.s.spin(0.05)
        if self.held and time.monotonic() > self.held:
            self.held = 0.0
            self.s.steer((0.0, 0.0))
        pose = self.where()
        if pose[3] < 0.15 and not self.fallen:
            self.fallen = True
            print('  El robot se ha caído. Para y vuelve a lanzarlo.', flush=True)
        if self.a.panel and time.monotonic()-self.reported > 0.3:
            self.reported = time.monotonic()
            names = {Path(p.args[0]).name if p.args[0] != 'ros2' else ' '.join(p.args[2:4]): p for p in self.s.processes}
            extras = self.s.extras()
            busy = extras.pop('mission', self.bt is not None and self.bt.poll() is None)
            print('@estado '+json.dumps({**dict(
                pose=[round(v, 2) for v in pose], speed=self.speed, motion=self.motion, crossing=self.crossing,
                route=self.route if busy else [], scan=self.scan,
                mission=busy, time=round(self.s.now(), 1),
                dead=[n for n, p in names.items() if p.poll() is not None and p is not self.bt]),
                **extras}), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('escena', choices=SCENES)
    for name in ('anillo', 'voz', 'ventana', 'forzar', 'panel'):
        parser.add_argument('--'+name, action='store_true')
    parser.add_argument('--salida', default='40.298871, -3.837774', help='exterior: "lat, lon" or an address in Madrid')
    parser.add_argument('--ciudad', default='Fuenlabrada', help='exterior: city for addresses that are not nearby')
    a = parser.parse_args()
    if a.anillo and 'Magicsee R1' not in Path('/proc/bus/input/devices').read_text():
        sys.exit('No encuentro el anillo Magicsee R1. Enciéndelo y conéctalo por Bluetooth.')
    if a.escena not in LIGHT and free_memory() < ISAAC_MEMORY and not a.forzar:
        sys.exit(f'Hay {free_memory():.1f} GB de memoria libre e Isaac necesita unos {ISAAC_MEMORY:.0f}. '
                 'Cierra programas, o usa "interior" o "cruce", que no abren Isaac.')

    lock = open('/tmp/nico_probar.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit('Ya hay una prueba de Nico abierta. Ciérrala antes de lanzar otra.')

    def stop(*_):
        signal.signal(signal.SIGTERM, signal.SIG_IGN)  # once is enough: do not interrupt the closing
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    # Leave some processor for the desktop, so that the computer still answers.
    os.nice(5)
    cores = sorted(os.sched_getaffinity(0))
    os.sched_setaffinity(0, cores[:-3] if len(cores) > 6 else cores)
    folder, session, failed = Path(tempfile.mkdtemp(prefix='nico_prueba_')), None, False
    print(f'@carpeta {folder}' if a.panel else f'Registros en {folder}', flush=True)
    said, lines = queue.Queue(), queue.Queue()

    def talk():
        while True:
            subprocess.run(['espeak-ng', '-v', 'es', '-s', '165', said.get()], stderr=subprocess.DEVNULL, check=False)
    if a.voz and shutil.which('espeak-ng'):
        threading.Thread(target=talk, daemon=True).start()
    def read():
        for line in sys.stdin:
            lines.put(line.strip())
        if a.panel:  # the panel has gone: do not stay here without a window
            sys.stdout = open(os.devnull, 'w')
            os.kill(os.getpid(), signal.SIGTERM)
    threading.Thread(target=read, daemon=True).start()
    try:
        print('Arrancando...' if a.escena in LIGHT else 'Abriendo Isaac Sim (puede tardar un par de minutos)...', flush=True)
        sys.path.insert(0, str(HERE.parents[1]/'ros2_ws/src/robot_nico/tests'))
        session = (voice_session if a.escena == 'voz' else light_session if a.escena in LIGHT else city_session if a.escena == 'calle' else isaac_session)(a, folder)
        console = Console(a, session, folder)

        if a.panel and a.escena != 'voz':
            print(f'@mapa {map_file(a.escena, folder)}', flush=True)
        print('@listo' if a.panel else 'Listo. Escribe: p parar | a b c d | adelante 5 | busca silla | ir 6 1 | di llévame al ayuntamiento | escucha | salir', flush=True)
        if a.escena in STREETS:
            session.until(lambda: console.crossing, 120, 'El supervisor de cruces no arranca')
            console.go(go_xml(folder, 12.7, 0.0))
        heard = 0
        texts = session.world.said if a.escena in LIGHT else session.said
        while session.alive():
            console.step()
            for item in texts[heard:] if a.escena != 'voz' else ():
                text = item if isinstance(item, str) else item[1]
                heard += 1
                print(f'  NICO: {text}', flush=True)
                said.put(text)
            if a.escena not in LIGHT and free_memory() < LAST_MEMORY:
                raise MemoryError(f'Quedan menos de {LAST_MEMORY} GB: cierro Isaac para que no se bloquee el ordenador')
            if not lines.empty() and not console.order(lines.get()):
                break
        else:
            raise RuntimeError('Isaac se ha cerrado; mira isaac.log')
    except KeyboardInterrupt:
        pass
    except (RuntimeError, TimeoutError, AssertionError, MemoryError) as error:
        failed = True
        print(f'No ha funcionado: {error}\nRegistros en {folder}', flush=True)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        print('Cerrando...', flush=True)
        if session:
            session.close()
        if not failed:
            shutil.rmtree(folder, ignore_errors=True)
        # Only shared memory whose process is dead; otherwise it piles up and fills the memory.
        subprocess.run(['fastdds', 'shm', 'clean'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        print('Cerrado.', flush=True)
        os._exit(int(failed))


if __name__ == '__main__':
    main()

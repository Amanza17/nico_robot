"""Enlace de Python (ctypes) con el motor de trafico."""
import ctypes as C
from pathlib import Path

HERE = Path(__file__).resolve().parent


class Car(C.Structure):
    _fields_ = [(k, C.c_double) for k in ('x', 'y', 'z', 'yaw', 'pitch', 'speed')]+[('braking', C.c_int), ('kind', C.c_int)]


class Ped(C.Structure):
    _fields_ = [(k, C.c_double) for k in ('x', 'y', 'z', 'yaw', 'phase', 'speed')]+[('walking', C.c_int), ('kind', C.c_int)]


class Signal(C.Structure):
    _fields_ = [('vehicle', C.c_int), ('ped', C.c_int), ('remaining', C.c_double)]


class Traffic:
    def __init__(self, cars=34, peds=24, seed=7, network=None, library=None):
        L = self.L = C.CDLL(str(library or HERE/'libcampus_traffic.so'))
        L.ct_create.restype = C.c_void_p
        L.ct_create.argtypes = [C.c_char_p, C.c_int, C.c_int, C.c_uint]
        L.ct_step.argtypes = [C.c_void_p, C.c_double]
        L.ct_time.argtypes, L.ct_time.restype = [C.c_void_p], C.c_double
        for f, t in ((L.ct_cars, Car), (L.ct_peds, Ped), (L.ct_signals, Signal)):
            f.argtypes = [C.c_void_p, C.POINTER(t), C.c_int]
        L.ct_signal_name.argtypes, L.ct_signal_name.restype = [C.c_void_p, C.c_int], C.c_char_p
        L.ct_set_obstacles.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.c_int]
        L.ct_force_signal.argtypes = [C.c_void_p, C.c_int, C.c_int]
        L.ct_enable_signals.argtypes = [C.c_void_p, C.c_int]
        L.ct_destroy.argtypes = [C.c_void_p]
        path = str(network or HERE.parent/'config/network.txt')
        self.h = L.ct_create(path.encode(), cars, peds, seed)
        if not self.h:
            raise RuntimeError('No se pudo leer '+path)
        self._c, self._p, self._s = (Car*cars)(), (Ped*peds)(), (Signal*32)()

    def step(self, dt):
        self.L.ct_step(self.h, dt)

    time = property(lambda self: self.L.ct_time(self.h))
    cars = property(lambda self: self._c[:self.L.ct_cars(self.h, self._c, len(self._c))])
    peds = property(lambda self: self._p[:self.L.ct_peds(self.h, self._p, len(self._p))])
    signals = property(lambda self: self._s[:self.L.ct_signals(self.h, self._s, 32)])

    def name(self, g):
        return self.L.ct_signal_name(self.h, g).decode()

    def obstacles(self, xyr):
        flat = [float(v) for o in xyr for v in o]
        self.L.ct_set_obstacles(self.h, (C.c_double*max(1, len(flat)))(*flat), len(flat)//3)

    def force(self, group, mode):
        self.L.ct_force_signal(self.h, group, mode)

    def enable_signals(self, on):
        self.L.ct_enable_signals(self.h, int(on))

    def __del__(self):
        if getattr(self, 'h', None):
            self.L.ct_destroy(self.h); self.h = None

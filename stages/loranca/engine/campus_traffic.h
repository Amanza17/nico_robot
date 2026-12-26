// Motor de trafico del campus. API en C para usarlo igual desde Gazebo (C++) y desde Isaac Sim (ctypes).
#pragma once
#ifdef __cplusplus
extern "C" {
#endif
typedef struct CampusTraffic CampusTraffic;
// Estados: vehiculos 0 rojo, 1 ambar, 2 verde, 3 ambar intermitente apagado. Peatones 0 rojo, 1 verde, 2 verde parpadeando apagado, 3 apagado.
typedef struct { double x, y, z, yaw, pitch, speed; int braking, kind; } CtCar;
typedef struct { double x, y, z, yaw, phase, speed; int walking, kind; } CtPed;   // phase: metros andados
typedef struct { int vehicle, ped; double remaining; } CtSignal;                  // remaining: s hasta que cambie el peatonal
CampusTraffic *ct_create(const char *network_path, int cars, int peds, unsigned seed);
void ct_destroy(CampusTraffic *);
void ct_step(CampusTraffic *, double dt);
double ct_time(const CampusTraffic *);
int ct_cars(const CampusTraffic *, CtCar *out, int max);
int ct_peds(const CampusTraffic *, CtPed *out, int max);
int ct_signals(const CampusTraffic *, CtSignal *out, int max);
const char *ct_signal_name(const CampusTraffic *, int group);
// Robots u otros obstaculos: n ternas (x, y, radio). Coches y peatones los respetan. Se sustituyen en cada llamada.
void ct_set_obstacles(CampusTraffic *, const double *xyr, int n);
// -1 automatico; 0 fuerza verde a vehiculos (peatones en rojo); 1 fuerza verde a peatones
void ct_force_signal(CampusTraffic *, int group, int mode);
void ct_enable_signals(CampusTraffic *, int on);
int ct_rescued(const CampusTraffic *);              // coches retirados por atasco
int ct_car_lane(const CampusTraffic *, int car);  // diagnostico
#ifdef __cplusplus
}
#endif

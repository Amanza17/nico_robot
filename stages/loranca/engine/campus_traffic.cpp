#include "campus_traffic.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <random>
#include <set>
#include <string>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846, kCar = 4.4, kFar = 1e9;
struct V3 { double x, y, z; };
struct Path {
  std::vector<V3> p; std::vector<double> s;
  double len() const { return s.back(); }
  void finish() { s.assign(1, 0); for (size_t i = 1; i < p.size(); ++i) s.push_back(s.back()+std::hypot(p[i].x-p[i-1].x, p[i].y-p[i-1].y)); }
  size_t seg(double q) const { size_t i = std::upper_bound(s.begin(), s.end(), q)-s.begin(); return std::min(std::max<size_t>(i, 1), p.size()-1)-1; }
  V3 at(double q) const {
    size_t i = seg(q); double d = s[i+1]-s[i], t = d > 1e-9 ? std::clamp((q-s[i])/d, 0., 1.) : 0;
    return {p[i].x+(p[i+1].x-p[i].x)*t, p[i].y+(p[i+1].y-p[i].y)*t, p[i].z+(p[i+1].z-p[i].z)*t};
  }
};
struct Stop { double s; int zebra; int entry = 1; };   // entry 0: paso a la salida del cruce, sin semaforo para coches pero con preferencia del peaton
struct Lane { Path path; double v; int rank, link, rb, src, dst, in, out; std::vector<int> next; std::vector<Stop> stops; std::vector<double> vmax; std::vector<int> rivals, cross; int ring = -1; };
struct Zebra { double x, y, dx, dy, w; int group; };
struct Group { std::string name; double vg, am, ar, pg, pb, off; int force = -1, master = -1; bool hold = false; double q = -1; int veh = 0, ped = 0; double remaining = 0; };
struct Gate { double a, b; int zebra; };
struct Walk { int a, b; Path path; std::vector<Gate> gates; };
struct Grant { int id; double left; };   // left: metros recorridos desde que salio del enlace
struct Car { std::vector<Grant> grant; int lane; double s, v, a = 0, wait = 0, blocked = 0, still = 0; int pass = -1; std::vector<int> route; int kind; bool off = false; double respawn = 0; double x = 0, y = 0, yaw = 0; };
struct Ped { int walk, dir; double s, v0, v, side, side0, phase, wait = 0, stuck = 0; int kind; double x = 0, y = 0, z = 0, yaw = 0; int gate = -1; double free = 0, byCar = 0; };
struct Obs { double x, y, r; };
}  // namespace

struct CampusTraffic {
  std::vector<Group> groups; std::vector<Zebra> zebras; std::vector<Lane> lanes; std::vector<Walk> walks;
  std::vector<std::vector<int>> at; std::vector<int> sources, inner; std::vector<Car> cars; std::vector<Ped> peds; std::vector<Obs> obs;
  std::vector<double> pull; double focus[3] = {20, 60, 0}; std::vector<int> capacity; std::vector<char> busy; bool enabled = true; double t = 0; int rescued = 0; std::mt19937 rng;

  double u() { return std::uniform_real_distribution<>(0, 1)(rng); }

  bool load(const char *file) {
    std::ifstream f(file); std::string w; int n, on, version;
    if (!(f >> w >> version) || w != "CAMPUS_TRAFFIC" || version < 1 || version > 2) return false;
    f >> w >> n >> on; enabled = on; groups.resize(n);
    for (auto &g : groups) { f >> g.name >> g.vg >> g.am >> g.ar >> g.pg >> g.pb >> g.off; if (version > 1) f >> g.master; }
    if (version > 1) f >> w >> focus[0] >> focus[1] >> focus[2];
    f >> w >> n; zebras.resize(n);
    for (auto &z : zebras) f >> z.x >> z.y >> z.dx >> z.dy >> z.w >> z.group;
    f >> w >> n; lanes.resize(n);
    for (auto &l : lanes) {
      int m, k; f >> m >> l.v >> l.rank >> l.link >> l.rb >> l.src >> l.dst >> l.in >> l.out >> k;
      l.next.resize(k); for (int &i : l.next) f >> i;
      f >> k; l.stops.resize(k); for (auto &s : l.stops) { f >> s.s >> s.zebra; if (version > 1) f >> s.entry; }
      l.path.p.resize(m); for (auto &p : l.path.p) f >> p.x >> p.y >> p.z;
      l.path.finish();
      l.vmax.assign(m, l.v);
      for (int i = 1; i+1 < m; ++i) {   // limite por curvatura
        auto &a = l.path.p[i-1], &b = l.path.p[i], &c = l.path.p[i+1];
        double d = std::remainder(std::atan2(c.y-b.y, c.x-b.x)-std::atan2(b.y-a.y, b.x-a.x), 2*kPi);
        double k2 = std::abs(d)/std::max(.3, (l.path.s[i+1]-l.path.s[i-1])/2);
        l.vmax[i] = std::clamp(std::sqrt(2.0/std::max(k2, 1e-6)), 2.2, l.v);
      }
    }
    int nodes; f >> w >> nodes >> n; at.resize(nodes); walks.resize(n);
    for (int i = 0; i < n; ++i) {
      auto &e = walks[i]; int m, k; f >> e.a >> e.b >> m >> k; e.gates.resize(k);
      for (auto &g : e.gates) f >> g.a >> g.b >> g.zebra;
      e.path.p.resize(m); for (auto &p : e.path.p) f >> p.x >> p.y >> p.z;
      e.path.finish(); at[e.a].push_back(i); at[e.b].push_back(i);
    }
    if (!f) return false;
    for (int i = 0; i < (int)lanes.size(); ++i) {
      if (lanes[i].in && !lanes[i].next.empty()) sources.push_back(i);
      if (!lanes[i].link && lanes[i].path.len() > 15) inner.push_back(i);
    }
    // enlaces que se cruzan o se juntan: el de menor rango cede
    std::vector<int> L; for (int i = 0; i < (int)lanes.size(); ++i) if (lanes[i].link) L.push_back(i);
    for (int i : L) for (int j : L) {
      if (i == j || lanes[i].src == lanes[j].src) continue;
      auto &A = lanes[i], &B = lanes[j];
      if (std::hypot(A.path.p[0].x-B.path.p[0].x, A.path.p[0].y-B.path.p[0].y) > 45) continue;
      bool hit = A.dst == B.dst;
      for (auto &p : A.path.p) { if (hit) break; for (auto &q : B.path.p) if (std::hypot(p.x-q.x, p.y-q.y) < 1.9) { hit = true; break; } }
      if (!hit) continue;
      A.cross.push_back(j);
      if (B.rank > A.rank || (B.rank == A.rank && right_of(A, B, i, j))) A.rivals.push_back(j);
    }
    // cada rotonda es un anillo con aforo: si se llena, nadie puede salir y se bloquea
    for (int i = 0; i < (int)lanes.size(); ++i) if (lanes[i].rb && lanes[i].ring < 0) {
      int id = capacity.size(); double len = 0; std::vector<int> todo{i}; lanes[i].ring = id;
      while (!todo.empty()) {
        int q = todo.back(); todo.pop_back(); len += lanes[q].path.len();
        for (int j = 0; j < (int)lanes.size(); ++j) if (lanes[j].rb && lanes[j].ring < 0 && (std::count(lanes[q].next.begin(), lanes[q].next.end(), j) || std::count(lanes[j].next.begin(), lanes[j].next.end(), q))) { lanes[j].ring = id; todo.push_back(j); }
      }
      capacity.push_back(std::max(2, int(len/17)));
    }
    busy.assign(zebras.size(), 0);
    return true;
  }
  static bool right_of(const Lane &a, const Lane &b, int i, int j) {   // a igualdad de rango, prioridad a la derecha
    auto h = [](const Lane &l) { return std::atan2(l.path.p[1].y-l.path.p[0].y, l.path.p[1].x-l.path.p[0].x); };
    double d = std::remainder(h(b)-h(a), 2*kPi);
    if (std::abs(d) < .35 || std::abs(d) > 2.8) return j < i;
    return d > 0;
  }

  // ---- semaforos
  // Cada cruce lleva su reloj de fase q. Forzar un estado no salta: adelanta la fase (con ambar, parpadeo y despeje) y la retiene ahi.
  double lit = 0;
  void signals() {
    double dt = t-lit; lit = t;
    for (auto &g : groups) {
      double a = g.vg, b = a+g.am, c = b+g.ar, d = c+g.pg, e = d+g.pb, cyc = e+g.ar;
      if (g.q < 0) g.q = std::fmod(g.off, cyc);
      g.q = std::fmod(g.q+dt, cyc);
      bool blink = std::fmod(t, 1.) < .5, hold = false;
      if (g.master >= 0) { auto &m = groups[g.master]; g.q = std::fmod(m.q+cyc/2, cyc); hold = m.hold; }   // calle que se cruza: mismo reloj, medio ciclo despues
      if (!enabled) { g.veh = blink ? 1 : 3; g.ped = 3; g.remaining = 0; continue; }
      if (g.master < 0 && g.force == 0) { if (g.q < a) { g.q = 0; hold = true; } else if (g.q >= c && g.q < d) g.q = d; }
      if (g.master < 0 && g.force == 1) { if (g.q < a) g.q = a; else if (g.q >= c && g.q < d) { g.q = c; hold = true; } }
      g.hold = hold;
      g.veh = g.q < a ? 2 : g.q < b ? 1 : 0;
      g.ped = g.q < c ? 0 : g.q < d ? 1 : g.q < e ? (blink ? 1 : 2) : 0;
      g.remaining = hold ? kFar : g.q < c ? c-g.q : g.q < e ? e-g.q : cyc-g.q+c;
    }
  }
  bool signalled(int z) const { return enabled && zebras[z].group >= 0; }

  // ---- coches
  int pick(int lane) {   // al azar, con preferencia por las calles que llevan a los semaforos
    auto &n = lanes[lane].next; if (n.empty()) return -1; double sum = 0; for (int k : n) sum += pull[k];
    double r = u()*sum; for (int k : n) if ((r -= pull[k]) <= 0) return k;
    return n.back();
  }
  void attract() {
    pull.assign(lanes.size(), 1.); if (focus[2] <= 0) return;
    std::vector<double> d(lanes.size(), 1e9); std::vector<std::vector<int>> prev(lanes.size()); std::set<std::pair<double, int>> q;
    for (size_t i = 0; i < lanes.size(); ++i) { for (int k : lanes[i].next) prev[k].push_back(i); for (auto &s : lanes[i].stops) if (s.entry && signalled(s.zebra)) d[i] = 0; if (d[i] == 0) q.insert({0., (int)i}); }
    while (!q.empty()) { auto [c, i] = *q.begin(); q.erase(q.begin()); for (int p : prev[i]) if (double w = c+lanes[i].path.len(); w < d[p]) { q.erase({d[p], p}); d[p] = w; q.insert({w, p}); } }
    for (size_t i = 0; i < lanes.size(); ++i) pull[i] = 1+5*std::exp(-d[i]/300);
  }
  void plan(Car &c) {
    if (c.route.empty()) c.route.push_back(c.lane);
    double d = 0; for (int l : c.route) d += lanes[l].path.len();
    while (d-c.s < 90) { int n = pick(c.route.back()); if (n < 0) break; c.route.push_back(n); d += lanes[n].path.len(); }
  }
  bool room(int lane, double s, const Car *me, double gap) const {
    V3 p = lanes[lane].path.at(s);
    for (auto &c : cars) if (&c != me && !c.off && std::hypot(c.x-p.x, c.y-p.y) < gap) return false;
    for (auto &o : obs) if (std::hypot(o.x-p.x, o.y-p.y) < gap+o.r) return false;
    return true;
  }
  void place(Car &c) {
    // se orienta por los dos ejes, asi no gira de golpe en los vertices
    const Path *p = &lanes[c.lane].path; V3 m = p->at(c.s), a = ahead(c, 1.3), b = c.s >= 1.3 ? p->at(c.s-1.3) : m;
    c.x = m.x; c.y = m.y;
    if (std::hypot(a.x-b.x, a.y-b.y) > .5) { double h = std::atan2(a.y-b.y, a.x-b.x); c.yaw = c.v < 0 ? h : c.yaw+std::clamp(std::remainder(h-c.yaw, 2*kPi), -.12, .12); }
  }
  V3 ahead(const Car &c, double d) const {
    double q = c.s+d;
    for (int l : c.route) { double n = lanes[l].path.len(); if (q <= n) return lanes[l].path.at(q); q -= n; }
    return lanes[c.route.back()].path.p.back();
  }
  static double idm(double v, double v0, double gap, double dv) {
    const double a = 1.7, b = 2.3, s0 = 2.0, T = 1.25;
    double r = a*(1-std::pow(v/std::max(v0, .5), 4));
    if (gap < 200) { double s = s0+std::max(0., v*T+v*dv/(2*std::sqrt(a*b))); r -= a*s*s/std::max(.04, gap*gap); }
    return r;
  }
  double drive(Car &c, int self) {
    double acc = 1.7, base = -c.s; bool blocked = false;
    auto brake = [&](double gap, double v) { acc = std::min(acc, idm(c.v, 14, std::max(gap, .05), c.v-v)); };
    auto &L0 = lanes[c.lane]; double v0 = L0.vmax[L0.path.seg(c.s)];
    acc = std::min(acc, idm(c.v, v0, kFar, 0));
    for (size_t k = 0; k < c.route.size() && base < 75; ++k) {
      auto &l = lanes[c.route[k]];
      for (size_t i = 0; i < l.vmax.size(); i += 2) {   // frena antes de las curvas
        double d = base+l.path.s[i]; if (d <= 0 || d > 45) continue;
        double need = (c.v*c.v-l.vmax[i]*l.vmax[i])/(2*d); if (need > 1.2) acc = std::min(acc, -need);
      }
      for (size_t j = 0; j < cars.size(); ++j) {
        auto &o = cars[j]; if ((int)j == self || o.off || o.lane != c.route[k]) continue;
        double d = base+o.s; if (d > .01 || (std::abs(d) <= .01 && (int)j < self)) brake(d-kCar-.1, o.v);
      }
      for (auto &s : l.stops) {
        double d = base+s.s-1.4-kCar/2;   // el morro se detiene 1,4 m antes de la cebra
        if (d < -1.2 || d > 70) continue;
        bool stop = false, must = busy[s.zebra] == 2 || (busy[s.zebra] && c.pass != s.zebra);
        if (d < 6 && busy[s.zebra] && busy[s.zebra] != 2 && c.still > (busy[s.zebra] == 1 ? 4 : 10)) c.pass = s.zebra;
        double soft = c.v*c.v/(2*std::max(d, .1));
        if (s.entry && signalled(s.zebra)) { int q = groups[zebras[s.zebra].group].veh; stop = q == 0 || (q == 1 && soft < 3.2); if (q == 0 && soft > 7) stop = false; }
        if (must && soft < 7) stop = true;
        if (stop) { brake(std::max(d, 0.)+1.9, 0); if (d > .5) blocked = true; }
      }
      // cruces: hay que reservar el enlace antes de entrar; quien tiene la reserva pasa y los demas esperan
      if (l.link && base > 0 && !blocked) {
        int id = c.route[k];
        if (std::none_of(c.grant.begin(), c.grant.end(), [&](const Grant &g) { return g.id == id; })) {
          double need = c.v*c.v/(2*1.8)+kCar/2+7;
          bool ok = false;
          if (base < need) {
            ok = !held(l, self) && ring_room(l, self) && (c.still > 25 || exit_room(k, c, self)) && (c.wait > 9+self%5 || !conflict(l, self));
            if (ok) c.grant.push_back({id, 0});
          }
          if (!ok) { brake(std::max(.1, base-kCar/2)+1.7, 0); blocked = true; }
        }
      }
      base += l.path.len();
    }
    // cualquier cosa delante en la trayectoria: otros coches cruzados, robot, peatones
    double reach = std::min(40., 7+c.v*c.v/3.5);
    for (double d = 1; d < reach; d += 1.) {
      V3 p = ahead(c, d); bool hit = false; double ov = 0;
      for (size_t j = 0; j < cars.size() && !hit; ++j) if ((int)j != self && !cars[j].off) {
        auto &o = cars[j]; if (std::abs(o.x-p.x) > 5 || std::abs(o.y-p.y) > 5) continue;
        double dx = p.x-o.x, dy = p.y-o.y, a = dx*std::cos(o.yaw)+dy*std::sin(o.yaw), b = -dx*std::sin(o.yaw)+dy*std::cos(o.yaw);
        double ang = std::cos(o.yaw-c.yaw);
        if (std::abs(a) < 2.4 && std::abs(b) < (ang < -.6 ? 1.45 : 1.75)) {
          V3 q{o.x, o.y, 0}; double fx = std::cos(c.yaw)*(q.x-c.x)+std::sin(c.yaw)*(q.y-c.y);
          bool mine = c.still > 7 && self < (int)j && d > 2.6 && std::abs(b) > 1.3;   // deshace bloqueos mutuos
          if (fx > 0 && !mine) { hit = true; ov = std::max(0., o.v*ang); }
        }
      }
      if (hit) { brake(d-kCar/2-.6, ov); break; }
      for (auto &o : obs) if (std::hypot(o.x-p.x, o.y-p.y) < 1.25+o.r) hit = true;
      for (auto &o : peds) if (!hit && std::abs(o.x-p.x) < 1.6 && std::hypot(o.x-p.x, o.y-p.y) < (o.v < .1 ? 1.15 : 1.45)) hit = true;
      if (hit) { brake(d-kCar/2-.8, 0); break; }
    }
    return std::clamp(acc, -8., 1.7);
  }
  bool held(const Lane &l, int self) const {
    for (size_t j = 0; j < cars.size(); ++j) if ((int)j != self && !cars[j].off)
      for (auto &g : cars[j].grant) if (std::find(l.cross.begin(), l.cross.end(), g.id) != l.cross.end()) return true;
    return false;
  }
  // no se entra en el cruce si no se puede salir de el
  bool exit_room(size_t k, const Car &c, int self) const {
    if (k+1 >= c.route.size()) return true;
    for (size_t j = 0; j < cars.size(); ++j) { auto &o = cars[j]; if ((int)j != self && !o.off && o.lane == c.route[k+1] && o.s < 2*kCar+1.5 && o.v < 1.0) return false; }
    return true;
  }
  bool ring_room(const Lane &l, int self) const {
    int r = l.dst >= 0 ? lanes[l.dst].ring : -1; if (r < 0 || (l.src >= 0 && lanes[l.src].ring == r)) return true;
    int n = 0;
    for (size_t j = 0; j < cars.size(); ++j) if ((int)j != self && !cars[j].off) {
      bool in = lanes[cars[j].lane].ring == r; for (auto &g : cars[j].grant) in = in || (g.left == 0 && lanes[g.id].dst >= 0 && lanes[lanes[g.id].dst].ring == r); n += in;
    }
    return n < capacity[r];
  }
  void release(Car &c, double moved) {   // la reserva se suelta cuando la cola del coche ha salido del cruce
    bool idle = c.blocked > 2.5 && !lanes[c.lane].link;   // parado antes de entrar: deja pasar a otros
    std::vector<Grant> keep;
    for (auto g : c.grant) {
      bool ahead_ = std::find(c.route.begin(), c.route.end(), g.id) != c.route.end();
      if (ahead_) { if (!idle || g.id == c.lane) keep.push_back(g); }
      else if ((g.left += moved) < kCar/2+1.2) keep.push_back({g.id, std::max(g.left, 1e-3)});
    }
    c.grant = keep; if (c.blocked > 3.5) c.blocked = 0;
  }
  bool faces_red(const Car &o) const {
    double b = -o.s; for (int l : o.route) { for (auto &s : lanes[l].stops) if (b+s.s > kCar/2 && b+s.s < 45 && s.entry && signalled(s.zebra) && groups[zebras[s.zebra].group].veh == 0) return true; b += lanes[l].path.len(); if (b > 45) break; }
    return false;
  }
  bool conflict(const Lane &l, int self) const {
    for (int r : l.rivals) {
      auto &b = lanes[r];
      for (size_t j = 0; j < cars.size(); ++j) {
        auto &o = cars[j]; if ((int)j == self || o.off) continue;
        if (o.lane == r) return true;
        if (faces_red(o)) continue;
        double q = -o.s;   // coche que va a tomar ese enlace
        for (size_t k = 0; k < o.route.size() && q < 45; ++k) { if (o.route[k] == r) { if (q < std::max(5., o.v*3.4) && o.v > .4) return true; break; } q += lanes[o.route[k]].path.len(); }
      }
      (void)b;
    }
    return false;
  }

  // ---- peatones
  V3 body(const Ped &p) const {
    const Path &q = walks[p.walk].path; V3 m = q.at(p.s), a = q.at(std::min(q.len(), p.s+.4)), b = q.at(std::max(0., p.s-.4));
    double h = std::atan2(a.y-b.y, a.x-b.x); if (p.dir < 0) h += kPi;
    return {m.x+std::sin(h)*p.side, m.y-std::cos(h)*p.side, m.z};
  }
  double toZebra(const Car &c, int z) const {
    double b = -c.s; for (int l : c.route) { for (auto &s : lanes[l].stops) if (s.zebra == z && b+s.s > -1) return b+s.s-kCar/2; b += lanes[l].path.len(); if (b > 60) break; } return kFar;
  }
  bool clear(int z, double need) const {
    if (signalled(z)) { auto &g = groups[zebras[z].group]; if (!(g.ped == 1 && g.remaining > need && g.remaining < kFar*2 && in_green(g))) return false; }
    for (auto &c : cars) {
      if (c.off) continue;
      double d = toZebra(c, z); if (d > 50) { if (inside(z, c.x, c.y, 2.3)) return false; continue; }
      if (c.v > .6 && c.v*c.v/(2*2.4) > d-2.2) return false;   // no le da tiempo a frenar con suavidad
    }
    return true;
  }
  bool in_green(const Group &g) const {
    double c = g.vg+g.am+g.ar; return g.q >= c && g.q < c+g.pg;
  }
  bool inside(int z, double x, double y, double m) const {
    auto &q = zebras[z]; double dx = x-q.x, dy = y-q.y; return std::abs(dx*q.dx+dy*q.dy) < 2+std::min(m, 1.)  && std::abs(-dx*q.dy+dy*q.dx) < q.w/2+m;
  }
  void walk(Ped &p, double dt) {
    auto &e = walks[p.walk]; double target = p.v0;
    p.gate = -1; p.free = std::max(0., p.free-p.v*dt);
    if (p.free <= 0) for (auto &g : e.gates) {
      double in = p.dir > 0 ? g.a : g.b, d = (in-p.s)*p.dir;
      if (d < -.05 || d > 1.4) continue;
      double span = 0, last = 0; bool ok = true; std::vector<int> zs;   // calzadas contiguas se cruzan de una vez
      for (auto &h : e.gates) { double a = ((p.dir > 0 ? h.a : h.b)-p.s)*p.dir, b = ((p.dir > 0 ? h.b : h.a)-p.s)*p.dir; if (a > -.05 && a < 24) { zs.push_back(h.zebra); last = std::max(last, b); } }
      span = last/p.v0; p.gate = g.zebra;
      for (int z : zs) ok = ok && clear(z, span*.95);
      if (p.wait < .7 && !signalled(g.zebra)) ok = false;
      if (d >= .85) break;
      if (!ok) { target = 0; p.wait += dt; } else if (ok) { p.wait = 0; p.free = last+.3; p.gate = -1; }
      break;
    }
    V3 me = body(p); double hx = std::cos(p.yaw), hy = std::sin(p.yaw); bool jam = false;
    auto front = [&](double x, double y, double r) { double dx = x-me.x, dy = y-me.y, f = dx*hx+dy*hy, l = -dx*hy+dy*hx; return f > 0 && f < .8+r && std::abs(l) < .33+r; };
    for (auto &o : obs) if (front(o.x, o.y, o.r)) jam = true;
    for (auto &o : peds) if (&o != &p && front(o.x, o.y, .22) && (std::cos(o.yaw-p.yaw) > 0 || &o < &p)) jam = true;
    if (jam) { target = std::min(target, .0); p.stuck += dt; if (p.stuck > 1.2) { p.side0 = std::clamp(p.side0+(p.side0 > .3 ? -1.3 : 1.1), -1.1, 1.1); p.stuck = .2; target = .4; } }
    else p.stuck = std::max(0., p.stuck-dt);
    bool car = false;
    if (p.free > 0) { V3 q0 = e.path.at(p.s), q1 = e.path.at(std::clamp(p.s+.5*p.dir, 0., e.path.len())); double m = std::hypot(q1.x-q0.x, q1.y-q0.y); if (m > .05) { hx = (q1.x-q0.x)/m; hy = (q1.y-q0.y)/m; } }
    for (auto &c : cars) if (!c.off) {   // no se mete debajo de un coche; si esta parado lo bordea y, si no cabe, se da la vuelta
      double dx = me.x+hx*.9-c.x, dy = me.y+hy*.9-c.y, a = dx*std::cos(c.yaw)+dy*std::sin(c.yaw), b = -dx*std::sin(c.yaw)+dy*std::cos(c.yaw);
      bool tight = c.v < .1 && p.byCar > 2;
      if (std::abs(a) < (tight ? 2.45 : 2.6) && std::abs(b) < (tight ? 1.1 : 1.3)) { target = 0; car = true; }
    }
    p.byCar = car ? p.byCar+dt : std::max(0., p.byCar-.3*dt);
    if (p.byCar > 5) { p.dir = -p.dir; p.side = -p.side; p.side0 = -p.side0; p.byCar = 0; p.free = std::max(p.free, 9.); }
    p.v += std::clamp(target-p.v, -3*dt, 1.5*dt); if (p.v < .02 && target == 0) p.v = 0;
    p.side += std::clamp(p.side0-p.side, -.5*dt, .5*dt);
    p.s += p.v*p.dir*dt; p.phase += p.v*dt;
    double L = e.path.len();
    if (p.s > L || p.s < 0) {
      double over = p.s > L ? p.s-L : -p.s; int node = p.dir > 0 ? e.b : e.a; std::vector<double> w; double sum = 0;
      for (int i : at[node]) { double q = i == p.walk ? .001 : walks[i].gates.empty() ? 1 : 2.5; w.push_back(q); sum += q; }
      double r = u()*sum; size_t k = 0; while (k+1 < w.size() && (r -= w[k]) > 0) ++k;
      int n = at[node][k]; p.dir = n == p.walk ? -p.dir : walks[n].a == node ? 1 : -1; p.walk = n; p.wait = 0;
      p.s = p.dir > 0 ? std::min(over, walks[n].path.len()) : std::max(0., walks[n].path.len()-over);
    }
    V3 q = body(p); double mx = q.x-p.x, my = q.y-p.y, m = std::hypot(mx, my);
    if (m > 1e-9) { double lim = (p.v+.55)*dt; if (m > lim && m < 3) { mx *= lim/m; my *= lim/m; } p.x += mx; p.y += my; }   // esquinas sin saltos
    p.z = q.z;
    const Path &pt = walks[p.walk].path; V3 a = pt.at(std::clamp(p.s+.5*p.dir, 0., pt.len())), b = pt.at(p.s); double h = std::atan2(a.y-b.y, a.x-b.x);
    if (std::hypot(a.x-b.x, a.y-b.y) > .05 && (p.v > .05 || p.free > 0)) p.yaw += std::clamp(std::remainder(h-p.yaw, 2*kPi), -2.8*dt, 2.8*dt);
  }

  void init(int nc, int np, unsigned seed) {
    rng.seed(seed); signals(); attract();
    for (int i = 0; i < nc && !inner.empty(); ++i) {
      Car c{}; c.kind = i;
      for (int k = 0; k < 400; ++k) {
        c.lane = inner[std::min<size_t>(inner.size()-1, u()*inner.size())]; auto &l = lanes[c.lane];
        if (u() > (l.rank+1)/5. || l.rb) continue;
        c.s = 4+u()*(l.path.len()-8); c.x = c.y = kFar; c.route.clear();
        bool z = false; for (auto &s : l.stops) if (s.s-c.s > -8 && s.s-c.s < 28) z = true;
        if (!z && room(c.lane, c.s, nullptr, 11)) break;
      }
      plan(c); c.v = -1; place(c); c.v = lanes[c.lane].v*.6; cars.push_back(c);
    }
    std::vector<double> w; double sum = 0;   // mas gente cerca de los semaforos y del centro del campus
    for (auto &e : walks) { auto &m = e.path.p[e.path.p.size()/2]; double q = e.path.len()*(std::hypot(m.x-focus[0], m.y-focus[1]) < (focus[2] > 0 ? focus[2] : 170) ? 1.6 : .5); for (auto &z : zebras) if (z.group >= 0 && std::hypot(z.x-m.x, z.y-m.y) < 45) { q *= 4; break; } if (!e.gates.empty()) q = 0; w.push_back(q); sum += q; }
    for (int i = 0; i < np && sum > 0; ++i) {
      Ped p{}; double r = u()*sum; size_t k = 0; while (k+1 < w.size() && (r -= w[k]) > 0) ++k;
      p.walk = k; p.dir = u() < .5 ? 1 : -1; p.s = u()*walks[k].path.len(); p.v0 = p.v = 1.05+u()*.4; p.side = p.side0 = .25+u()*.55; p.phase = u()*10; p.kind = i;
      const Path &q = walks[k].path; V3 a = q.at(std::min(q.len(), p.s+.5)), b = q.at(std::max(0., p.s-.5)); p.yaw = std::atan2(a.y-b.y, a.x-b.x)+(p.dir < 0 ? kPi : 0);
      V3 m = body(p); p.x = m.x; p.y = m.y; p.z = m.z; peds.push_back(p);
    }
  }
  void tick(double dt) {
    t += dt; signals();
    for (size_t z = 0; z < zebras.size(); ++z) {
      busy[z] = 0;   // 2: alguien dentro; 1: un peaton espera; 3: un robot espera en el borde
      for (auto &o : obs) if (inside(z, o.x, o.y, .1)) busy[z] = 2; else if (!busy[z] && !signalled(z) && inside(z, o.x, o.y, 1.4)) busy[z] = 3;
      for (auto &p : peds) if (busy[z] != 2) { if (inside(z, p.x, p.y, -.1)) busy[z] = 2; else if (!busy[z] && p.gate == (int)z && !signalled(z) && p.wait > 0) busy[z] = 1; }
    }
    std::vector<double> a(cars.size());
    for (size_t i = 0; i < cars.size(); ++i) a[i] = cars[i].off ? 0 : drive(cars[i], i);
    for (size_t i = 0; i < cars.size(); ++i) {
      auto &c = cars[i];
      if (c.off) {   // reaparece por un borde del mapa
        if ((c.respawn -= dt) > 0 || sources.empty()) continue;
        int l = sources[std::min<size_t>(sources.size()-1, u()*sources.size())];
        if (!room(l, 2.5, &c, 16)) { c.respawn = .5; continue; }
        c.off = false; c.lane = l; c.s = 2.5; c.route.clear(); plan(c); c.v = -1; place(c); c.v = lanes[l].v*.7; c.a = 0; c.wait = c.blocked = c.still = 0; continue;
      }
      c.a += std::clamp(a[i]-c.a, -14*dt, 5*dt); if (a[i] < -4) c.a = a[i];
      c.v = std::max(0., c.v+c.a*dt); c.s += c.v*dt;
      bool still = c.v < .2; c.blocked = still ? c.blocked+dt : 0; c.still = still ? c.still+dt : 0;
      // la espera solo cuenta para el ceda: un rojo no da derecho a colarse
      bool red = false; double b = -c.s; for (int l : c.route) { for (auto &s : lanes[l].stops) if (b+s.s > 0 && b+s.s < 12 && (busy[s.zebra] || (s.entry && signalled(s.zebra) && groups[zebras[s.zebra].group].veh != 2))) red = true; b += lanes[l].path.len(); if (b > 12) break; }
      // atasco sin salida (muy raro): si no hay rojo, peatones ni robots cerca, se retira y vuelve por un borde
      if (c.still > 60 && !red) { bool near = false; for (auto &o : obs) near = near || std::hypot(o.x-c.x, o.y-c.y) < 30; if (!near) { c.off = true; c.respawn = 2; c.x = c.y = -5000; c.grant.clear(); ++rescued; continue; } }
      c.wait = still && !red ? c.wait+dt : (c.v > 2 || red) ? 0 : c.wait;
      while (c.s > lanes[c.lane].path.len()) {
        c.s -= lanes[c.lane].path.len();
        if (c.route.size() < 2) { c.off = true; c.respawn = 1+u()*5; c.x = c.y = -5000; break; }
        c.route.erase(c.route.begin()); c.lane = c.route.front();
      }
      if (c.off) c.grant.clear(); else { plan(c); place(c); release(c, c.v*dt); }
    }
    for (auto &p : peds) walk(p, dt);
  }
};

extern "C" {
CampusTraffic *ct_create(const char *f, int cars, int peds, unsigned seed) { auto *c = new CampusTraffic; if (!c->load(f)) { delete c; return nullptr; } c->init(cars, peds, seed); return c; }
void ct_destroy(CampusTraffic *c) { delete c; }
void ct_step(CampusTraffic *c, double dt) { dt = std::clamp(dt, 0., 5.); while (dt > 1e-9) { double h = std::min(dt, .04); c->tick(h); dt -= h; } }
double ct_time(const CampusTraffic *c) { return c->t; }
int ct_cars(const CampusTraffic *c, CtCar *o, int m) {
  int n = std::min<int>(m, c->cars.size());
  for (int i = 0; i < n; ++i) { auto &q = c->cars[i]; if (q.off) { o[i] = {-5000, -5000, -50, 0, 0, 0, 0, q.kind}; continue; }
    V3 m0 = c->lanes[q.lane].path.at(q.s), a = c->ahead(q, 1.3); double p = std::atan2(a.z-m0.z, 1.3);
    o[i] = {q.x, q.y, m0.z, q.yaw, std::clamp(-p, -.15, .15), q.v, q.a < -.6 || q.v < .1, q.kind}; }
  return n;
}
int ct_peds(const CampusTraffic *c, CtPed *o, int m) { int n = std::min<int>(m, c->peds.size()); for (int i = 0; i < n; ++i) { auto &p = c->peds[i]; o[i] = {p.x, p.y, p.z, p.yaw, p.phase, p.v, p.v > .12, p.kind}; } return n; }
int ct_signals(const CampusTraffic *c, CtSignal *o, int m) { int n = std::min<int>(m, c->groups.size()); for (int i = 0; i < n; ++i) o[i] = {c->groups[i].veh, c->groups[i].ped, c->groups[i].remaining}; return n; }
const char *ct_signal_name(const CampusTraffic *c, int g) { return g >= 0 && g < (int)c->groups.size() ? c->groups[g].name.c_str() : ""; }
void ct_set_obstacles(CampusTraffic *c, const double *v, int n) { c->obs.clear(); for (int i = 0; i < n; ++i) c->obs.push_back({v[3*i], v[3*i+1], v[3*i+2]}); }
void ct_force_signal(CampusTraffic *c, int g, int m) {   // en un cruce de dos calles, abrir una es cerrar la otra
  if (g < 0 || g >= (int)c->groups.size()) return;
  if (int k = c->groups[g].master; k >= 0) { g = k; m = m < 0 ? m : 1-m; }
  c->groups[g].force = m;
}
int ct_rescued(const CampusTraffic *c) { return c->rescued; }
int ct_car_lane(const CampusTraffic *c, int i) { return c->cars[i].lane; }
void ct_enable_signals(CampusTraffic *c, int on) { c->enabled = on; }
}

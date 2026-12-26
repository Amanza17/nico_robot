// Mueve semaforos, coches y peatones del campus con el motor comun (engine/campus_traffic.cpp).
//   gz topic -e -t /campus/traffic_lights
//   gz topic -t /campus/force_signal -m gz.msgs.StringMsg -p 'data: "molino_entrada_campus peatones"'   (o vehiculos | auto)
#include <dlfcn.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include "../../engine/campus_traffic.h"

using namespace gz;
using namespace sim;

namespace loranca {
static void here() {}
class Traffic : public System, public ISystemConfigure, public ISystemPreUpdate {
  struct Look { double stride, cycle, idle; };
  struct Lamp { Entity visual; int group; bool ped; int colour; int shown = -1; math::Pose3d pose; };
  CampusTraffic *core{nullptr}; double period{.02}, last{-1}, said{-1}; std::vector<Look> looks; std::vector<Entity> cars, people; std::vector<Lamp> lamps; bool ready{false};
  std::vector<CtCar> c; std::vector<CtPed> p; std::vector<CtSignal> s; std::string state; transport::Node node; transport::Node::Publisher pub; std::mutex lock; std::vector<std::string> orders; std::set<Entity> mine;

 public:
  ~Traffic() override { if (core) ct_destroy(core); }

  void Configure(const Entity &world, const std::shared_ptr<const sdf::Element> &sdf, EntityComponentManager &ecm, EventManager &) override {
    auto cfg = sdf->Clone(); std::filesystem::path net = cfg->Get<std::string>("red");
    if (net.is_relative()) {   // junto al mundo o, si no se conoce su ruta, junto a este plugin (gazebo/plugin/build)
      Dl_info lib{}; dladdr(reinterpret_cast<void *>(&here), &lib);
      for (auto base : {std::filesystem::path(sdf->FilePath()).parent_path(), std::filesystem::path(lib.dli_fname ? lib.dli_fname : "").parent_path()/"../.."})
        if (std::filesystem::exists(base/net)) { net = std::filesystem::canonical(base/net); break; }
    }
    int nc = cfg->Get<int>("coches", 30).first, np = cfg->Get<int>("peatones", 20).first; period = 1./cfg->Get<double>("hz", 50).first;
    for (auto e = cfg->HasElement("persona") ? cfg->GetElement("persona") : nullptr; e; e = e->GetNextElement("persona")) looks.push_back({attr(e, "zancada"), attr(e, "ciclo"), attr(e, "parado")});
    core = ct_create(net.c_str(), nc, np, cfg->Get<int>("semilla", 7).first);
    if (!core) { gzerr << "[loranca] no se pudo leer la red de trafico " << net << std::endl; return; }
    c.resize(nc); p.resize(np); s.resize(32); s.resize(ct_signals(core, s.data(), 32));
    pub = node.Advertise<msgs::StringMsg>("/campus/traffic_lights");
    node.Subscribe("/campus/force_signal", &Traffic::OnOrder, this);
    gzmsg << "[loranca] trafico listo: " << nc << " coches, " << np << " peatones, " << s.size() << " cruces con semaforo" << std::endl;
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (!core || info.paused) return;
    if (!ready) Find(ecm);
    double now = std::chrono::duration<double>(info.simTime).count();
    if (last >= 0 && now < last) last = now;   // reinicio del mundo
    if (last >= 0 && now-last < period-1e-6) return;
    double dt = last < 0 ? period : now-last; last = now;
    { std::lock_guard<std::mutex> g(lock); for (auto &o : orders) Order(o); orders.clear(); }
    std::vector<double> obs;   // cualquier modelo movil que no sea del trafico es un robot u obstaculo
    ecm.Each<components::Model, components::Pose, components::Static, components::ParentEntity>([&](const Entity &e, const components::Model *, const components::Pose *q, const components::Static *st, const components::ParentEntity *par) {
      if (!st->Data() && !mine.count(e) && ecm.Component<components::World>(par->Data())) { obs.push_back(q->Data().X()); obs.push_back(q->Data().Y()); obs.push_back(.4); }
      return true; });
    ct_set_obstacles(core, obs.data(), obs.size()/3); ct_step(core, dt);
    ct_cars(core, c.data(), c.size()); ct_peds(core, p.data(), p.size()); ct_signals(core, s.data(), s.size());
    for (size_t i = 0; i < cars.size() && i < c.size(); ++i) if (cars[i]) {
      math::Pose3d q = c[i].x < -4000 ? math::Pose3d(-900.-6*i, -950, -30, 0, 0, 0) : math::Pose3d(c[i].x, c[i].y, c[i].z, 0, c[i].pitch, c[i].yaw);
      ecm.SetComponentData<components::WorldPoseCmd>(cars[i], q); ecm.SetChanged(cars[i], components::WorldPoseCmd::typeId, ComponentState::OneTimeChange);
    }
    for (size_t i = 0; i < people.size() && i < p.size(); ++i) if (people[i]) {
      auto &k = looks[i % looks.size()]; double u = p[i].walking ? std::fmod(p[i].phase/k.stride, 1.)*k.cycle : k.idle;
      ecm.SetComponentData<components::TrajectoryPose>(people[i], math::Pose3d(p[i].x, p[i].y, p[i].z, 0, 0, p[i].yaw)); ecm.SetChanged(people[i], components::TrajectoryPose::typeId, ComponentState::OneTimeChange);
      *ecm.Component<components::AnimationTime>(people[i]) = components::AnimationTime(std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(u))); ecm.SetChanged(people[i], components::AnimationTime::typeId, ComponentState::OneTimeChange);
    }
    for (auto &l : lamps) {
      auto &g = s[l.group]; int on = l.ped ? g.ped == l.colour : g.vehicle == l.colour;
      if (on == l.shown) continue;
      l.shown = on; auto q = l.pose; q.Pos().X() = on ? .068 : -.02;
      ecm.SetComponentData<components::Pose>(l.visual, q); ecm.SetChanged(l.visual, components::Pose::typeId, ComponentState::OneTimeChange);
    }
    std::ostringstream o; static const char *V[] = {"rojo", "ambar", "verde", "apagado"}, *P[] = {"rojo", "verde", "verde_parpadeo", "apagado"};
    for (size_t i = 0; i < s.size(); ++i) o << (i ? "," : "{") << "\"" << ct_signal_name(core, i) << "\":{\"vehiculos\":\"" << V[s[i].vehicle] << "\",\"peatones\":\"" << P[s[i].ped] << "\"}";
    o << "}";
    if (o.str() != state || now-said > .5) { state = o.str(); said = now; msgs::StringMsg m; m.set_data(state); pub.Publish(m); }
  }

 private:
  static double attr(const sdf::ElementPtr &e, const char *k) { double v = 1; if (auto a = e->GetAttribute(k)) a->Get(v); else return v; if (v == 0) v = std::stod(e->GetAttribute(k)->GetAsString()); return v; }
  void OnOrder(const msgs::StringMsg &m) { std::lock_guard<std::mutex> g(lock); orders.push_back(m.data()); }
  void Order(const std::string &t) {
    std::istringstream i(t); std::string n, w; i >> n >> w; int mode = w == "peatones" ? 1 : w == "vehiculos" ? 0 : -1;
    for (size_t k = s.size(); k-- > 0;) if (n == "todos" || n == ct_signal_name(core, k)) ct_force_signal(core, k, mode);   // al reves: con 'todos' manda la primera calle de cada cruce
  }
  void Find(EntityComponentManager &ecm) {
    cars.assign(c.size(), 0); people.assign(p.size(), 0); bool all = true;
    ecm.Each<components::Model, components::Name>([&](const Entity &e, const components::Model *, const components::Name *n) { unsigned i; if (std::sscanf(n->Data().c_str(), "coche_%u", &i) == 1 && i < cars.size()) { cars[i] = e; mine.insert(e); } return true; });
    ecm.Each<components::Actor, components::Name>([&](const Entity &e, const components::Actor *, const components::Name *n) { unsigned i; if (std::sscanf(n->Data().c_str(), "persona_%u", &i) == 1 && i < people.size()) people[i] = e; return true; });
    lamps.clear();
    ecm.Each<components::Visual, components::Name, components::Pose, components::ParentEntity>([&](const Entity &e, const components::Visual *, const components::Name *n, const components::Pose *q, const components::ParentEntity *par) {
      const std::string &t = n->Data(); if (t.rfind("on_", 0)) return true;
      auto *link = ecm.Component<components::ParentEntity>(par->Data()); auto *model = link ? ecm.Component<components::Name>(link->Data()) : nullptr; int g;
      if (!model || std::sscanf(model->Data().c_str(), "semaforo_g%d", &g) != 1) return true;
      bool ped = t.find("_ped_") != std::string::npos; int col = t.find("red") != std::string::npos ? 0 : t.find("amber") != std::string::npos ? 1 : ped ? 1 : 2;
      lamps.push_back({e, g, ped, col, -1, q->Data()}); return true; });
    for (auto e : cars) all = all && e;
    for (auto e : people) { all = all && e; if (!e) continue;
      ecm.SetComponentData<components::AnimationName>(e, "walk"); ecm.SetChanged(e, components::AnimationName::typeId, ComponentState::OneTimeChange);
      ecm.CreateComponent(e, components::AnimationTime(std::chrono::steady_clock::duration{0})); ecm.SetComponentData<components::TrajectoryPose>(e, math::Pose3d::Zero); }
    ready = all;
    gzmsg << "[loranca] encontrados " << cars.size() << " coches, " << people.size() << " personas, " << lamps.size() << " lentes" << std::endl;
  }
};
}  // namespace loranca
GZ_ADD_PLUGIN(loranca::Traffic, System, loranca::Traffic::ISystemConfigure, loranca::Traffic::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(loranca::Traffic, "loranca::Traffic")

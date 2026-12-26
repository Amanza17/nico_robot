# Anillo, parada de emergencia y modo pseudo-guiado

`motion_control.launch.py` arranca el anillo (`joy_node`), `motion_gate.py`,
`pseudo_guided.py` y, con `crossings:=true`, los nodos de cruces. Lo incluyen todos los
lanzadores de navegación, así que normalmente no hay que lanzarlo aparte:

| Lanzador | Uso | Cruces |
|---|---|---|
| `go2_isaac_nav2.launch.py` | Interior con Nav2 | no (`crossings:=true` los activa) |
| `go2_isaac_easynav.launch.py` | Interior con EasyNav | no |
| `supervised_navigation.launch.py` | Nav2 + cruces | sí |
| `debug_outdoor_route.launch.py` | Rutas exteriores | sí |
| `robot_nico_outdoor.launch.py` | Nico completo en exterior | sí, y exige el anillo |

**`motion_gate` es el único nodo que publica en `/cmd_vel`.** Nav2 publica en
`/nico/cmd_vel_nav`. No lances teleop u otro nodo que escriba en `/cmd_vel`: se saltaría la
parada de emergencia.

## Botones

| Control | Función |
|---|---|
| Círculo o back | Parada de emergencia. Volver a pulsar **no** reanuda |
| A | Reanudar tras una parada / confirmar que se quiere cruzar |
| B | Entrar o salir del modo pseudo-guiado |
| C | Cancelar el destino |
| D | Decir en qué estado está Nico |
| Joystick | Dirección en modo pseudo-guiado |

La calibración y las funciones están en `config/ring_joystick.yaml`. Si el anillo se ha usado y
se pierde la conexión, Nico se para y no reanuda hasta pulsar A. Con `require_ring:=true` no se
mueve sin anillo.

## Modo pseudo-guiado

Se mantiene el joystick en la dirección deseada. `pseudo_guided` fija el rumbo respecto a la
orientación del robot en ese momento, elige en el costmap local el punto libre más avanzado que no
se desvíe más de 45° y manda objetivos cortos a Nav2, que esquiva obstáculos. Al soltar, se para.
Abajo significa darse la vuelta. Velocidad máxima 0,4 m/s (`guided_max_speed`).

## Sin el anillo

```bash
ros2 topic pub --once /nico/control std_msgs/msg/String "{data: stop}"   # confirm|mode|cancel|describe
ros2 topic echo /nico/motion/state     # propietario, límite activo y motivo
```

## Topics

- `/nico/motion/owner` (`auto|guided|none`, retenido): quién puede mover el robot. Los nodos del
  BT y el servidor de rutas cancelan su objetivo de Nav2 cuando no es `auto` y lo reenvían después.
- `/nico/motion/cancel`: la persona ha cancelado la misión; `CancelGuard` termina el árbol.
- `/nico/ring/event`, `/nico/ring/direction`: eventos y dirección ya interpretados.

El filtro final usa el LiDAR para frenar ante una colisión prevista. Una nube vacía cuenta como
LiDAR perdido. No es un sistema de seguridad certificado.

## Pruebas

```bash
cd src/robot_nico/tests
python3 test_motion_core.py
ROS_DOMAIN_ID=60 python3 check_closed_loop.py estop     # guided | crossing | search
ROS_DOMAIN_ID=61 python3 check_outdoor_mission.py
```

Usan Nav2, los árboles y los nodos reales con un robot cinemático y un LiDAR simulado, sin física.
Usa dominios por debajo de 101: por encima, los puertos de DDS chocan con los efímeros de Linux.

Si Nav2 no llega a activarse de vez en cuando, comprueba si el sistema descarta paquetes UDP
(`RcvbufErrors` en `/proc/net/snmp`). El búfer por defecto es pequeño para tantos nodos:

```bash
sudo sysctl -w net.core.rmem_max=8388608 net.core.rmem_default=8388608
```

## Modo paso de cebra

En la ruta exterior (`dummy_guide.xml`, `debug_outdoor_route.xml`), `CrosswalkInterrupt` pausa la navegación al detectar un
cruce y ejecuta `behaviors/crosswalk_mode.xml`. Los umbrales se cambian en ese XML, sin compilar.

- `/nico/crossing/status`: fase, motivos, quién decide (`decider`) y medidas (`facts`).
- `/nico/crossing/decision`: respuesta del árbol (`wait` con motivo, `offer` o `go`).
- El supervisor veta siempre con rojo, parpadeo, luces contradictorias o un vehículo. Sin árbol durante 1 s, decide él.
- `config/crossing.yaml`: con `require_fresh_green: true` solo cruza con semáforo si ha visto empezar el verde. Por
  defecto, `false`. `learn_green` sigue siendo un parámetro del supervisor.

Pruebas, sin Isaac: `check_closed_loop.py crosswalk` y `check_outdoor_mission.py crossing`.

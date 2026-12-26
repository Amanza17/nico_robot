# Prueba de localizacion exterior

Con Isaac Sim en Play y publicando `/clock` y TF `World -> base`:

```bash
source ~/nico_robot/ros2_ws/install/setup.bash
ros2 launch robot_nico outdoor_localization.launch.py
```

El launcher no lanza Nav2 ni carga mapas. Crea sensores sinteticos desde TF,
GPS emulado, EKF local, EKF global y navsat_transform. No hace falta lanzar otro
gps_emulator o tf_to_odom para esta prueba. El adaptador calcula velocidades en
el frame del cuerpo y una orientacion IMU con referencia ENU.

La simulacion presupone World X=este, Y=norte, Z=arriba. La orientacion de Isaac
sirve como rumbo absoluto solo bajo esa convencion. GPS, odometria e IMU
proceden de la misma verdad simulada: verifica integracion, no precision con
ruido real ni independencia de sensores.

## Referencia geografica

La primera posicion recibida corresponde al origen GPS configurado. Por defecto
es Loranca: latitud 40.298871, longitud -3.837774. Para probar en Soria:

```bash
ros2 launch robot_nico outdoor_localization.launch.py \
  origin_latitude:=41.7632 origin_longitude:=-2.4649
```

No se debe cambiar esa referencia ni reiniciar los localizadores al cambiar de
mapa durante una navegacion. Para futuros mapas UTM, comprobar la misma zona y
hemisferio que el GeoTIFF generado. `outdoor_map` es un frame local, no UTM:
`navsat_transform` publica su relacion con `utm`. No renombrar el frame de un
mapa UTM a `outdoor_map` sin transformar su origen. Esta prueba no conecta aun
los mapas con Nav2.

## Salidas

TF aislada de la cadena de Isaac:

```text
utm -> outdoor_map -> outdoor_odom -> outdoor_base -> outdoor_gps
```

- `/outdoor/odometry/local`: EKF continuo, sin correcciones GPS.
- `/outdoor/odometry/global`: EKF que incorpora GPS convertido.
- `/outdoor/odometry/gps`: GPS convertido a coordenadas de outdoor_map.
- `/outdoor/gps/fix`: GPS sintetico usado en esta prueba.
- `/outdoor/gps/location`: Point GPS, x=longitud, y=latitud.
- `/outdoor/gps/filtered`: estimacion global convertida de nuevo a GPS.

```bash
ros2 topic echo /outdoor/odometry/global --once
ros2 topic echo /outdoor/odometry/gps --once
ros2 run tf2_ros tf2_echo utm outdoor_base
```

## Sensores externos

`simulate_sensors:=false` desactiva el adaptador, el GPS emulado y el montaje
estatico de GPS. Configurar `odom_topic`, `imu_topic`, `gps_topic`, `base_frame`,
`odom_frame` y `map_frame` segun sus mensajes y TF. Deben existir los extrinsecos
de IMU y antena GPS; no publicar dos transformaciones para la misma base.
El YAML usa velocidad vx/vy de odometria y yaw absoluto de IMU. Para un robot real
hay que revisar covarianzas, referencia ENU, declinacion y yaw_offset. No usar
rumbo relativo integrado como si fuese un rumbo absoluto.

`use_sim_time:=false` permite probar con tiempo real. En modo simulado, si falta
`/clock` o Isaac esta pausado, los filtros no avanzan.

## Verificacion

```bash
source install/setup.bash
ROS_DOMAIN_ID=174 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 src/robot_nico/tests/check_outdoor_localization.py
```

Arranca el launcher con los EKF y navsat instalados, genera una TF de prueba,
comprueba cuatro topics de odometria, velocidades en el frame del cuerpo y
la cadena UTM. Detiene sus procesos al terminar.
# Origen GPS de la simulacion

El launcher espera el primer Point valido de `/gps_location`: x=longitud,
y=latitud, z=altitud. Lo asocia a la primera odometria recibida despues y no
vuelve a cambiar el origen con mensajes posteriores. Mantener el robot parado
durante esta inicializacion. La salida sigue siendo `/outdoor/gps/location`.
Publicar el GPS inicial despues de arrancar (o mantener su publicador activo).
Reiniciar localizacion y Nav2 si cambia el lugar inicial. Para usar coordenadas
fijas manuales, pasar `origin_gps_topic:=''` junto a origin_latitude/longitude.

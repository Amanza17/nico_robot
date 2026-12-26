# Estado del proyecto

Diciembre de 2026. **En una frase:** en simulación, Nico va solo por la acera hasta un destino pedido por voz, cruza por los pasos y pide
permiso antes de cada cruce. **Nada se ha probado todavía en el robot real.**

## Modos

| Modo | Qué hace | Estado en simulación |
|---|---|---|
| Guiado | Va solo hasta el destino | Viaje completo a la farmacia |
| Pseudo-guiado | La persona marca la dirección con el anillo y él esquiva | Joystick simulado: 8 de 9 pruebas, y el giro hacia atrás 4 de 4 tras corregirlo |
| Búsqueda + guiado | Busca un objeto y guía hasta él | En Isaac Sim, 20 de 20 en la vivienda. En la calle, en Gazebo, las búsquedas acabaron en «no encontrado» |
| Detección | Dice qué objetos hay | Funciona con el detector local; Gemini no respondió en las pruebas |
| Descripción | Describe lo que ve | Igual que detección |
| Reposo | Se queda quieto | Funciona |

El entorno, interior o exterior, se elige al lanzar la voz (`entorno:=out` para exterior).

## Viaje a la farmacia (Gazebo, barrio de Loranca)

- 880 m andados y parada a 0,2 m del destino.
- **0 m de calzada fuera de los cruces.**
- Rodeó una acera cortada por un árbol cambiando de lado: unos 20 m más.
- Grabado en tres simulaciones, porque dos se cerraron por falta de memoria. No es un viaje seguido.
- La persona que pulsa A es simulada, y estaba activado `NICO_PERSON_DECIDES` (ver más abajo).

## Pruebas

| Prueba | Resultado |
|---|---|
| Unitarias de `robot_nico` | 294 pasan |
| Unitarias de `nico_gazebo` | 6 pasan |
| Unitarias del generador de mapas | 14 pasan |
| Bancos de cruces, sin simulador (8) | 8 pasan |
| Lectura de semáforos (212 imágenes) | 157 bien, 55 sin leer, **0 con el color equivocado** |

## Pendiente

- **Verde recién empezado.** En `ros2_ws/src/robot_nico/config/crossing.yaml`, `require_fresh_green: true` haría que Nico solo cruzara si ha
  visto empezar el verde. En el cruce de Loranca todavía no funciona: desde su sitio lee el verde pero no el rojo, y se queda esperando. Con
  `false`, el valor actual, en 2 de 4 cruces de prueba el verde se acabó cuando faltaban entre 1 y 1,5 m para la acera.
- **Pasos de cebra falsos.** Durante un viaje, Nico ignora una cebra si el mapa no tiene ninguna calzada a menos de 5 m. La regla acierta con el
  mapa real (3 falsas descartadas y 6 cruces buenos conservados), pero falta repetir el recorrido en Gazebo.
- **Robot real.** Hay que medir el montaje de la cámara, la frenada y la orientación del cuerpo. El orden de las pruebas está en
  [`real_robot.md`](../ros2_ws/src/robot_nico/docs/real_robot.md).

## Límites

- **Sin semáforo no ve lejos:** detecta coches a unos 10 m. Lo dice en voz alta y decide la persona. De serie, en una calle normal solo ofrece
  cruzar si un coche se ha parado; la variable `NICO_PERSON_DECIDES` permite ofrecerlo también cuando no detecta ninguno.
- **Calles que no están en OpenStreetMap:** Nico no se parará ante la cebra de una calle que el mapa no conozca.
- **Bordillos:** el detector solo se ha probado con LiDAR simulado. No ve como escalón los de menos de 9 cm, y apenas detecta escaleras hacia
  abajo.
- **Bajar a la calzada para rodear algo:** solo en calles residenciales de hasta 20 km/h, con bordillo de 12 cm como mucho y con permiso de la
  persona.
- **Semáforo tapado** por gente o árboles: espera. La persona puede pulsar C para no cruzar por ahí.
- **Memoria:** Gazebo y Nico necesitan entre 6 y 8 GB libres.

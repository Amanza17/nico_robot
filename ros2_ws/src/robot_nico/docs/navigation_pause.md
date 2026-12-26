# Pausa de rutas exteriores

Con el anillo no hace falta nada de esto: la parada de emergencia, los cruces y el modo
pseudo-guiado retienen la ruta a traves de /nico/motion/owner y despues continua en el mismo punto;
C la cancela. Lo siguiente es la pausa hablada, que sigue disponible por topic.

El servidor de debug_outdoor_route.launch.py escucha std_msgs/msg/String en
/nico/navigation/control. Solo procesa comandos durante la navegacion de una ruta.

```bash
ros2 topic pub --once /nico/navigation/control std_msgs/msg/String "{data: click}"
ros2 topic pub --once /nico/navigation/control std_msgs/msg/String "{data: parar}"
ros2 topic echo /nico/navigation/state
```

El primer click cancela el objetivo Nav2 y conserva el punto y mapa actuales.
Tras confirmar la cancelacion solicita el aviso por /tts_service, sin esperar
al servicio de voz. Otro click reenvia el destino y Nav2 vuelve a planificar.
Las pulsaciones separadas por menos de 0.5 segundos se ignoran.
Parar aborta la ruta sin enviar mas objetivos.
Tras el aviso TTS se realiza una peticion a /stt_service (SetBool, data=true).
Decir "parar" cancela la ruta. Silencio u otra respuesta mantienen la pausa;
no se repite la escucha. El boton reanuda incluso si el STT sigue pendiente;
las respuestas de una pausa anterior se descartan. Piper espera la duracion
del WAV antes de escuchar; otros TTS usan una espera estimada de 16 segundos.
Los objetivos enviados
directamente desde RViz no estan gestionados por este servidor.

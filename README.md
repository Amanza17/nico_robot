<h1 align="center">Nico</h1>

<p align="center">
  <b>Robot cuadrúpedo guía para personas ciegas</b><br>
  Trabajo Fin de Grado · Escuela de Ingeniería de Fuenlabrada, Universidad Rey Juan Carlos
</p>

<p align="center">
  <a href="https://github.com/Amanza17/nico_robot/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/Amanza17/nico_robot/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros">
  <img alt="Ubuntu 24.04" src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white">
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113">
  <a href="LICENSE"><img alt="Licencia Apache 2.0" src="https://img.shields.io/badge/licencia-Apache_2.0-blue"></a>
</p>

<p align="center">
  <img src="docs/img/cruce.webp" alt="Nico va por la acera, se para en un paso de cebra, espera a que un coche ceda el paso y cruza" width="840">
</p>

Nico es el software de un robot guía basado en el **Unitree Go2**. La persona le pide un destino por voz, y Nico la lleva andando por
la acera, esquiva obstáculos, busca los pasos de peatones y se para antes de cada cruce. **La decisión de cruzar es siempre de la
persona**, que lleva un anillo Bluetooth con el que confirma, cambia de modo o detiene al robot en cualquier momento.

> [!WARNING]
> Todo lo que se cuenta aquí está probado **en simulación**. Nico no se ha probado todavía en el robot físico y no debe usarse para guiar
> a una persona ciega en la calle.

## Qué sabe hacer

| Modo | Qué hace | Ejemplo |
|---|---|---|
| **Guiado** | Va solo hasta un destino, en interior o en la calle | «Llévame a la farmacia» |
| **Pseudo-guiado** | La persona marca la dirección con el anillo y Nico esquiva | «Pon el modo pseudo guiado» |
| **Búsqueda** | Busca un objeto y guía hasta él | «Busca un banco» |
| **Detección** | Dice qué objetos tiene delante | «¿Qué objetos tienes delante?» |
| **Descripción** | Describe la escena | «Descríbeme lo que ves» |

### Cómo cruza una calle

1. Se para en el bordillo y mira a los dos lados.
2. Con semáforo, solo ofrece cruzar si está en verde fijo.
3. Sin semáforo, espera a que un coche se pare para ceder el paso.
4. Avisa por voz y **espera a que la persona pulse el botón A**.

## Cómo funciona

```mermaid
flowchart TB
    voz["<b>Voz</b><br>«Oye, Nico» · transcripción<br>clasificador + LLM local"] --> orq["<b>Orquestador</b><br>máquina de estados<br>y árboles de comportamiento"]
    orq --> rutas["<b>Rutas exteriores</b><br>OSRM · OpenStreetMap<br>ortofoto del IGN"]
    orq --> nav["<b>Nav2</b>"]
    rutas --> nav
    sensores["Cámara y LiDAR"] --> per["<b>Percepción</b><br>objetos · pasos de cebra<br>semáforos · vehículos"]
    per --> orq
    per --> cruces["<b>Supervisor de cruces</b>"]
    nav --> puerta
    cruces --> puerta
    sensores --> puerta
    anillo["<b>Anillo</b><br>parada · confirmar · dirección"] --> puerta["<b>motion_gate</b><br>único que mueve al robot"]
    puerta --> go2["Unitree Go2<br>Gazebo · Isaac Sim · real"]
```

Todas las órdenes de velocidad pasan por un solo nodo, `motion_gate`, que las filtra con el LiDAR y atiende la parada de emergencia. Si
falla un componente del que depende la seguridad, el robot se para.

## Resultados en simulación

| Prueba | Resultado |
|---|---|
| Viaje a la farmacia en el barrio de Loranca (Gazebo) | 880 m, parada a 0,2 m del destino y 0 m de calzada fuera de los cruces ¹ |
| Parada de emergencia | 0,19 ± 0,02 s |
| Parada tras la caída de un componente | Menos de 1,8 s |
| Búsqueda de un objeto en otra habitación | 20 de 20 |
| Peticiones escritas | 164 de 180 bien, 14 preguntadas y 2 mal |
| Lectura de semáforos (212 imágenes) | 157 bien, 55 sin leer y ninguna con el color equivocado |

¹ Grabado en tres tramos, con una persona simulada que confirma los cruces.

**Límites principales.** La visión detecta coches a unos 10 m, y por eso, sin semáforo, Nico solo ofrece cruzar cuando uno se ha parado. El
detector de semáforos se ha entrenado con imágenes de Brasil. El detalle está en [`docs/estado.md`](docs/estado.md) y en la
[memoria](memoria/main.pdf).

### Vídeos

Están en la rama [`recursos`](https://github.com/Amanza17/nico_robot/tree/recursos/videos):
[viaje a la farmacia ×10](https://github.com/Amanza17/nico_robot/blob/recursos/videos/nico_farmacia_x10.mp4) ·
[paso de cebra ×2](https://github.com/Amanza17/nico_robot/blob/recursos/videos/nico_paso_de_cebra_x2.mp4) ·
[rodea un contenedor](https://github.com/Amanza17/nico_robot/blob/recursos/videos/nico_rodea_contenedor_gazebo.mp4) ·
[acera cortada](https://github.com/Amanza17/nico_robot/blob/recursos/videos/nico_acera_cortada_situaciones.mp4)

## Instalación

Hace falta **Ubuntu 24.04** con [**ROS 2 Jazzy**](https://docs.ros.org/en/jazzy/Installation.html). Gazebo y Nico a la vez necesitan entre 6 y 8 GB de
RAM libres.

```bash
sudo apt install git python3-pip ros-dev-tools
git clone --single-branch https://github.com/Amanza17/nico_robot.git ~/nico_robot
cd ~/nico_robot
sudo rosdep init          # solo si es la primera vez en este ordenador
scripts/instalar.sh       # código de terceros, dependencias y compilación
scripts/recursos.sh       # modelos de visión y datos de los escenarios
```

<details>
<summary><b>Voz</b>: Ollama, Piper y Gemini</summary>

```bash
curl -fsSL https://ollama.com/install.sh | sh && ollama pull qwen2.5:3b

# Voz de Nico
base=https://huggingface.co/rhasspy/piper-voices/resolve/main/es/es_ES/sharvard/medium
mkdir -p ~/.local/share/dialostack/models && cd ~/.local/share/dialostack/models
curl -fLO $base/es_ES-sharvard-medium.onnx && curl -fLO $base/es_ES-sharvard-medium.onnx.json

# Transcripción sin conexión, para cuando Gemini no responde (opcional)
cd ~/nico_robot && mkdir -p models/stt_local/faster-whisper-small && cd models/stt_local/faster-whisper-small
for f in config.json model.bin tokenizer.json vocabulary.txt; do
  curl -fLO https://huggingface.co/Systran/faster-whisper-small/resolve/main/$f
done
```

La transcripción y la descripción de escenas usan Gemini, que necesita una clave propia: `export GEMINI_API_KEY='...'` en el terminal desde
el que se lanza la voz. No la guardes en ningún fichero del repositorio.

</details>

<details>
<summary><b>Exterior</b>: escenarios, mapas y rutas a pie</summary>

```bash
stages/loranca/regenerar.sh --gazebo                 # mallas del barrio
stages/urjc_fuenlabrada/regenerar.sh --gazebo        # mallas del campus
conda env create -f map_creator/environment.yml      # generador de mapas
scripts/rutas_osrm.sh                                # rutas a pie de Madrid (Docker)
```

</details>

## Uso

Para el sistema completo en la calle hay una página con un botón por cada pieza:

```bash
ros2_launcher_gui/exterior.sh
```

Para algo más ligero, este panel prueba la voz, un cruce o una misión corta sin abrir ningún simulador pesado:

```bash
sudo apt install python3-pyqt5 python3-psutil
isaac_sim/nico_sim/panel.sh
```

Y para lanzar solo el perro en Gazebo:

```bash
isaac_sim/nico_sim/gazebo.sh llano       # suelo liso, sin escenarios
isaac_sim/nico_sim/gazebo.sh loranca     # barrio de Loranca
isaac_sim/nico_sim/gazebo.sh campus      # campus de Fuenlabrada de la URJC
```

El arranque paso a paso está en [`docs/comandos.md`](docs/comandos.md).

<table>
  <tr>
    <td><img src="docs/img/loranca.jpg" alt="Cruce con semáforos de Loranca en Gazebo"></td>
    <td><img src="docs/img/campus.jpg" alt="Vista aérea del campus de Fuenlabrada en Gazebo"></td>
  </tr>
  <tr>
    <td align="center">Loranca, 2 × 2 km con tráfico y peatones</td>
    <td align="center">Campus de Fuenlabrada de la URJC</td>
  </tr>
</table>

## Qué hay en el repositorio

| Carpeta | Contenido |
|---|---|
| [`ros2_ws/src`](ros2_ws/src) | Paquetes de ROS 2. El principal es [`robot_nico`](ros2_ws/src/robot_nico) |
| [`map_creator`](map_creator) | Mapas de coste para peatones a partir de OpenStreetMap y ortofoto |
| [`stages`](stages) | Escenarios de Loranca y del campus para Gazebo e Isaac Sim |
| [`isaac_sim/nico_sim`](isaac_sim/nico_sim) | Lanzadores de simulación, panel de pruebas y misiones grabadas |
| [`ros2_launcher_gui`](ros2_launcher_gui) | Página web para lanzar el sistema por piezas |
| [`ia_modules`](ia_modules) | Entrenamiento del detector de semáforos y de «Oye, Nico» |
| [`resultados`](resultados) | Datos de los experimentos |
| [`memoria`](memoria) | Memoria del TFG en LaTeX |
| [`patches`](patches) | Cambios al código de terceros |
| [`docs`](docs) | [Guía de comandos](docs/comandos.md), [referencia](docs/referencia.md) y [estado](docs/estado.md) |

| Rama | Para qué |
|---|---|
| `main` | Código, documentación y memoria |
| `recursos` | Ficheros pesados: modelos, datos de los escenarios y vídeos. Se traen con `scripts/recursos.sh` |

### Código propio y de terceros

- **Propio:** `nico_gazebo`, `nico_wakeword`, `go2_cmdvel_controller`, las interfaces, `map_creator`, `stages`, `isaac_sim` y
  `ros2_launcher_gui`. `robot_nico` parte de la plantilla [`dummy_robot`](https://github.com/geriabot/dummy_robot).
- **Adaptado, dentro del repositorio:** `simple_hri` y `social_bt_nodes`, de Rodrigo Pérez Rodríguez. Los cambios están en
  [`ros2_ws/src`](ros2_ws/src/README.md).
- **De terceros:** lo descarga [`thirdparty.repos`](thirdparty.repos), con cada versión fijada a un commit.

## Pruebas

```bash
scripts/pruebas.sh             # unitarias, menos de un minuto
scripts/pruebas.sh --bancos    # Nico y Nav2 completos en un cruce y en una misión exterior, sin simulador
```

En cada cambio, la [integración continua](.github/workflows/ci.yml) instala Nico desde cero en un Ubuntu limpio, compila los paquetes y pasa las
dos. El resto de bancos se explica en [`docs/comandos.md`](docs/comandos.md#pruebas).

## Licencia y créditos

El código se publica con licencia [Apache 2.0](LICENSE), salvo `go2_cmdvel_controller`, que es MIT. Los modelos de visión y los datos de la rama
`recursos` tienen sus propias licencias, detalladas en su [README](https://github.com/Amanza17/nico_robot/tree/recursos#readme).

- Cartografía: © colaboradores de [OpenStreetMap](https://www.openstreetmap.org/copyright), ODbL.
- Ortofoto PNOA, relieve y LiDAR: © Instituto Geográfico Nacional, CC BY 4.0. Edificios: Dirección General del Catastro.
- Arquitectura de misiones: [`behavior_architecture`](https://github.com/geriabot/behavior_architecture). Modelos de lenguaje:
  [DialoStack](https://github.com/aquintan4/DialoStack). Driver y modelo del Go2: [Unitree-Go2-Robot](https://github.com/Unitree-Go2-Robot).

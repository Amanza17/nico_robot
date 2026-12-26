#!/usr/bin/env python3
"""Build config/intent.npz from the phrases below (about a minute, numpy only).

  python3 train_intent.py [output.npz]
To teach Nico a new way of asking for something, add it here and run it again. The phrases of
tests/voice_phrases*.yaml must never be copied here: they are the exam.
"""
from pathlib import Path
import re
import sys

import numpy as np
import yaml

from intent_core import ACTIONS, SIZE, plain, sentence_features, word_features

EXAMS = Path(__file__).resolve().parents[1]/'tests'
GUIDE = '''llevame {a}|llevame por favor {a}|me llevas {a}|me puedes llevar {a}|puedes llevarme {a}|podrias llevarme {a}
quiero ir {a}|querria ir {a}|quisiera ir {a}|me gustaria ir {a}|necesito ir {a}|tengo que ir {a}|debo ir {a}|hay que ir {a}
vamos {a}|vamonos {a}|vamos a ir {a}|vamos ya {a}|vayamos {a}|venga vamos {a}|ahora vamos {a}|ve {a}|ir {a}|camina {a}|anda {a}
guiame {a}|me guias {a}|puedes guiarme {a}|guiame hasta {d}|quiero que me guies {a}|necesito que me guies {a}|llevame hasta {d}
acompañame {a}|me acompañas {a}|puedes acompañarme {a}|quiero que me acompañes {a}|acercame {a}|me acercas {a}|condúceme {a}
quiero que me lleves {a}|necesito que me lleves {a}|haz el favor de llevarme {a}|te importa llevarme {a}|necesito llegar {a}
quiero llegar {a}|como llego {a}|como se va {a}|por donde se va {a}|dirigete {a}|ponme rumbo {a}|rumbo {a}|volvamos {a}
quiero volver {a}|llevame de vuelta {a}|regresemos {a}|quiero pasar por {d}|vamos a pasar por {d}|vamos dando un paseo {a}
quiero dar una vuelta por {d}|quiero caminar {a}|vamos caminando {a}|vamos andando {a}|quiero salir {a}|quiero entrar en {d}
tengo cita en {d} llevame|he quedado en {d} llevame|tengo hora en {d} acompañame|me esperan en {d} vamos|llego tarde {a}
me hace falta ir {a}|tengo que pasar por {d}|tengo que acercarme {a}|quiero acercarme {a}|necesito acercarme {a}
llevame {a} que tengo prisa|vamos {a} que es tarde|quiero ir {a} a descansar|llevame {a} a comprar|llevame {a} cuando puedas
quiero ir un momento {a}|vamos un rato {a}|llevame ahora mismo {a}|empieza la ruta {a}|inicia la ruta {a}|navega {a}|destino {n}
mi destino es {d}|el destino es {d}|iniciar guiado {a}|modo guiado {a}|guiado {a}|empieza a guiarme {a}|a {d} por favor'''
SEARCH = '''busca {i}|buscame {i}|busca {d}|ponte a buscar {i}|puedes buscar {i}|puedes buscarme {i}|quiero que busques {i}|busca {n}
donde esta {d}|donde esta {m}|donde hay {i}|donde estan {ds}|sabes donde esta {d}|sabes donde hay {i}|dime donde esta {d}
encuentra {d}|encuentrame {i}|encuentra {m}|puedes encontrar {i}|quiero encontrar {i}|necesito encontrar {d}|ayudame a encontrar {d}
ayudame a buscar {i}|ayudame a buscar {m}|no encuentro {m}|no encuentro {d}|he perdido {m}|he perdido {d}|se me ha perdido {m}
no se donde esta {d}|no se donde he puesto {m}|no se donde he dejado {m}|donde he dejado {m}|donde habre dejado {m}|donde puse {m}
localiza {d}|localizame {i}|localiza {i}|puedes localizar {d}|ayudame a localizar {d}|hay {i} por aqui|hay {i} cerca|hay {i} por ahi
hay algun {n} cerca|hay alguna {n} por aqui|ves {i}|ves {i} por aqui|ves algun {n}|ves alguna {n}|ves {d}|ves {m} por algun lado
mira si hay {i}|mira si ves {i}|mira a ver si hay {i}|comprueba si hay {i}|mira donde esta {d}|mira por donde anda {m}
necesito {i}|quiero {i}|me hace falta {i}|dame {i}|necesito sentarme busca {i}|estoy cansado busca {i}|tengo sed busca {i}
he dejado {m} por aqui ayudame|he dejado {m} en algun lado|se me ha caido {m}|se me ha caido {d} ayudame|donde anda {m}
por donde esta {d}|a que lado esta {d}|esta por aqui {m}|esta cerca {d}|modo busqueda {n}|iniciar busqueda de {n}|busqueda de {n}
quiero saber donde esta {d}|dime si hay {i}|dime si ves {i}|avisame si ves {i}|avisa cuando veas {i}|intenta encontrar {d}
quiero localizar {d}|me buscas {i}|me encuentras {i}|vamos a buscar {i}|vamos a encontrar {d}|tienes que encontrar {m}|{n} donde esta'''
DESCRIBE = '''que ves|que ves aqui|que ves delante|que estas viendo|dime que ves|dime lo que ves|cuentame que ves|cuentame lo que ves
que hay|que hay aqui|que hay delante|que hay delante de mi|que hay enfrente|que hay cerca|que hay a los lados|que hay a mi derecha
que hay a mi izquierda|que hay detras|que hay en el suelo|que tenemos delante|que tengo enfrente|que tengo cerca|que tengo al lado
que tengo a la derecha|que tengo a la izquierda|describe|describe esto|describeme esto|describe el entorno|describe la escena
describe la habitacion|describe el sitio|describe la calle|describeme el lugar|describeme la calle|describeme que hay|haz una descripcion
quiero una descripcion|dame una descripcion del entorno|explicame que ves|explica lo que ves|explicame donde estoy|donde estoy
en que sitio estoy|en que habitacion estoy|que lugar es este|que sitio es este|como es este lugar|como es la habitacion|como es la sala
como es la calle|que aspecto tiene esto|que se ve|que se ve delante|que se ve desde aqui|que hay por aqui|que hay por ahi
que hay alrededor|que tenemos alrededor|mira alrededor|mira a tu alrededor|mira que hay|mira y dime|echa un vistazo|echa una mirada
mira lo que hay delante|analiza el entorno|analiza la escena|reconoce el entorno|reconocimiento|modo reconocimiento|haz un reconocimiento
hay alguien|hay alguien aqui|hay gente|hay gente delante|hay mucha gente|cuanta gente hay|quien hay delante|quien esta ahi
esta despejado|esta libre el camino|hay algo en medio|hay algo delante|hay algun obstaculo|hay obstaculos|puedo pasar|puedo avanzar
hay sitio para pasar|que pasa delante|que esta pasando|que ocurre ahi|que sucede alrededor
cuentame que hay cerca|cuentame como es esto|cuentame que pasa|como es el entorno
hay ruido que pasa|que es eso|que es esto|que es lo que tengo delante|informame del entorno|situame|orientame|dime donde estamos
que me rodea|quiero saber que me rodea|quiero saber que hay|quiero saber como es este sitio|necesito saber que hay delante'''
OTHER = '''hola|hola nico|hola que tal|hola como estas|buenos dias|buenas|buenas tardes|buenas noches a todos|hasta luego|adios|hasta mañana
que tal|que tal todo|como estas|como te encuentras|como te llamas|quien eres|quien te hizo|que eres|que sabes hacer|que puedes hacer
cuantos años tienes hoy|de donde eres|eres un robot|eres un perro|que raza eres|eres muy bueno|muy bien|muy bien hecho|bien hecho|genial
perfecto|estupendo|gracias|muchas gracias|de nada|perdona|lo siento|buen chico|buen perro|te quiero|me caes bien|eres tonto|que gracioso
cuentame algo|cuentame una historia|cuentame un cuento|dime un chiste|dime algo gracioso|canta una cancion|canta algo|baila
que dia es hoy|que hora tenemos|dime la hora|que fecha es|que tiempo hace|que tiempo hace hoy|va a llover|hace frio|hace calor
que temperatura hace|pon la radio|pon una cancion|pon la tele|pon la television|pon musica clasica|quita la musica|apaga la musica
apaga la luz|enciende la luz|baja el volumen|habla mas alto|habla mas bajo|callate|silencio|no hables|repite|repitelo|que has dicho
llama a mi madre|llama a mi hijo|llama a mi padre|llama a juan|llama a un taxi|llama a la policia|llama a emergencias|llama por telefono
manda un mensaje|envia un mensaje a ana|escribe un mensaje|lee mis mensajes|lee el correo|envia un correo|contesta la llamada
pon una alarma|despiertame a las siete|pon un temporizador|recuerdame tomar la pastilla|recuerdame la cita|apunta esto|toma nota
cuanto es tres por cuatro|cuanto es diez entre dos|suma cinco y siete|cual es la capital de francia|quien es el presidente
quien gano el partido|como ha quedado el madrid|que ponen en la tele|cuanto cuesta un cafe|cuanto cuesta el pan|como se hace una tortilla
traduce esto al ingles|como se dice perro en ingles|que significa eso|tengo hambre|tengo sed|tengo sueño|tengo frio|estoy cansado
estoy triste|estoy contento|me duele la cabeza|me duele la pierna|no me encuentro bien|estoy aburrido|tengo miedo|no pasa nada
si|no|vale|bueno|claro|ya|un momento|cancela|cancelalo|olvidalo|dejalo|nada
no quiero nada|no hace falta|no te he dicho nada|no hablaba contigo|estoy hablando con otra persona|ahora no|luego|mas tarde|otro dia
no quiero salir|no quiero ir|hoy no voy a salir|no me lleves|no vayas|no busques nada|no busques mas|deja de buscar
ayer estuve en casa de mi hermana|ayer fui al cine|mañana voy al medico|el lunes fui al mercado|mi hijo esta en el colegio
mi madre vive en la playa|la cocina esta sucia|la silla es muy comoda|me gusta el parque|el banco cierra a las dos|que bonito es el parque
cuando abre la farmacia|a que hora cierra el supermercado|cuanto mide la mesa|de que color es la puerta|cuantos vasos tenemos
compra pan|compra leche|haz la compra|limpia la casa|barre el suelo|abre la ventana|cierra la puerta|abre la puerta|tira la basura
carga la bateria|cuanta bateria tienes|como vas de bateria|apagate|reiniciate|actualizate|que version tienes|funciona esto|probando
uno dos tres|uno dos tres probando|me oyes|me escuchas|estas ahi|estas despierto|despierta|dame la pata|salta'''
PSEUDO = '''modo pseudo guiado|modo pseudoguiado|pseudo guiado|pseudoguiado|activa el pseudo guiado|activa el modo pseudo guiado|pasa a pseudo guiado
cambia a pseudo guiado|quiero el modo pseudo guiado|entra en pseudo guiado|inicia el pseudo guiado|modo manual|activa el modo manual
pasa a manual|quiero control manual|dame el control|dejame el control|cojo yo el control|yo llevo el control|yo te llevo|te llevo yo
te guio yo|yo te guio|dejame guiarte|dejame dirigirte|quiero dirigirte yo|quiero dirigir yo|dirijo yo|conduzco yo|quiero conducirte
quiero llevarte yo|quiero llevarte con el mando|te llevo con el mando|te manejo con el mando|voy a usar el joystick|usa el joystick
vamos con el joystick|quiero usar el joystick|te muevo con el joystick|te muevo con el anillo|voy a llevarte con el anillo|usa el anillo
yo decido por donde vamos|yo elijo el camino|quiero elegir yo el camino|yo marco la direccion|yo te marco la direccion|sigue mis indicaciones
hazme caso con el mando|ve por donde yo te diga|paseo libre|quiero un paseo libre|quiero caminar libre|quiero andar por mi cuenta
voy por mi cuenta tu esquiva|yo camino y tu evitas los obstaculos|yo dirijo y tu frenas si hay algo|tu solo frena si hay un obstaculo
yo mando y tu esquivas|quiero ir por donde yo quiera|sin destino yo te dirijo|no vamos a ningun sitio concreto yo te llevo'''
DETECT = '''que objetos hay|que objetos ves|que cosas ves|que cosas hay|enumera lo que ves|dime que objetos hay|que objetos hay aqui
que objetos hay delante|que objetos hay cerca|que objetos hay alrededor|que objetos detectas|detecta objetos|detecta los objetos
deteccion de objetos|modo deteccion|modo deteccion de objetos|activa la deteccion|inicia la deteccion de objetos|detecta lo que hay
detecta que hay delante|detecta las cosas que hay|dime los objetos|dime los objetos que ves|dime los objetos que hay cerca|lista los objetos
lista de objetos|haz una lista de objetos|hazme una lista de objetos|dame la lista de objetos|enumera los objetos|enumera las cosas que hay
que muebles hay|que muebles ves|que objetos tengo cerca|que objetos tengo alrededor|que objetos hay a mi derecha|que objetos tengo a la izquierda
a que distancia estan los objetos|que objetos hay y a que distancia|dime que objetos hay y donde estan|identifica los objetos
identifica lo que hay|identifica las cosas|reconoce los objetos|cuantos objetos hay|cuantas cosas ves|que cosas detectas|nombra lo que ves
nombra los objetos|dime uno por uno lo que ves|que objetos reconoces|que elementos hay|escanea los objetos|escanea la habitacion'''
REST = '''reposo|modo reposo|entra en reposo|pasa a reposo|vuelve a reposo|activa el reposo|para|para aqui|para ya|parate aqui|detente|detente aqui
quieto|quieto ahi|estate quieto|quedate aqui|quedate ahi|quedate quieto aqui|no te muevas|no te muevas mas|espera|espera aqui|espera un momento
espera quieto|esperame|esperame un momento|esperame quieto|descansa|puedes descansar|ya puedes descansar|tomate un descanso|duermete
sientate|tumbate|echate|relajate|a descansar|modo espera|ponte en espera|quedate en espera|quedate esperando|para de andar|deja de andar
deja de caminar|no sigas|no avances|no avances mas|ya esta por hoy|hemos acabado|ya hemos acabado|hemos terminado|ya no te necesito
ya no necesito nada mas|por ahora nada mas quedate aqui|vamos a parar|vamos a parar un rato|vamos a descansar|quiero parar|quiero descansar aqui'''
ROOMS = '''la cocina|el salon|el dormitorio|el baño|el cuarto de baño|el aseo de arriba|la habitacion|mi habitacion|la habitacion de invitados
el comedor|el pasillo|la entrada|la entrada de casa|el despacho|la terraza de arriba|el balcon|el trastero|la buhardilla|el sotano
el cuarto|mi cuarto|el cuarto de los niños|la sala|la sala de estar|la salita|el lavadero|la despensa|el vestidor|la galeria
el porche|el patio de casa|el estudio|la cama|el sofa|el sillon|la mesa|la mesa de la cocina|la silla|la nevera|el armario|la ducha
la planta de arriba|la planta baja|la habitacion del fondo|el fondo del pasillo|el vestibulo|el hall|la biblioteca de casa
el cuarto de juegos|la escalera de casa|la ventana|el lavabo|la habitacion de mis padres|el dormitorio principal|el rellano de casa'''
STREETS = '''la farmacia mas cercana|el supermercado de abajo|el parque grande|la estacion|la estacion de tren|la estacion de autobuses
el medico|el centro comercial|el mercado|la plaza mayor|la plaza|la calle mayor|la calle alcala|la calle de la luna 14|la calle leganes 23
la avenida de europa|la avenida de los pinos|el paseo del prado|el colegio|la escuela|la universidad|la facultad|el campus
la biblioteca municipal|la comisaria|la policia|el juzgado|la iglesia|la catedral|el cementerio|el teatro|el cine|el museo
el estadio|el gimnasio|la piscina|la piscina municipal|la playa|el puerto|el puente|la rotonda|la gasolinera|el aparcamiento
la parada|la parada de taxis|la parada del 27|el autobus|el tren|el aeropuerto|el hotel|el restaurante|el restaurante chino
el bar|el bar de la esquina|la tienda|la tienda de ropa|la zapateria|la peluqueria|la libreria|la papeleria|la ferreteria
la carniceria|la pescaderia|la pasteleria|la heladeria|el quiosco|el estanco|la floristeria|el banco santander|el cajero
la clinica|la clinica dental|el veterinario|el fisioterapeuta|la residencia|la casa de mi hermano|la casa de ana|la casa de mis abuelos
la oficina|la oficina de turismo|mi trabajo|el trabajo|el centro|el centro de la ciudad|el barrio|el polígono|la notaria
la embajada|el registro civil|la seguridad social|hacienda|mercadona|carrefour|getafe|leganes|alcorcon|atocha|sol|la gran via
la fuente|el jardin botanico|el zoo|el lago|el bosque|el campo de futbol|las pistas de tenis|el centro cultural|la asociacion|la once'''
OBJECTS = '''la silla|el banco|la mesa|la puerta|la ventana|el sofa|el sillon|la cama|la nevera|el horno|el microondas de la cocina|la lampara
la planta|la maceta|el portatil|el ordenador|el movil|el telefono|la botella de agua|la botella|el vaso|la taza|el plato|la cuchara
el cuchillo|el tenedor|el libro|el periodico|las gafas|las llaves|la cartera|la mochila|el bolso|la maleta|el paraguas|el baston
la chaqueta|el abrigo|los zapatos|la bufanda|el gorro|el reloj|el mando|el mando de la tele|la tele|la radio|el cargador|el raton
el teclado|la papelera|la basura|el contenedor|el buzon|el ascensor|la escalera|el interruptor|el enchufe|el grifo|la toalla|el jabon
el cepillo|el peine|la medicina|las pastillas|la comida|el pan|la fruta|el perro|el gato|la persona|el camarero|el policia|la enfermera
el coche|la bicicleta|la moto|el autobus|el semaforo|la farola|la fuente|la salida|la entrada|el asiento|el aseo|el vater|el fregadero
un sitio para sentarme|un sitio donde sentarme|un sitio libre|un asiento libre|la correa|la pelota|el juguete|el carro|la caja'''


def split(block):
    return [plain(x.strip()) for line in block.split('\n') for x in line.split('|') if x.strip()]


def forms(noun, rng):
    """The noun as it is said after each kind of verb. Its article goes with the sentence, not with the place."""
    article, _, bare = noun.partition(' ')
    if article not in ('el', 'la', 'los', 'las', 'un', 'una', 'mi'):
        article, bare = '', noun
    one = dict(el='un', la='una', los='unos', las='unas', un='un', una='una', mi='mi').get(article, '')
    mine = dict(los='mis', las='mis').get(article, 'mi')
    to = rng.choice(['a', 'a', 'hasta', 'hacia'])
    joined = 'al' if (to, article) == ('a', 'el') else f'{to} {article}'.strip()
    return dict(a=(joined, bare), d=(article, bare), ds=(article, bare), i=(one, bare), m=(mine, bare), n=('', bare))


def fill(template, noun, rng):
    """Returns (tokens, marks): marks are 1 in the words of the place."""
    tokens, marks = [], []
    for piece in template.split():
        if piece.startswith('{'):
            lead, bare = forms(noun, rng)[piece.strip('{}')]
            tokens += lead.split()+bare.split()
            marks += [0]*len(lead.split())+[1]*len(bare.split())
        else:
            tokens.append(piece)
            marks.append(0)
    return tokens, marks


def train(rows, labels, classes, weights=None, epochs=14, rate=0.6, decay=1e-6, seed=0):
    """Softmax regression with Adagrad over sparse binary features."""
    rng = np.random.default_rng(seed)
    w, history = np.zeros((classes, SIZE)), np.full((classes, SIZE), 1e-6)
    for _ in range(epochs):
        for k in rng.permutation(len(rows)):
            features = rows[k]
            norm = 1/np.sqrt(max(1, len(features)))
            values = w[:, features].sum(axis=1)*norm
            p = np.exp(values-values.max())
            p /= p.sum()
            p[labels[k]] -= 1
            grad = np.outer(p*norm*(1 if weights is None else weights[k]), np.ones(len(features)))+decay*w[:, features]
            history[:, features] += grad**2
            w[:, features] -= rate*0.2*grad/np.sqrt(history[:, features])
    return w


def examples(seed=7):
    """[(action index, words, marks or None, environment)]: what both this model and Gemma learn from."""
    rng = np.random.default_rng(seed)
    rooms, streets, objects = split(ROOMS), split(STREETS), split(OBJECTS)
    sentences = []
    for template in split(GUIDE):
        for group, count, where in ((rooms, 9, 'in'), (streets, 13, 'out'), (objects, 3, 'unknown')):
            for noun in rng.choice(group, count):
                sentences.append((0, *fill(template, noun, rng), where))
    for template in split(SEARCH):
        for noun in rng.choice(objects, 24):
            sentences.append((1, *fill(template, noun, rng), 'unknown'))
    for label, block in ((2, DESCRIBE), (3, OTHER), (4, PSEUDO), (5, DETECT), (6, REST)):
        for phrase in split(block):
            for k in range(14):
                tokens = phrase.split()
                if k % 7 == 1:
                    tokens = [*str(rng.choice(['por favor', 'ahora', 'dime', 'a ver'])).split(), *tokens]
                elif k % 7 == 2:
                    tokens = [*tokens, *str(rng.choice(['por favor', 'ahora', 'anda'])).split()]
                sentences.append((label, tokens, None, 'unknown'))
    extra = []  # politeness around orders must not become part of the place
    for label, tokens, marks, where in sentences:
        if marks is not None and rng.random() < 0.25:
            tails = ['por favor', 'ahora', 'si puedes', 'que tengo prisa', 'ayudame', 'llevame alli']
            tail = str(rng.choice(tails[:5 if label else 6])).split()
            extra.append((label, tokens+tail, marks+[0]*len(tail), where))
    # The exam is never studied, not even by chance.
    exam = {plain(' '.join(re.findall(r'\w+', row[0]))) for path in sorted(EXAMS.glob('voice_phrases*.yaml'))
            for row in yaml.safe_load(path.read_text())}
    return [s for s in sentences+extra if ' '.join(s[1]) not in exam]


def main():
    output = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]/'config/intent.npz'
    rng = np.random.default_rng(7)
    rooms, streets = split(ROOMS), split(STREETS)
    sentences = [s[:3] for s in examples()]
    action = train([sentence_features(t) for _, t, _ in sentences], [a for a, _, _ in sentences], len(ACTIONS))
    slots = [(word_features(t, i), m[i]) for _, t, m in sentences if m is not None for i in range(len(t))]
    slots = [slots[i] for i in rng.permutation(len(slots))[:40000]]
    slot = train([f for f, _ in slots], [m for _, m in slots], 2, epochs=5)
    places = [(p.split(' ', 1)[1] if p.split()[0] in ('el', 'la', 'los', 'las', 'mi') else p, k)
              for k, group in enumerate((rooms, streets)) for p in group]*6
    environment = train([sentence_features(p.split()) for p, _ in places], [k for _, k in places], 2)
    np.savez_compressed(output, action=action.astype(np.float16), environment=environment.astype(np.float16),
                        slot=slot.astype(np.float16))
    print(len(sentences), 'phrases ->', output, output.stat().st_size//1024, 'KB')


if __name__ == '__main__':
    main()

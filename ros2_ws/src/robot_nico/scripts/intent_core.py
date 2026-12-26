"""Fast local intent classifier: it only chooses among fixed options and says how sure it is.

Two linear models over hashed text features (numpy, about 1 ms, no network):
  - action of the whole sentence, and environment of the place;
  - which words of the sentence are the place or object.
train_intent.py builds models/intent.npz.
"""
import re
import unicodedata
import zlib

import numpy as np

from describe_core import article

SIZE = 1 << 14
ACTIONS = ('guiado', 'busqueda', 'reconocimiento', 'desconocido', 'pseudo_guiado', 'deteccion', 'reposo')
ENVIRONMENTS = ('in', 'out')
ARTICLES = ('el', 'la', 'los', 'las', 'un', 'una', 'unos', 'unas', 'algun', 'alguna', 'mi', 'mis', 'al', 'a', 'del')


def plain(text):
    text = unicodedata.normalize('NFD', text.lower().replace('ñ', '\0'))
    return ''.join(c for c in text if unicodedata.category(c) != 'Mn').replace('\0', 'ñ')


def words(text):
    """[(as written, plain)] without punctuation and without calling the dog."""
    found = [(w, plain(w)) for w in re.findall(r'\w+', text)]
    while found and found[0][1] in ('oye', 'eh', 'hey', 'nico', 'venga', 'bueno', 'pues'):
        found.pop(0)
    while found and found[-1][1] in ('nico', 'gracias', 'vale'):
        found.pop()
    return found


def hashed(names):
    return np.array(sorted({zlib.crc32(n.encode()) % SIZE for n in names}), int)


def sentence_features(tokens):
    text = ' '.join(tokens)
    names = ['w '+t for t in tokens]+['b '+a+' '+b for a, b in zip(['^']+tokens, tokens+['$'])]
    names += ['t '+' '.join(tokens[i:i+3]) for i in range(len(tokens)-2)]
    padded = f' {text} '
    names += [f'c {padded[i:i+n]}' for n in (3, 4, 5) for i in range(len(padded)-n+1)]
    return hashed(names)


def word_features(tokens, i):
    def at(k):
        return tokens[k] if 0 <= k < len(tokens) else '^' if k < 0 else '$'
    names = [f'{d} {at(i+d)}' for d in (-3, -2, -1, 0, 1, 2)]
    names += [f'-2-1 {at(i-2)} {at(i-1)}', f'-10 {at(i-1)} {at(i)}', f'01 {at(i)} {at(i+1)}',
              f's {at(i)[-3:]}', f'p {at(i)[:3]}', f'last {i == len(tokens)-1}', 'bias']
    return hashed(names)


def score(weights, features):
    return weights[:, features].sum(axis=1)/np.sqrt(max(1, len(features)))


def softmax(values):
    values = np.exp(values-values.max())
    return values/values.sum()


class FastIntent:
    def __init__(self, path):
        with np.load(path) as data:
            self.action, self.environment, self.slot = (
                data[k].astype(np.float32) for k in ('action', 'environment', 'slot'))

    def place(self, tokens):
        """Best run of words: the one whose words look most like a place, together."""
        gain = np.array([float(np.subtract(*score(self.slot, word_features(tokens, i))[::-1]))
                         for i in range(len(tokens))])
        best, span = 0.0, (0, 0)
        for i in range(len(tokens)):
            for j in range(i+1, len(tokens)+1):
                if gain[i:j].sum() > best:
                    best, span = float(gain[i:j].sum()), (i, j)
        sure = float(np.min(1/(1+np.exp(-np.abs(gain))))) if len(gain) else 0.0
        return span, sure

    def __call__(self, text):
        """dict(action, place, environment, confidence). Confidence is that of the weakest answer."""
        found = words(text)
        tokens = [p for _, p in found]
        if not tokens:
            return dict(action='desconocido', place='', environment='unknown', confidence=1.0)
        chances = softmax(score(self.action, sentence_features(tokens)))
        action = ACTIONS[int(chances.argmax())]
        result = dict(action=action, place='', environment='unknown', confidence=float(chances.max()))
        if action in ('guiado', 'busqueda'):
            (i, j), sure = self.place(tokens)
            while i < j and tokens[i] in ARTICLES:
                i += 1
            if i == j:
                return dict(result, confidence=0.0)  # a trip to nowhere: somebody else must understand it
            result['place'] = ' '.join(w for w, _ in found[i:j])
            result['confidence'] = min(result['confidence'], sure)
            if action == 'guiado':
                chances = softmax(score(self.environment, sentence_features(tokens[i:j])))
                if chances.max() > 0.6:
                    result['environment'] = ENVIRONMENTS[int(chances.argmax())]
        return result


MOVES = ('guiado', 'busqueda')
YES = ('si', 'vale', 'claro', 'correcto', 'exacto', 'eso', 'dale', 'adelante', 'venga', 'ok', 'bien', 'perfecto')
FILLERS = ('por', 'favor', 'gracias', 'nico', 'es', 'llevame', 'vamos', 'buscalo', 'buscala', 'quiero', 'ya')
NO = ('no', 'nada', 'dejalo', 'cancela', 'tampoco', 'incorrecto')


def alike(a, b):
    """The same place: one name may be longer, 'banco' and 'banco de madera'."""
    a, b = (f' {" ".join(plain(x).replace("ñ", "n").split())} ' for x in (a, b))
    return bool(a.strip() and b.strip()) and (a in b or b in a)


def yes_or_no(text):
    """True, False or None for the short answer to a question."""
    tokens = [plain(w) for w in re.findall(r'\w+', text)]
    if not tokens:
        return None
    if tokens[0] in NO:
        return False
    # Every word counts: 'si ves una silla' is not a yes.
    return True if tokens[0] in YES and all(t in YES+FILLERS for t in tokens) else None


def question(order):
    if order['action'] == 'busqueda':
        return f'¿Quieres que busque {article(order["place"])}?'
    return f'¿Quieres que te lleve a este sitio: {order["place"]}?'


SEARCH = ('busca', 'buscame', 'buscanos', 'encuentra', 'encuentrame', 'localiza', 'localizame')
BEFORE = ('oye', 'nico', 'por', 'favor', 'vale', 'venga', 'ahora', 'y')


def orders_a_search(text):
    """'Busca un coche', but not '¿ves algún banco?' or 'he encontrado un banco': the classifier is as sure of all of them."""
    tokens = [plain(w) for w in re.findall(r'\w+', text)]
    while tokens and tokens[0] in BEFORE:
        tokens.pop(0)
    return bool(tokens) and tokens[0] in SEARCH and '?' not in text


def join(small, big, text=''):
    """Both opinions -> (order, question). An order that moves the robot needs both to agree.

    big is None when the language model did not answer. A question means: do nothing until it is answered.
    """
    unsure = dict(action='desconocido', place='', environment='unknown')
    if small['action'] not in MOVES and small['confidence'] >= 0.7:
        return small, ''
    if big is None:
        if small['action'] not in MOVES:
            return unsure, ''
        return (small, question(small)) if small['place'] else (unsure, 'No te he entendido. ¿Me lo repites?')
    if small['action'] == big['action'] and small['action'] not in MOVES:
        return small, ''
    if small['action'] == big['action'] and (alike(small['place'], big['place']) or not small['place'] and big['place']):
        environment = big['environment'] if big['environment'] != 'unknown' else small['environment']
        # The one that is less sure may have cut the name: 'calle Doctor' instead of 'calle Doctor Fleming 15'.
        place = small['place'] if small['confidence'] >= 0.7 or not big['place'] else big['place']
        return dict(small, place=place, environment=environment), ''
    if small['action'] == 'busqueda' and big['action'] == 'deteccion' and small['confidence'] >= 0.95 \
            and alike(small['place'], big['place']) and orders_a_search(text):
        return dict(small, environment=big['environment']), ''  # the same object, and the verb leaves no doubt
    # They disagree. Offer the one that moves the robot; it does nothing without a yes.
    for order in (small, big):
        if order['action'] in MOVES and order['place']:
            return order, question(order)
    if small['action'] in MOVES or big['action'] in MOVES:
        return unsure, 'No te he entendido. ¿Me lo repites?'
    return big, ''  # nothing moves, and the classifier was not sure

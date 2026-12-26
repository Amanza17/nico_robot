"""Rules that join the fast classifier and the language model."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from intent_core import FastIntent, join, yes_or_no  # noqa: E402


def said(action, place='', environment='unknown', confidence=0.95):
    return dict(action=action, place=place, environment=environment, confidence=confidence)


class Join(unittest.TestCase):
    def test_agreement_acts_at_once(self):
        order, question = join(said('guiado', 'cuarto de baño', 'out'), said('guiado', 'cuarto de bano', 'in'))
        self.assertEqual((order['action'], order['place'], order['environment'], question),
                         ('guiado', 'cuarto de baño', 'in', ''))

    def test_never_moves_when_they_disagree(self):
        for small, big in ((said('guiado', 'dinero'), said('guiado', 'banco')),
                           (said('guiado', 'parque'), said('desconocido')),
                           (said('busqueda', 'puerta'), said('reconocimiento')),
                           (said('desconocido', confidence=0.5), said('guiado', 'cocina')),
                           (said('guiado', '', confidence=0.0), said('desconocido'))):
            self.assertTrue(join(small, big)[1], (small, big))

    def test_a_clear_search_is_not_asked_again(self):
        """Seen in Gazebo: 'busca un coche' was a search for one and a detection of a car for the other."""
        small, big = said('busqueda', 'banco para sentarme', confidence=0.96), said('deteccion', 'banco', 'out')
        order, question = join(small, big, 'Busca un banco para sentarme')
        self.assertEqual((order['action'], order['place'], order['environment'], question),
                         ('busqueda', 'banco para sentarme', 'out', ''))
        self.assertEqual(join(small, big, 'Oye, Nico, búscame un banco')[1], '')
        self.assertTrue(join(said('busqueda', 'coche', confidence=0.8), said('deteccion', 'coche'), 'Busca un coche')[1])
        self.assertTrue(join(said('busqueda', 'coche'), said('deteccion', 'banco'), 'Busca un coche')[1])

    def test_a_remark_does_not_start_a_search(self):
        """The classifier gives 0.97 or more to all of these: only a yes may move the robot."""
        for text in ('¿Ves algún banco?', 'Mira si hay un banco', 'He encontrado un banco', 'Estaba buscando un banco',
                     '¿Dónde está el banco?', 'No busques el banco', '¿Me buscas un banco?', '¿Busca un banco?', ''):
            self.assertTrue(join(said('busqueda', 'banco', confidence=0.99), said('deteccion', 'banco'), text)[1], text)

    def test_never_moves_without_the_second_opinion(self):
        self.assertTrue(join(said('guiado', 'cocina'), None)[1])
        self.assertEqual(join(said('desconocido', confidence=0.4), None)[1], '')

    def test_the_unsure_one_gives_way(self):
        self.assertEqual(join(said('pseudo_guiado', confidence=0.4), said('reconocimiento'))[0]['action'], 'reconocimiento')
        order, _ = join(said('guiado', 'calle Doctor', confidence=0.6), said('guiado', 'calle Doctor Fleming 15'))
        self.assertEqual(order['place'], 'calle Doctor Fleming 15')

    def test_missing_place_comes_from_the_other(self):
        order, question = join(said('guiado', '', confidence=0.0), said('guiado', 'correos', 'out'))
        self.assertEqual((order['place'], question), ('correos', ''))

    def test_yes_or_no(self):
        for text, answer in (('Sí', True), ('Sí, por favor.', True), ('Vale, vamos', True), ('No', False),
                             ('No, al baño', False), ('Si ves una silla dímelo', None), ('Llévame al baño', None),
                             ('', None)):
            self.assertIs(yes_or_no(text), answer, text)

    def test_model_file(self):
        model = FastIntent(Path(__file__).resolve().parents[1]/'config/intent.npz')
        got = model('Nico, llévame a la calle Leganés 23')
        self.assertEqual((got['action'], got['place'], got['environment']), ('guiado', 'calle Leganés 23', 'out'))
        self.assertEqual(model('')['action'], 'desconocido')


if __name__ == '__main__':
    unittest.main()

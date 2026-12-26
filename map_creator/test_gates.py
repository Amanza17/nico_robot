"""Por donde se entra en un sitio vallado. python -m unittest test_gates"""
import unittest

import geopandas as gpd
from shapely.geometry import LineString, Point

import main as generator

FENCE = LineString([(0, 0), (20, 0), (20, 20), (0, 20), (0, 0)])


def features(*rows):
    rows = [dict(barrier='fence', geometry=FENCE), *rows]
    keys = {k for row in rows for k in row}
    return gpd.GeoDataFrame([{k: row.get(k) for k in keys} for row in rows], geometry='geometry', crs=32630)


def closed(table, x, y):
    gates = generator.gate_geometries(table)
    shapes = generator.obstacle_geometries(table, Point(0, 0).buffer(100), gates)
    return any(shape.intersects(Point(x, y)) for shape in shapes)


class GatesTest(unittest.TestCase):
    def test_a_fence_is_closed_except_at_its_gates(self):
        table = features(dict(barrier='gate', geometry=Point(10, 0)))
        self.assertFalse(closed(table, 10, 0))
        self.assertTrue(closed(table, 12, 0) and closed(table, 10, 20))
        self.assertTrue(closed(features(), 10, 0))

    def test_private_or_locked_gates_and_gates_of_nothing_stay_as_they_are(self):
        for tags in (dict(access='private'), dict(foot='no'), dict(locked='yes')):
            self.assertTrue(closed(features(dict(barrier='gate', geometry=Point(10, 0), **tags)), 10, 0), tags)
        self.assertEqual(generator.gate_geometries(features(dict(barrier='gate', geometry=Point(10, 3)))), [])

    def test_a_path_that_gets_to_the_fence_has_a_gate_there(self):
        ends = features(dict(highway='footway', access='customers', geometry=LineString([(10, 10), (20, 10)])))
        self.assertTrue(not closed(ends, 20, 10) and closed(ends, 20, 13))
        crosses = features(dict(highway='footway', geometry=LineString([(-5, 5), (5, 5)])))
        self.assertTrue(not closed(crosses, 0, 5) and closed(crosses, 20, 5))
        beside = features(dict(highway='footway', geometry=LineString([(5, 0), (15, 0)])))
        self.assertTrue(closed(beside, 10, 0), 'it goes along the fence')
        street = features(dict(highway='residential', geometry=LineString([(-5, 5), (5, 5)])))
        self.assertTrue(closed(street, 0, 5))



class LightsTest(unittest.TestCase):
    def test_only_the_light_of_that_crossing(self):
        lines = [LineString([(x, 0), (x, 8)]) for x in (0, 20, 40, 60)]
        points = gpd.GeoDataFrame([
            dict(highway='crossing', crossing='traffic_signals', geometry=Point(0, 4)),
            dict(highway='crossing', crossing='uncontrolled', geometry=Point(40, 4)),
            dict(highway='traffic_signals', crossing='traffic_signals', geometry=Point(60, 4)),  # Dolores Ibarruri
            dict(highway='traffic_signals', geometry=Point(20, 4))], geometry='geometry', crs='EPSG:32630')  # for the cars
        self.assertEqual(generator.with_lights(points, lines).tolist(), [True, False, False, True])
        self.assertEqual(generator.without_lights(points, lines).tolist(), [False]*4, 'too near a light')


if __name__ == '__main__':
    unittest.main()

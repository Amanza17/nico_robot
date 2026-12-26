"""The local extract must give what osmnx gives, and be used only when nothing else answers."""
import unittest
from unittest.mock import patch

from shapely.geometry import LineString, MultiPolygon, Point, Polygon

import local_osm
import main

RING = [(0, 0), (1, 0), (1, 1), (0, 0)]


class LocalOsm(unittest.TestCase):
    def test_tags(self):
        row = dict(osm_id='7', highway='crossing', name=None, geometry=Point(0, 0),
                   other_tags='"crossing"=>"traffic_signals","note"=>"dice \\"sí\\", a veces"')
        self.assertEqual(local_osm.tags_of(row),
                         {'highway': 'crossing', 'crossing': 'traffic_signals', 'note': 'dice "sí", a veces'})

    def test_wanted(self):
        query = {'highway': True, 'natural': ['water'], 'landuse': 'construction'}
        for tags, answer in (({'highway': 'path'}, True), ({'natural': 'tree'}, False), ({'natural': 'water'}, True),
                             ({'landuse': 'construction'}, True), ({'landuse': 'grass'}, False)):
            self.assertEqual(local_osm.wanted(tags, query), answer, tags)

    def test_closed_ways(self):
        def kind(geometry, way, **tags):
            return local_osm.shape_of(geometry, tags, way).geom_type
        self.assertEqual(kind(LineString(RING), False, highway='footway'), 'LineString')  # a path round a square
        self.assertEqual(kind(LineString(RING), False, highway='footway', area='yes'), 'Polygon')
        self.assertEqual(kind(MultiPolygon([Polygon(RING)]), True, barrier='fence'), 'LineString')
        self.assertEqual(kind(MultiPolygon([Polygon(RING)]), True, building='yes'), 'Polygon')

    def test_only_when_the_server_fails(self):
        calls = []

        def osm(*_, local=False):
            calls.append(local)
            if not local:
                raise ConnectionError
            return 'from the disk'
        args = main.argparse.Namespace(cache_dir=None, output_dir=main.Path('/nonexistent/one'))
        with patch('main.download_osm', side_effect=osm):
            self.assertEqual(main.region_features(args, None, 'EPSG:32630', Polygon(RING), lambda *_: None), 'from the disk')
        self.assertEqual(calls, [False, True])


if __name__ == '__main__':
    unittest.main()

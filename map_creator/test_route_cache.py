import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import geopandas as gpd
import numpy as np
import rasterio
from rasterio.transform import from_origin
from shapely.geometry import LineString

import main as generator
import route_cache


class SharedCacheTest(unittest.TestCase):
    def test_large_prefetch_and_tile_boundaries(self):
        original = Path.cwd()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cache = root / 'cache'
            transforms = []
            def tile(shape, transform, crs, tile_cache):
                self.assertLessEqual(shape[0], 1024)
                self.assertLessEqual(shape[1], 1024)
                transforms.append(transform)
                col = round((transform.c - transforms[0].c) / transform.a)
                row = round((transform.f - transforms[0].f) / transform.e)
                rgb = np.zeros((*shape, 3), dtype=np.uint8)
                rgb[:, :, 0] = (np.arange(shape[1]) + col)[None, :] % 251
                rgb[:, :, 1] = (np.arange(shape[0]) + row)[:, None] % 251
                return rgb
            def osm(polygon, crs, clip):
                return gpd.GeoDataFrame({'highway': ['footway']},
                    geometry=[LineString([(-2.465, 41.763), (-2.464, 41.764)])],
                    crs=4326).to_crs(crs)
            args = ['main.py', '--resolution', '0.25', '--cache-dir', str(cache),
                    '--point-a', '41.755', '-2.475', '--point-b', '41.775', '-2.455',
                    '--prepare-cache', '--output-dir', str(root / 'prepare')]
            try:
                with patch('main.download_osm', side_effect=osm), patch(
                        'satellite.load_imagery', side_effect=tile), patch('sys.argv', args):
                    generator.main()
                with rasterio.open(cache / 'pnoa.tif') as src:
                    self.assertGreater(src.width * src.height, 16000000)
                    self.assertTrue(src.is_tiled)
                    transform = src.transform * rasterio.Affine.translation(1020, 1020)
                    rgb = route_cache.load_rgb(cache, (16, 16), transform, src.crs)
                expected = np.arange(1020, 1036) % 251
                np.testing.assert_array_equal(rgb[0, :, 0], expected)
                np.testing.assert_array_equal(rgb[:, 0, 1], expected)
                self.assertGreater(len(transforms), 1)
            finally:
                os.chdir(original)

    def test_partial_download_not_marked_ready(self):
        from shapely.geometry import box
        with tempfile.TemporaryDirectory() as tmp:
            features = gpd.GeoDataFrame({'highway': ['footway']},
                geometry=[LineString([(0, 0), (1, 1)])], crs=4326)
            with patch('satellite.load_imagery', side_effect=RuntimeError('download failed')):
                with self.assertRaisesRegex(RuntimeError, 'download failed'):
                    route_cache.save_cache(tmp, features, box(0, 0, 1, 1), 4326,
                        transform=from_origin(0, 1, 0.01, 0.01), imagery_shape=(100, 100),
                        tile_cache=Path(tmp) / 'tiles')
            self.assertFalse((Path(tmp) / 'cache.json').exists())

    def test_prefetch_once_then_generate_two_maps_offline(self):
        original = Path.cwd()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cache = root / 'cache'
            def osm(polygon, crs, clip):
                return gpd.GeoDataFrame(
                    {'highway': ['footway']},
                    geometry=[LineString([(-2.465, 41.763), (-2.464, 41.764)])],
                    crs=4326).to_crs(crs)
            base = ['main.py', '--resolution', '0.5', '--cache-dir', str(cache)]
            try:
                with patch('main.download_osm', side_effect=osm) as osm_call, patch(
                        'satellite.load_imagery', side_effect=lambda shape, *args:
                        np.full((*shape, 3), 160, dtype=np.uint8)) as imagery:
                    args = base + ['--point-a', '41.762', '-2.466', '--point-b', '41.765', '-2.463',
                                   '--prepare-cache', '--output-dir', str(root / 'prepare')]
                    with patch('sys.argv', args):
                        generator.main()
                    self.assertEqual(osm_call.call_count, 1)
                    self.assertEqual(imagery.call_count, 1)
                with patch('main.download_osm', side_effect=AssertionError('Unexpected OSM request')), patch(
                        'satellite.load_imagery', side_effect=AssertionError('Unexpected PNOA request')):
                    for number in (1, 2):
                        output = root / f'map_{number}'
                        args = base + ['--point-a', str(41.763 + number * 0.0001), '-2.465',
                                       '--point-b', str(41.7633 + number * 0.0001), '-2.4645',
                                       '--output-dir', str(output)]
                        with patch('sys.argv', args):
                            generator.main()
                        self.assertTrue((output / 'costmap_nav2.yaml').is_file())
                        self.assertTrue((output / 'costmap_nav2.png').is_file())
                metadata = json.loads((cache / 'cache.json').read_text())
                self.assertTrue(metadata['satellite'])
                from shapely.geometry import box
                with self.assertRaisesRegex(ValueError, 'fuera'):
                    route_cache.load_features(cache, box(-10, 0, -9, 1), 4326)
            finally:
                os.chdir(original)


if __name__ == '__main__':
    unittest.main()

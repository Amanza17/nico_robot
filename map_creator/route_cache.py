"""Local, georeferenced route data. Cached maps never fall back to network."""
import json
import time
from pathlib import Path

import geopandas as gpd
import numpy as np
import rasterio
from rasterio.warp import reproject, Resampling
from shapely.geometry import mapping, shape, box


def save_cache(directory, features, polygon, crs, rgb=None, transform=None,
               imagery_shape=None, tile_cache=None, progress=None):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'cache.json').unlink(missing_ok=True)
    (directory / 'osm.geojson').write_text(features.to_crs(4326).to_json())
    has_imagery = rgb is not None or imagery_shape is not None
    if has_imagery:
        height, width = rgb.shape[:2] if rgb is not None else imagery_shape
        partial = directory / 'pnoa.partial.tif'
        with rasterio.open(partial, 'w', driver='GTiff',
                           height=height, width=width, count=3,
                           dtype='uint8', crs=crs, transform=transform,
                           compress='deflate', tiled=True, blockxsize=256,
                           blockysize=256, BIGTIFF='IF_SAFER') as dst:
            if rgb is not None:
                dst.write(np.moveaxis(rgb, -1, 0))
            else:
                from satellite import load_imagery
                from rasterio.windows import Window
                total = ((height + 1023) // 1024) * ((width + 1023) // 1024)
                done = 0
                for row in range(0, height, 1024):
                    for col in range(0, width, 1024):
                        h, w = min(1024, height-row), min(1024, width-col)
                        tile_transform = transform * rasterio.Affine.translation(col, row)
                        if progress:
                            progress(0.3 + 0.65 * done / total,
                                     f'Descargando ortofoto: bloque {done + 1}/{total}')
                        tile = load_imagery((h, w), tile_transform, crs, tile_cache)
                        dst.write(np.moveaxis(tile, -1, 0), window=Window(col, row, w, h))
                        done += 1
        partial.replace(directory / 'pnoa.tif')
    # Written last: partial downloads are not a usable cache.
    manifest = directory / 'cache.partial.json'
    manifest.write_text(json.dumps(dict(
        version=1, crs=str(crs), coverage=mapping(polygon), satellite=has_imagery)))
    manifest.replace(directory / 'cache.json')


def saved_region(folder, polygon, crs, days=None):
    """Newest region already downloaded, among the routes in `folder`, that covers the polygon. None if there is none."""
    found = []
    for path in Path(folder).glob('*/route_cache/cache.json'):
        try:
            age = (time.time()-path.stat().st_mtime)/86400
            if days is not None and age > days:
                continue
            metadata = json.loads(path.read_text())
            coverage = gpd.GeoSeries([shape(metadata['coverage'])], crs=metadata['crs']).to_crs(crs).iloc[0]
            if coverage.buffer(0.1).covers(polygon):
                found.append((age, path.parent))
        except (OSError, ValueError, KeyError):
            continue  # another process is writing or deleting it
    return min(found)[1] if found else None


def load_features(directory, polygon, crs):
    directory = Path(directory)
    metadata = json.loads((directory / 'cache.json').read_text())
    coverage = gpd.GeoSeries([shape(metadata['coverage'])], crs=metadata['crs']).to_crs(crs).iloc[0]
    if not coverage.buffer(0.1).covers(polygon):
        raise ValueError('El mapa solicitado queda fuera de la cache de ruta')
    data = json.loads((directory / 'osm.geojson').read_text())
    features = gpd.GeoDataFrame.from_features(data['features'], crs=4326).to_crs(crs)
    return gpd.clip(features, polygon, keep_geom_type=False)


def load_rgb(directory, dimensions, transform, crs):
    height, width = dimensions
    corners = [transform * (x, y) for x, y in ((0, 0), (width, 0), (width, height), (0, height))]
    from shapely.geometry import Polygon
    with rasterio.open(Path(directory) / 'pnoa.tif') as src:
        target = gpd.GeoSeries([Polygon(corners)], crs=crs).to_crs(src.crs).iloc[0]
        if not box(*src.bounds).buffer(0.1).covers(target):
            raise ValueError('La ortofoto cacheada no cubre el mapa solicitado')
        result = np.empty((3, height, width), dtype=np.uint8)
        for band in range(3):
            reproject(source=rasterio.band(src, band + 1), destination=result[band],
                      src_transform=src.transform, src_crs=src.crs,
                      dst_transform=transform, dst_crs=crs, resampling=Resampling.bilinear,
                      warp_mem_limit=32)
    return np.moveaxis(result, 0, -1)

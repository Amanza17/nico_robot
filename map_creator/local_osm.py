"""OpenStreetMap from the extract on disk (the same .osm.pbf as OSRM), for when the public server does not answer.

Gives what osmnx.features_from_polygon gives. It reads the whole extract: about 40 s for Madrid.
"""
import os
from pathlib import Path
import re
import warnings

import geopandas as gpd
from osmnx.features import _POLYGON_FEATURES
import pandas as pd
import pyogrio
from shapely.geometry import LineString, Polygon

EXTRACT = Path(os.getenv('NICO_OSM_EXTRACT', Path(__file__).resolve().parents[1]/'osm-foot/madrid-latest.osm.pbf'))
PAIR = re.compile(r'"((?:[^"\\]|\\.)*)"=>"((?:[^"\\]|\\.)*)"')
NOT_TAGS = ('osm_id', 'osm_way_id', 'z_order', 'geometry', 'other_tags')


def tags_of(row):
    """GDAL puts some tags in columns and the rest together in 'other_tags'."""
    tags = {k: v for k, v in row.items() if k not in NOT_TAGS and isinstance(v, str) and v}
    if isinstance(row.get('other_tags'), str):
        tags.update((k.replace('\\"', '"'), v.replace('\\"', '"')) for k, v in PAIR.findall(row['other_tags']))
    return tags


def wanted(tags, query):
    return any(k in tags and (v is True or tags[k] == v or isinstance(v, (list, tuple, set)) and tags[k] in v)
               for k, v in query.items())


def is_area(tags):
    """Whether a closed way is a surface or only its edge, with the rules of osmnx."""
    if tags.get('area') == 'no':
        return False
    for tag in tags.keys() & _POLYGON_FEATURES.keys():
        rule, values = _POLYGON_FEATURES[tag]['polygon'], _POLYGON_FEATURES[tag].get('values', ())
        if rule == 'all' or (rule == 'passlist') == (tags[tag] in values):
            return True
    return False


def shape_of(geometry, tags, closed_way):
    if closed_way and geometry.geom_type == 'MultiPolygon' and len(geometry.geoms) == 1:
        geometry = geometry.geoms[0]
    if geometry.geom_type == 'LineString' and geometry.is_ring and is_area(tags):
        return Polygon(geometry)
    if closed_way and geometry.geom_type == 'Polygon' and not is_area(tags):
        return LineString(geometry.exterior)
    return geometry


def features_from_extract(polygon, query, extract=None):
    """polygon in longitude and latitude; query like the tags of osmnx."""
    extract, rows = Path(extract or EXTRACT), []
    if not extract.exists():
        raise FileNotFoundError(f'No hay extracto local de OpenStreetMap: {extract}')
    for layer in ('points', 'lines', 'multipolygons'):
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')  # relations cut by the edge of the extract
            data = pyogrio.read_dataframe(extract, layer=layer, bbox=polygon.bounds)
        for row in data.to_dict('records'):
            tags = tags_of(row)
            if row['geometry'] is not None and wanted(tags, query):
                way = layer == 'multipolygons' and isinstance(row.get('osm_way_id'), str)
                geometry = shape_of(row['geometry'], tags, way)
                if geometry.intersects(polygon):
                    rows.append(dict(tags, geometry=geometry))
    if not rows:
        raise RuntimeError('El extracto local de OpenStreetMap no cubre esa zona')
    return gpd.GeoDataFrame(pd.DataFrame(rows), geometry='geometry', crs=4326)

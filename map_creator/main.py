import os
import sys
from pathlib import Path


import re
import argparse
import json
from collections import defaultdict

import geopandas as gpd
import numpy as np
import osmnx as ox
import pandas as pd
import rasterio
from PIL import Image
from rasterio.features import rasterize
from rasterio.transform import from_origin
from shapely.geometry import (
    LineString,
    MultiLineString,
    MultiPolygon,
    Point,
    Polygon,
    box,
)


# Encuadre centrado en Loranca, Fuenlabrada (latitud, longitud).
# Se conserva aproximadamente la extension anterior: 470 x 410 metros.
POINT_A = (40.2984075, -3.8393466)
POINT_B = (40.2950745, -3.8341876)

RESOLUTION_M = 0.25
MAP_PADDING_M = 20.0
# Nav2 ya deja su propio margen: engordar aqui las tapias cerraba las aceras de 1,8 m con un arbol.
OBSTACLE_CLEARANCE_M = 0.10
DEFAULT_SIDEWALK_WIDTH_M = 1.80
MARKER_RADIUS_M = 2.0

# Convencion nav2_costmap_2d: cuanto menor, mejor.
# 0 = libre, 1..252 = coste creciente, 253 = obstaculo inscrito,
# 254 = obstaculo letal y 255 = desconocido.
LETHAL = np.uint8(254)
UNKNOWN = np.uint8(255)

PEDESTRIAN_HIGHWAYS = {
    "footway",
    "path",
    "pedestrian",
    "living_street",
    "steps",
    "corridor",
    "track",
    "bridleway",
    "cycleway",
}

ROAD_WIDTHS_M = {
    "motorway": 10.0,
    "trunk": 8.0,
    "primary": 7.4,
    "secondary": 7.4,
    "tertiary": 6.8,
    "residential": 6.2,
    "unclassified": 6.2,
    "service": 4.0,
}

# Clases de walkable.npz. Nico planifica su camino a pie con ellas (walk_route.py).
OTHER, FOOT, CROSSING, SHARED, ROADWAY, BLOCKED = range(6)
# Costes altos taparian el margen que Nav2 deja alrededor de los obstaculos.
SHARED_COST = 90
UNDESCRIBED_COST = 150
GATE_COST = 60
CROSSING_COST = 60  # cual cruzar ya lo decide walk_route.py
# Una acera que atraviesa la bocacalle de una via pequena es un cruce de esquina aunque OSM no lo dibuje.
CORNER_CROSSING_ROADS = {"living_street", "residential", "unclassified", "service"}

BLOCKING_BARRIERS = {
    "fence",
    "wall",
    "hedge",
    "retaining_wall",
    "guard_rail",
    "jersey_barrier",
    "city_wall",
}

# Por donde se entra en un sitio vallado, y metros a cada lado de ese punto.
GATES = {"gate", "entrance", "kissing_gate", "sally_port"}
GATE_REACH_M = 0.8

POINT_OBSTACLES = {
    "bollard",
    "block",
    "cycle_barrier",
    "swing_gate",
    "lift_gate",
    "stile",
    "turnstile",
}


def text_tag(row, key, default=""):
    value = row.get(key, default)
    if isinstance(value, (list, tuple, set)):
        value = value[0] if value else default
    if value is None or (not isinstance(value, str) and bool(pd.isna(value))):
        return default
    return str(value).strip().lower()


def number_tag(row, *keys, default=None):
    """Lee el primer numero de una etiqueta OSM, aceptando coma y unidades."""
    for key in keys:
        value = text_tag(row, key)
        if not value:
            continue
        match = re.search(r"\d+(?:[.,]\d+)?", value)
        if match:
            result = float(match.group(0).replace(",", "."))
            if "ft" in value or "feet" in value or "'" in value:
                result *= 0.3048
            return result
    return default


def is_blocked(row):
    return text_tag(row, "foot") in {"no", "private"} or text_tag(
        row, "access"
    ) in {"no", "private"}


def surface_penalty(row):
    surface = text_tag(row, "surface")
    smoothness = text_tag(row, "smoothness")

    if surface in {"sett", "cobblestone", "unhewn_cobblestone", "metal", "wood"}:
        penalty = 28
    elif surface in {"compacted", "fine_gravel", "pebblestone"}:
        penalty = 20
    elif surface in {
        "unpaved",
        "gravel",
        "ground",
        "dirt",
        "earth",
        "sand",
        "grass",
        "mud",
        "woodchips",
    }:
        penalty = 48
    else:
        penalty = 0

    penalty += {
        "intermediate": 10,
        "bad": 25,
        "very_bad": 45,
        "horrible": 70,
        "very_horrible": 90,
        "impassable": 140,
    }.get(smoothness, 0)
    return penalty


def width_penalty(width_m):
    if width_m is None:
        return 0
    if width_m < 0.90:
        return 65
    if width_m < 1.20:
        return 35
    if width_m < 1.50:
        return 15
    return 0


def crossing_cost(row):
    crossing = text_tag(row, "crossing")
    markings = text_tag(row, "crossing:markings")
    tactile = text_tag(row, "tactile_paving")
    kerb = text_tag(row, "kerb")

    cost = 72 if crossing in {"traffic_signals", "controlled"} else 105
    if crossing in {"unmarked", "no"} or markings in {"no", "unmarked"}:
        cost += 25
    if tactile == "yes":
        cost -= 10
    elif tactile in {"no", "incorrect"}:
        cost += 15
    if kerb in {"raised", "yes", "rolled"}:
        cost += 45
    elif kerb in {"lowered", "flush", "no"}:
        cost -= 5
    return min(max(cost, 55), 220)


def pedestrian_cost(row, highway):
    footway = text_tag(row, "footway")
    width_m = number_tag(row, "width", "est_width")

    if footway == "crossing" or highway == "crossing":
        base = crossing_cost(row)
    elif footway == "sidewalk":
        base = 12
    elif highway == "pedestrian":
        base = 18
    elif highway in {"footway", "corridor"}:
        base = 28
    elif highway == "path":
        base = 52
    elif highway == "cycleway":
        base = 68
    elif highway in {"track", "bridleway"}:
        base = 105
    elif highway == "living_street":
        base = 118
    elif highway == "steps":
        base = 175
        if text_tag(row, "handrail") == "no":
            base += 20
    else:
        base = 80

    if text_tag(row, "lit") == "no":
        base += 8
    return min(base + surface_penalty(row) + width_penalty(width_m), 245)


def geometry_with_width(geometry, width_m):
    if isinstance(geometry, (Polygon, MultiPolygon)):
        return geometry
    if isinstance(geometry, (LineString, MultiLineString)):
        return geometry.buffer(width_m / 2.0, cap_style="flat", join_style="round")
    return None


def default_path_width(row, highway):
    explicit = number_tag(row, "width", "est_width")
    if explicit is not None:
        return min(max(explicit, 0.5), 15.0)
    if text_tag(row, "footway") == "sidewalk":
        return DEFAULT_SIDEWALK_WIDTH_M
    return {
        "pedestrian": 5.0,
        "living_street": 5.0,
        "footway": 1.8,
        "corridor": 1.8,
        "path": 1.4,
        "cycleway": 2.2,
        "track": 2.5,
        "bridleway": 1.5,
        "steps": 1.4,
    }.get(highway, 1.5)


def road_width(row):
    """Ancho de calzada. En la duda, ancho: la acera estimada queda mas cerca de la fachada que de los coches."""
    explicit = number_tag(row, "width")
    if explicit is not None:
        return min(max(explicit, 2.0), 20.0)
    lanes = number_tag(row, "lanes")
    highway = text_tag(row, "highway")
    if highway in {"living_street", "residential"} and (lanes or 1) == 1 and text_tag(row, "oneway") == "yes":
        return 4.0 if highway == "living_street" else 5.6
    if highway == "living_street":
        return max(6.2, lanes * 3.4 + 0.6 if lanes else 0.0)
    return lanes * 3.4 + 0.6 if lanes else ROAD_WIDTHS_M.get(highway.removesuffix("_link"), 5.0)


def is_calm(row):
    """Calle residencial (S-28): el peaton puede ir por toda la calzada y tiene prioridad. Maximo, 20 km/h."""
    speed = re.fullmatch(r"\d+", text_tag(row, "maxspeed", "20"))
    return text_tag(row, "highway") == "living_street" and speed is not None and int(speed[0]) <= 20


def road_kind(row):
    """ROADWAY: tiene coches y no se pisa. SHARED: sin acera, se camina por ella. None: no es una calle."""
    highway = text_tag(row, "highway")
    if highway == "living_street":
        return ROADWAY if sidewalk_sides(row) or text_tag(row, "sidewalk") == "separate" else SHARED
    if highway == "service":
        return SHARED
    return ROADWAY if highway.removesuffix("_link") in ROAD_WIDTHS_M else None


def lines_of(geometry):
    if isinstance(geometry, LineString):
        return [geometry]
    return [g for g in getattr(geometry, "geoms", []) if isinstance(g, LineString)]


def classify_streets(features, clip_polygon):
    """Calzadas, calles compartidas y cruces que se deducen de las aceras: (geometrias, cruces por coste)."""
    streets = []
    for index, row in features.iterrows():
        kind = road_kind(row)
        if kind is not None and isinstance(row.geometry, (LineString, MultiLineString)) \
                and text_tag(row, "tunnel") != "yes" and text_tag(row, "area") != "yes":
            streets.append((index, row, kind, row.geometry.buffer(road_width(row) / 2.0)))
    crossings = []

    def add(line, width, cost, own=None, allowed=None):
        for index, row, kind, area in streets:
            if index == own or kind != ROADWAY or not line.intersects(area):
                continue
            if allowed is not None and text_tag(row, "highway") not in allowed:
                continue
            for part in lines_of(line.intersection(area)):
                # Mas largo que esto no cruza la calle: va por dentro de ella.
                if 1.0 < part.length <= 1.5 * road_width(row):
                    crossings.append((part, width, cost))

    for index, row in features.iterrows():
        highway = text_tag(row, "highway")
        if highway in {"footway", "pedestrian", "path"} and not is_blocked(row):
            for line in lines_of(row.geometry):
                add(line, max(2.0, default_path_width(row, highway)), crossing_cost(row))
    for index, row, kind, _ in streets:
        if not is_blocked(row):
            for line in sidewalk_lines(row.geometry, row):
                add(line[0], line[1], 150, own=index, allowed=CORNER_CROSSING_ROADS)
    calm = [g.intersection(clip_polygon) for _, row, k, g in streets if k == ROADWAY and is_calm(row)]
    busy = [g.intersection(clip_polygon) for _, row, k, g in streets if k == ROADWAY and not is_calm(row)]
    return ([g.intersection(clip_polygon) for _, _, k, g in streets if k == ROADWAY],
            [g.intersection(clip_polygon) for _, _, k, g in streets if k == SHARED], crossings, (calm, busy))


def sidewalk_sides(row):
    """Devuelve lados OSM; left/right siguen la direccion del way."""
    sides = set()
    generic = text_tag(row, "sidewalk")
    if generic in {"both", "yes"}:
        sides.update(("left", "right"))
    elif generic in {"left", "right"}:
        sides.add(generic)

    for side in ("left", "right"):
        value = text_tag(row, f"sidewalk:{side}")
        if value in {"yes", "sidewalk", "both"}:
            sides.add(side)
        elif value in {"no", "none", "separate"}:
            sides.discard(side)
    return sides


def offset_sidewalks(geometry, row):
    return [line.buffer(width / 2.0, cap_style="flat") for line, width in sidewalk_lines(geometry, row)]


def sidewalk_lines(geometry, row):
    """Eje y ancho de las aceras que OSM solo anota como etiqueta de la calle."""
    if not isinstance(geometry, (LineString, MultiLineString)):
        return []

    lines = list(geometry.geoms) if isinstance(geometry, MultiLineString) else [geometry]
    result = []
    for side in sidewalk_sides(row):
        sidewalk_width = number_tag(
            row,
            f"sidewalk:{side}:width",
            "sidewalk:width",
            default=DEFAULT_SIDEWALK_WIDTH_M,
        )
        sidewalk_width = min(max(sidewalk_width, 0.6), 6.0)
        distance = road_width(row) / 2.0 + sidewalk_width / 2.0 + 0.10
        signed_distance = distance if side == "left" else -distance
        for line in lines:
            offset = line.offset_curve(signed_distance, join_style="round")
            if not offset.is_empty:
                result.append((offset, sidewalk_width))
    return result


def burn_min(costmap, geometries_by_cost, transform):
    for cost in sorted(geometries_by_cost, reverse=True):
        geometries = [g for g in geometries_by_cost[cost] if g is not None and not g.is_empty]
        if not geometries:
            continue
        mask = rasterize(
            [(geometry, 1) for geometry in geometries],
            out_shape=costmap.shape,
            fill=0,
            transform=transform,
            all_touched=True,
            dtype=np.uint8,
        )
        costmap[mask == 1] = np.minimum(costmap[mask == 1], cost)


def build_query_polygon():
    lat1, lon1 = POINT_A
    lat2, lon2 = POINT_B
    points = gpd.GeoDataFrame(
        {"name": ["punto_a", "punto_b"]},
        geometry=[Point(lon1, lat1), Point(lon2, lat2)],
        crs="EPSG:4326",
    )
    metric_crs = points.estimate_utm_crs()
    metric_points = points.to_crs(metric_crs)

    west, east = sorted((lon1, lon2))
    south, north = sorted((lat1, lat2))
    base = gpd.GeoSeries([box(west, south, east, north)], crs="EPSG:4326")
    clip_polygon = base.to_crs(metric_crs).iloc[0].buffer(MAP_PADDING_M)
    query_polygon = gpd.GeoSeries([clip_polygon], crs=metric_crs).to_crs(4326).iloc[0]
    return points, metric_points, metric_crs, clip_polygon, query_polygon


def download_osm(query_polygon, metric_crs, clip_polygon, local=False):
    ox.settings.use_cache = True
    ox.settings.cache_folder = str(Path(__file__).resolve().parent / "cache")
    ox.settings.requests_timeout = 180
    tags = {
        "highway": True,
        "building": True,
        "barrier": True,
        "natural": ["water", "cliff"],
        "waterway": True,
        "landuse": "construction",
    }
    if local:
        from local_osm import features_from_extract
        features = features_from_extract(query_polygon, tags).to_crs(metric_crs)
    else:
        features = ox.features_from_polygon(query_polygon, tags=tags).to_crs(metric_crs)
    features = features[features.geometry.notna() & ~features.geometry.is_empty].copy()
    features.geometry = features.geometry.make_valid()
    return gpd.clip(features, clip_polygon, keep_geom_type=False)


def region_features(args, query_polygon, metric_crs, clip_polygon, progress):
    """OSM de una zona nueva. El servidor publico es para uso manual y a menudo esta saturado: lo que ya se bajo
    para otra ruta se vuelve a usar durante un mes, y si no responde vale aunque sea mas antiguo o, para una zona
    nueva, el extracto que usa OSRM."""
    from route_cache import load_features, saved_region
    # output_actions/<objetivo>/route_cache; un mapa suelto, como el primero al arrancar, tambien aprovecha lo de las rutas
    routes = args.cache_dir.parent.parent if args.cache_dir else args.output_dir.resolve().parent
    saved = saved_region(routes, clip_polygon, metric_crs, days=30)
    if saved is None:
        progress(0.05, "Descargando OSM")
        try:
            return download_osm(query_polygon, metric_crs, clip_polygon)
        except Exception as error:
            saved = saved_region(routes, clip_polygon, metric_crs)
            if saved is None:
                print(f"OSM no se ha podido descargar ({type(error).__name__}): se lee del extracto local", flush=True)
                progress(0.05, "El servidor de OSM no responde: leyendo el mapa del disco")
                return download_osm(query_polygon, metric_crs, clip_polygon, local=True)
    progress(0.05, f"OSM ya descargado: {saved}")
    return load_features(saved, clip_polygon, metric_crs)


def classify_walkable(features, clip_polygon):
    shapes = defaultdict(list)
    explicit_count = 0
    inferred_count = 0

    for _, row in features.iterrows():
        highway = text_tag(row, "highway")
        geometry = row.geometry

        road = road_kind(row)
        if highway in PEDESTRIAN_HIGHWAYS and road is None and not is_blocked(row):
            # Ciclovias/pistas ecuestres solo se aceptan si OSM autoriza al peaton.
            if highway in {"cycleway", "bridleway", "track"} and text_tag(
                row, "foot"
            ) not in {"yes", "designated", "permissive"}:
                continue
            width = default_path_width(row, highway)
            walk_geometry = geometry_with_width(geometry, width)
            if walk_geometry is not None:
                shapes[pedestrian_cost(row, highway)].append(
                    walk_geometry.intersection(clip_polygon)
                )
                explicit_count += 1

        # Una acera sidewalk=* va junto a la calzada, no sobre su eje.
        if road is not None and not is_blocked(row):
            for sidewalk in offset_sidewalks(geometry, row):
                width = DEFAULT_SIDEWALK_WIDTH_M
                cost = 38 + surface_penalty(row) + width_penalty(width)
                shapes[min(cost, 180)].append(sidewalk.intersection(clip_polygon))
                inferred_count += 1

    return shapes, explicit_count, inferred_count


def straight_crossings(candidates, classes, transform):
    """Cada cruce, en linea recta de acera a acera. Se descartan los que acaban en mitad de la calzada."""
    def kind(x, y):
        column, row = ~transform * (x, y)
        row, column = int(np.floor(row)), int(np.floor(column))
        inside = 0 <= row < classes.shape[0] and 0 <= column < classes.shape[1]
        return classes[row, column] if inside else ROADWAY

    result = []
    for line, width, cost in sorted(candidates, key=lambda c: c[2]):
        (ax, ay), (bx, by) = line.coords[0], line.coords[-1]
        length = float(np.hypot(bx - ax, by - ay))
        if length < 1.0:
            continue
        ux, uy = (bx - ax) / length, (by - ay) / length
        middle = np.array([(ax + bx) / 2, (ay + by) / 2])
        ends = []
        for sign in (-1.0, 1.0):
            for step in np.arange(0.0, 14.0, 0.1):
                x, y = middle + sign * step * np.array([ux, uy])
                if kind(x, y) in (FOOT, SHARED):
                    # Un paso mas adentro, para no quedarse en el bordillo.
                    ends.append((x + sign * 0.3 * ux, y + sign * 0.3 * uy))
                    break
                if kind(x, y) == BLOCKED:
                    break
        if len(ends) < 2:
            continue
        found = LineString(ends)
        if not 2.0 < found.length <= 18.0:
            continue
        if any(found.hausdorff_distance(other) < 2.0 or found.reverse().hausdorff_distance(other) < 2.0
               for other, _, _ in result):
            continue
        result.append((found, width, cost))
    return result


def with_lights(features, lines):
    """Si OSM pone un semaforo de peatones en el cruce. Entonces lo hay, aunque la camara no lo encuentre."""
    lit = [row.geometry for _, row in features[features.geometry.geom_type == "Point"].iterrows()
           # Muchos son un solo punto con el de los coches: highway=traffic_signals, crossing=traffic_signals.
           if text_tag(row, "highway") in {"crossing", "traffic_signals"}
           and (text_tag(row, "crossing") == "traffic_signals" or text_tag(row, "crossing:signals") == "yes")]
    return np.array([any(line.distance(p) < 3.0 for p in lit) for line in lines], dtype=bool)


def without_lights(features, lines):
    """Si OSM dice que el cruce no tiene semaforo. False: tiene, o no se sabe."""
    points = features[features.geometry.geom_type == "Point"]
    plain, lit = [], []
    for _, row in points.iterrows():
        highway, crossing = text_tag(row, "highway"), text_tag(row, "crossing")
        if highway == "traffic_signals" or crossing == "traffic_signals" or text_tag(row, "crossing:signals") == "yes":
            lit.append(row.geometry)
        elif highway == "crossing" and (crossing in {"uncontrolled", "marked", "unmarked", "zebra"}
                                        or text_tag(row, "crossing:signals") == "no"):
            plain.append(row.geometry)
    return np.array([any(line.distance(p) < 3.0 for p in plain) and not any(line.distance(p) < 30.0 for p in lit)
                     for line in lines], dtype=bool)


def classify_crossing_points(features, clip_polygon):
    """Pasos que OSM marca con un punto sobre la calle: (linea, ancho, coste)."""
    shapes = []
    highway = features.get(
        "highway", pd.Series(index=features.index, dtype=object)
    )
    crossings = features[highway.astype(str).str.lower().eq("crossing")]
    roads = features[
        highway.notna()
        & ~highway.astype(str).str.lower().isin((PEDESTRIAN_HIGHWAYS - {"living_street"}) | {"crossing"})
        & features.geometry.geom_type.isin({"LineString", "MultiLineString"})
    ]

    for _, row in crossings.iterrows():
        if isinstance(row.geometry, Point) and not is_blocked(row):
            if not roads.empty:
                distances = roads.geometry.distance(row.geometry)
                road = roads.loc[distances.idxmin()]
                road_geometry = road.geometry
                if isinstance(road_geometry, MultiLineString):
                    road_geometry = min(
                        road_geometry.geoms, key=lambda line: line.distance(row.geometry)
                    )

                position = road_geometry.project(row.geometry)
                before = road_geometry.interpolate(max(0.0, position - 1.0))
                after = road_geometry.interpolate(min(road_geometry.length, position + 1.0))
                dx = after.x - before.x
                dy = after.y - before.y
                length = float(np.hypot(dx, dy))
                if length > 0:
                    # Normal al eje de la calle, prolongada hasta ambas aceras.
                    nx, ny = -dy / length, dx / length
                    half_length = road_width(road) / 2.0 + DEFAULT_SIDEWALK_WIDTH_M + 0.5
                    center = row.geometry
                    crossing_axis = LineString(
                        [
                            (center.x - nx * half_length, center.y - ny * half_length),
                            (center.x + nx * half_length, center.y + ny * half_length),
                        ]
                    )
                    shapes.append((crossing_axis, 2.4, crossing_cost(row)))
    return shapes, len(crossings)


def gate_geometries(features):
    """Donde se abre una valla: en sus puertas y donde llega a ella un camino para peatones, aunque OSM no dibuje la puerta.
    Si luego esta cerrada, el LiDAR la ve y Nico busca otro camino."""
    kinds = [text_tag(row, "barrier") for _, row in features.iterrows()]
    fences = features[[kind in BLOCKING_BARRIERS for kind in kinds]]
    if fences.empty:
        return []
    fences = fences.geometry.union_all()
    gates = []
    for kind, (_, row) in zip(kinds, features.iterrows()):
        if is_blocked(row) or text_tag(row, "locked") == "yes":
            continue
        highway = text_tag(row, "highway")
        if kind in GATES and isinstance(row.geometry, Point):
            if fences.distance(row.geometry) < 0.5:
                gates.append(row.geometry.buffer(GATE_REACH_M))
        elif highway in {"footway", "path", "pedestrian", "steps", "corridor"}:
            for line in lines_of(row.geometry):
                met = line.intersection(fences)
                for place in getattr(met, "geoms", [met]):
                    if isinstance(place, Point):
                        gates.append(place.buffer(max(GATE_REACH_M, default_path_width(row, highway) / 2.0)))
    return gates


def fence_geometries(features):
    return [row.geometry.buffer(OBSTACLE_CLEARANCE_M) for _, row in features.iterrows()
            if text_tag(row, "barrier") in BLOCKING_BARRIERS]


def obstacle_geometries(features, clip_polygon, gates=()):
    opened = gpd.GeoSeries(list(gates)).union_all() if gates else None
    obstacles = []
    for _, row in features.iterrows():
        geometry = row.geometry
        barrier = text_tag(row, "barrier")
        building = text_tag(row, "building")
        natural = text_tag(row, "natural")
        waterway = text_tag(row, "waterway")
        landuse = text_tag(row, "landuse")

        if building and building != "no":
            obstacles.append(geometry.buffer(OBSTACLE_CLEARANCE_M))
        elif barrier in BLOCKING_BARRIERS:
            fence = geometry.buffer(OBSTACLE_CLEARANCE_M)
            obstacles.append(fence if opened is None else fence.difference(opened))
        elif barrier in POINT_OBSTACLES and isinstance(geometry, Point):
            obstacles.append(geometry.buffer(max(OBSTACLE_CLEARANCE_M, 0.5)))
        elif natural in {"water", "cliff"} or waterway or landuse == "construction":
            buffer_m = OBSTACLE_CLEARANCE_M if geometry.geom_type.endswith("Polygon") else 1.0
            obstacles.append(geometry.buffer(buffer_m))

    return [g.intersection(clip_polygon) for g in obstacles if not g.is_empty]


def make_visual(costmap, points, transform):
    rgb = np.zeros((3, *costmap.shape), dtype=np.uint8)
    unknown = costmap == UNKNOWN
    obstacle = costmap == LETHAL
    traversable = costmap < LETHAL

    rgb[:, unknown] = np.array([55, 55, 55], dtype=np.uint8)[:, None]
    rgb[:, obstacle] = np.array([0, 0, 0], dtype=np.uint8)[:, None]

    # Verde claro -> amarillo -> naranja segun aumenta el coste.
    costs = costmap[traversable].astype(np.float32)
    ratio = np.clip(costs / 220.0, 0.0, 1.0)
    rgb[0, traversable] = (80 + 175 * ratio).astype(np.uint8)
    rgb[1, traversable] = (235 - 120 * ratio).astype(np.uint8)
    rgb[2, traversable] = (115 - 95 * ratio).astype(np.uint8)

    for point, color in zip(points.geometry, ((0, 90, 255), (255, 30, 30))):
        mask = rasterize(
            [(point.buffer(MARKER_RADIUS_M), 1)],
            out_shape=costmap.shape,
            fill=0,
            transform=transform,
            all_touched=True,
            dtype=np.uint8,
        )
        for band, value in enumerate(color):
            rgb[band, mask == 1] = value
    return rgb


def write_outputs(costmap, visual, transform, metric_crs):
    common = {
        "driver": "GTiff",
        "height": costmap.shape[0],
        "width": costmap.shape[1],
        "dtype": "uint8",
        "crs": metric_crs,
        "transform": transform,
        "compress": "deflate",
        "tiled": True,
    }
    with rasterio.open("costmap_costes.tif", "w", count=1, nodata=255, **common) as dst:
        dst.write(costmap, 1)
        dst.update_tags(
            COST_CONVENTION="lower_is_better",
            OBSTACLE="254",
            UNKNOWN="255",
            WARNING="OSM / optional PNOA RGB heuristics; validate candidates in the field",
        )

    with rasterio.open("costmap_peatonal.tif", "w", count=3, **common) as dst:
        dst.write(visual)
        dst.update_tags(
            BLUE="point A",
            RED="point B",
            DARK_GRAY="unknown or unmapped",
            BLACK="mapped obstacle",
        )


def write_nav2_outputs(costmap, transform):
    """Exporta una OccupancyGrid graduada para nav2_map_server."""
    traversable = costmap < LETHAL
    obstacle = costmap == LETHAL
    unknown = costmap == UNKNOWN

    # En imagenes ROS: blanco=libre, negro=ocupado. El canal alpha marca
    # desconocido y mode=scale conserva los costes intermedios.
    gray = np.full(costmap.shape, 127, dtype=np.uint8)
    gray[traversable] = np.rint(
        255.0 * (1.0 - costmap[traversable].astype(np.float32) / 252.0)
    ).clip(0, 255).astype(np.uint8)
    gray[obstacle] = 0
    # Lo que nadie ha descrito es caro, no "desconocido": el LiDAR convertiria lo desconocido en libre.
    gray[unknown] = np.uint8(round(255.0 * (1.0 - UNDESCRIBED_COST / 252.0)))

    rgba = np.stack((gray, gray, gray, np.full_like(gray, 255)))

    Image.fromarray(np.moveaxis(rgba, 0, -1), mode="RGBA").save("costmap_nav2.png")

    origin_x = transform.c
    origin_y = transform.f + transform.e * costmap.shape[0]
    map_yaml = (
        "image: costmap_nav2.png\n"
        "mode: scale\n"
        f"resolution: {abs(transform.a):.6f}\n"
        f"origin: [{origin_x:.6f}, {origin_y:.6f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.99\n"
        "free_thresh: 0.01\n"
    )
    map_yaml_path = Path("costmap_nav2.yaml").resolve()
    map_yaml_path.write_text(map_yaml, encoding="ascii")

    params_yaml = (
        "map_server:\n"
        "  ros__parameters:\n"
        f"    yaml_filename: {map_yaml_path}\n"
        "    frame_id: map\n"
        "    topic_name: map\n"
        "    use_sim_time: false\n"
    )
    Path("map_server_params.yaml").write_text(params_yaml, encoding="ascii")


def main():
    global POINT_A, POINT_B, RESOLUTION_M
    parser = argparse.ArgumentParser(description="Costmap OSM + ortofoto PNOA")
    parser.add_argument("--point-a", nargs=2, type=float, default=POINT_A)
    parser.add_argument("--point-b", nargs=2, type=float, default=POINT_B)
    parser.add_argument("--resolution", type=float, default=RESOLUTION_M)
    parser.add_argument("--progress-json", action="store_true")
    parser.add_argument("--osm-only", action="store_true")
    parser.add_argument("--prepare-cache", action="store_true")
    parser.add_argument("--cache-dir", type=Path)
    parser.add_argument("--expansion-m", type=float, default=3.0)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent / "output_hybrid")
    args = parser.parse_args()
    if args.cache_dir:
        args.cache_dir = args.cache_dir.expanduser().resolve()
    if args.prepare_cache and args.cache_dir is None:
        parser.error('--prepare-cache requiere --cache-dir')
    POINT_A, POINT_B = tuple(args.point_a), tuple(args.point_b)
    RESOLUTION_M = args.resolution
    if not np.isfinite(RESOLUTION_M) or RESOLUTION_M <= 0:
        parser.error("--resolution debe ser finita y > 0")
    for lat, lon in (POINT_A, POINT_B):
        if not (-80 < lat < 84 and -180 <= lon <= 180):
            parser.error("Coordenadas WGS84 fuera del rango UTM")
    if POINT_A[0] == POINT_B[0] or POINT_A[1] == POINT_B[1]:
        parser.error("Las esquinas deben definir un area")
    def progress(value, stage):
        if args.progress_json:
            print("MAP_PROGRESS " + json.dumps(dict(progress=value, stage=stage)), flush=True)
    if not np.isfinite(args.expansion_m) or args.expansion_m < 0:
        parser.error("--expansion-m debe ser finito y >= 0")
    base_dir = Path(__file__).resolve().parent
    args.output_dir.mkdir(parents=True, exist_ok=True)
    os.chdir(args.output_dir)
    _, metric_points, metric_crs, clip_polygon, query_polygon = build_query_polygon()
    minx, miny, maxx, maxy = clip_polygon.bounds
    if not args.prepare_cache and np.ceil((maxx-minx)/RESOLUTION_M) * np.ceil((maxy-miny)/RESOLUTION_M) > 16000000:
        parser.error("Mapa demasiado grande: limite de 16 millones de celdas")
    if args.cache_dir and not args.prepare_cache:
        from route_cache import load_features
        progress(0.05, "Leyendo OSM desde cache local")
        features = load_features(args.cache_dir, clip_polygon, metric_crs)
    else:
        features = region_features(args, query_polygon, metric_crs, clip_polygon, progress)
    if args.prepare_cache:
        from route_cache import save_cache
        cache_transform = from_origin(minx, maxy, RESOLUTION_M, RESOLUTION_M)
        cache_shape = None
        if not args.osm_only:
            progress(0.30, "Descargando ortofoto de toda la ruta por bloques")
            cache_shape = (int(np.ceil((maxy-miny)/RESOLUTION_M)),
                           int(np.ceil((maxx-minx)/RESOLUTION_M)))
        save_cache(args.cache_dir, features, clip_polygon, metric_crs,
                   transform=cache_transform, imagery_shape=cache_shape,
                   tile_cache=base_dir / 'cache' / 'pnoa', progress=progress)
        progress(1.0, "Cache de ruta preparada")
        return
    progress(0.30, "Rasterizando caminos y obstaculos OSM")

    minx, miny, maxx, maxy = clip_polygon.bounds
    width = int(np.ceil((maxx - minx) / RESOLUTION_M))
    height = int(np.ceil((maxy - miny) / RESOLUTION_M))
    transform = from_origin(minx, maxy, RESOLUTION_M, RESOLUTION_M)
    costmap = np.full((height, width), UNKNOWN, dtype=np.uint8)

    walkable, explicit_count, inferred_count = classify_walkable(features, clip_polygon)
    crossing_points, crossing_count = classify_crossing_points(features, clip_polygon)
    roadways, shared, corner_crossings, (calm, busy) = classify_streets(features, clip_polygon)

    def mask_of(geometries, all_touched=False):
        geometries = [(g, 1) for g in geometries if g is not None and not g.is_empty]
        if not geometries:
            return np.zeros(costmap.shape, dtype=bool)
        return rasterize(geometries, out_shape=costmap.shape, transform=transform, fill=0,
                         all_touched=all_touched, dtype=np.uint8).astype(bool)

    burn_min(costmap, walkable, transform)
    classes = np.where(costmap < LETHAL, FOOT, OTHER).astype(np.uint8)
    shared_mask = mask_of(shared) & (classes == OTHER)
    costmap[shared_mask], classes[shared_mask] = SHARED_COST, SHARED
    # La calzada no se pisa, ni para rodear un obstaculo; solo se atraviesa por un cruce.
    roadway = mask_of(roadways)
    costmap[roadway], classes[roadway] = LETHAL, ROADWAY

    gates = gate_geometries(features)
    gate_mask = mask_of(gates) & (classes == OTHER)
    costmap[gate_mask], classes[gate_mask] = GATE_COST, FOOT
    fences = [g for g in fence_geometries(features) if gates]
    opened = mask_of([fence.intersection(gate) for fence in fences for gate in gates])
    obstacles = obstacle_geometries(features, clip_polygon, gates)
    if obstacles:
        obstacle_mask = rasterize(
            [(geometry, 1) for geometry in obstacles],
            out_shape=costmap.shape,
            fill=0,
            transform=transform,
            all_touched=RESOLUTION_M > 0.15,  # una valla fina no puede caer entre dos celdas grandes
            dtype=np.uint8,
        )
        costmap[obstacle_mask == 1] = LETHAL
        classes[obstacle_mask == 1] = BLOCKED
    crossings = straight_crossings(crossing_points + corner_crossings, classes, transform)
    layer = defaultdict(list)
    for line, width, cost in crossings:
        layer[cost].append(line.buffer(width / 2.0, cap_style="flat"))
    crossing_layer = np.full(costmap.shape, UNKNOWN, dtype=np.uint8)
    burn_min(crossing_layer, layer, transform)
    crossing_mask = (crossing_layer != UNKNOWN) & (classes == ROADWAY)
    costmap[crossing_mask], classes[crossing_mask] = CROSSING_COST, CROSSING

    if not args.osm_only:
        from satellite import load_imagery, fuse, write_debug, ATTRIBUTION
        print("Cargando ortofoto PNOA...", flush=True)
        if args.cache_dir:
            from route_cache import load_rgb
            progress(0.50, "Leyendo ortofoto desde cache local")
            rgb = load_rgb(args.cache_dir, costmap.shape, transform, metric_crs)
        else:
            progress(0.50, "Descargando ortofoto PNOA")
            rgb = load_imagery(costmap.shape, transform, metric_crs, base_dir / "cache" / "pnoa")
        progress(0.75, "Combinando OSM y ortofoto")
        # Prevent RGB candidates from opening roads or private areas.
        excluded_geometries = []
        for _, row in features.iterrows():
            highway = text_tag(row, "highway")
            if highway in ROAD_WIDTHS_M or is_blocked(row):
                geometry = geometry_with_width(row.geometry, road_width(row))
                if geometry is not None and not geometry.is_empty:
                    excluded_geometries.append(geometry)
        excluded = np.zeros(costmap.shape, dtype=bool)
        if excluded_geometries:
            excluded = rasterize([(g, 1) for g in excluded_geometries],
                                 out_shape=costmap.shape, transform=transform,
                                 all_touched=True, dtype=np.uint8).astype(bool)
        Image.fromarray(np.moveaxis(make_visual(costmap, metric_points, transform), 0, -1)).save("osm_only.png")
        costmap, provenance = fuse(costmap, rgb, excluded, RESOLUTION_M, args.expansion_m)
        if args.cache_dir is None:  # los mapas de una ruta son muchos y la ortofoto ya esta en su cache
            write_debug(rgb, provenance, transform, metric_crs)
        Path("ATTRIBUTION.txt").write_text(ATTRIBUTION + "\n", encoding="utf-8")
        print(f"Celdas candidatas anadidas por ortofoto: {np.count_nonzero(provenance == 2)}")
    progress(0.90, "Exportando mapa Nav2")
    visual = make_visual(costmap, metric_points, transform)
    write_outputs(costmap, visual, transform, metric_crs)
    write_nav2_outputs(costmap, transform)
    np.savez_compressed("walkable.npz", classes=classes, resolution=RESOLUTION_M,
                        origin=(transform.c, transform.f), crs=str(metric_crs),
                        crossings=np.array([[*line.coords[0], *line.coords[-1], cost]
                                            for line, _, cost in crossings]).reshape(-1, 5),
                        gates=opened & (classes == FOOT),
                        calm=mask_of(calm) & ~mask_of(busy) & (classes == ROADWAY),
                        unlit=without_lights(features, [line for line, _, _ in crossings]),
                        lit=with_lights(features, [line for line, _, _ in crossings]))

    known = int(np.count_nonzero(costmap != UNKNOWN))
    traversable = int(np.count_nonzero(costmap < LETHAL))
    total = costmap.size
    print(f"CRS metrico: {metric_crs}")
    print(f"Elementos peatonales explicitos: {explicit_count}")
    print(f"Aceras inferidas desde sidewalk=*: {inferred_count}")
    print(f"Cruces OSM detectados: {crossing_count}")
    print(f"Celdas conocidas: {known / total:.1%}; transitables: {traversable / total:.1%}")
    print("Escritos costmap_costes.tif y costmap_peatonal.tif")
    print("Escritos costmap_nav2.png, costmap_nav2.yaml y map_server_params.yaml")
    print("AVISO: validar sobre el terreno antes de usar para navegacion asistida.")
    progress(1.0, "Mapa generado")


if __name__ == "__main__":
    main()

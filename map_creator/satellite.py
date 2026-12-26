"""Georeferenced PNOA imagery and OSM-constrained RGB surface candidates."""
import hashlib
import io
import json
from pathlib import Path

import numpy as np
import requests
import rasterio
from PIL import Image
from rasterio.transform import array_bounds
from scipy import ndimage

SOURCE = "https://www.ign.es/wms-inspire/pnoa-ma"
ATTRIBUTION = "Ortofoto PNOA maxima actualidad: IGN/CNIG; OSM: OpenStreetMap contributors"


def load_imagery(shape, transform, crs, cache_dir):
    """Download tiles on the output grid, with matching pixel bounds and CRS."""
    height, width = shape
    cache_dir = Path(cache_dir)
    cache_dir.mkdir(parents=True, exist_ok=True)
    rgb = np.empty((height, width, 3), dtype=np.uint8)
    for row in range(0, height, 1024):
        for col in range(0, width, 1024):
            h, w = min(1024, height-row), min(1024, width-col)
            tile_transform = transform * rasterio.Affine.translation(col, row)
            params = dict(SERVICE="WMS", VERSION="1.3.0", REQUEST="GetMap",
                          LAYERS="OI.OrthoimageCoverage", STYLES="", FORMAT="image/png",
                          CRS=str(crs), WIDTH=w, HEIGHT=h,
                          BBOX=",".join(map(str, array_bounds(h, w, tile_transform))))
            key = hashlib.sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()
            path = cache_dir / f"{key}.png"
            if path.exists():
                data = path.read_bytes()
            else:
                response = requests.get(SOURCE, params=params, timeout=(15, 120))
                response.raise_for_status()
                data = response.content
            try:
                with Image.open(io.BytesIO(data)) as image:
                    if image.size != (w, h):
                        raise ValueError("Unexpected PNOA image size")
                    tile = np.asarray(image.convert("RGB"))
            except (OSError, ValueError) as exc:
                raise RuntimeError(f"Invalid PNOA tile: {data[:160]!r}") from exc
            if not path.exists():
                path.write_bytes(data)
            rgb[row:row+h, col:col+w] = tile
    return rgb


def fuse(osm, rgb, excluded, resolution, expansion_m=3.0):
    """Appearance rules, not semantic segmentation: ambiguous cells stay unknown."""
    if not np.isfinite(expansion_m) or expansion_m < 0:
        raise ValueError("expansion_m must be finite and nonnegative")
    values = rgb.astype(np.float32) / 255.0
    r, g, b = np.moveaxis(values, -1, 0)
    brightness = values.mean(axis=2)
    saturation = (values.max(axis=2)-values.min(axis=2)) / np.maximum(values.max(axis=2), 0.001)
    vegetation = (g > r*1.08) & (g > b*1.05) & (2*g-r-b > 0.06)
    shadow = brightness < 0.18
    neutral = (saturation < 0.22) & (brightness >= 0.25) & (brightness <= 0.90)
    neutral = ndimage.binary_opening(neutral, iterations=1)
    known = osm < 254
    result = osm.copy()
    uncertain = known & (vegetation | shadow)
    result[uncertain] = np.maximum(result[uncertain], 120)
    added = np.zeros(osm.shape, dtype=bool)
    if known.any() and expansion_m > 0:
        distance = ndimage.distance_transform_edt(~known, sampling=resolution)
        eligible = (osm == 255) & neutral & ~vegetation & ~excluded & (distance <= expansion_m)
        connected = ndimage.binary_propagation(known, mask=known | eligible)
        added = connected & eligible
        result[added] = 160
    provenance = np.zeros(osm.shape, dtype=np.uint8)
    provenance[known] = 1
    provenance[added] = 2
    provenance[uncertain] = 3
    provenance[osm == 254] = 4
    return result, provenance


def write_debug(rgb, provenance, transform, crs):
    for name, data in (("satellite.tif", np.moveaxis(rgb, -1, 0)),
                       ("provenance.tif", provenance[None])):
        with rasterio.open(name, "w", driver="GTiff", height=rgb.shape[0],
                           width=rgb.shape[1], count=data.shape[0], dtype="uint8",
                           crs=crs, transform=transform, compress="deflate") as dst:
            dst.write(data)
            dst.update_tags(ATTRIBUTION=ATTRIBUTION)
    colors = np.array([[70,70,70], [70,220,90], [255,165,0], [210,80,210], [0,0,0]], dtype=np.uint8)
    overlay = rgb.copy()
    mask = provenance > 0
    overlay[mask] = (0.5*rgb[mask] + 0.5*colors[provenance[mask]]).astype(np.uint8)
    Image.fromarray(rgb).save("satellite.png")
    Image.fromarray(overlay).save("hybrid_overlay.png")

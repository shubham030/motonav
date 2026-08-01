"""Optional real-map basemap: bake CARTO dark raster tiles under the route.

Opt-in (`--basemap`) because it needs the network AT REPORT TIME (like
`--bridge`). Tiles are downloaded once, cached to disk, and base64-embedded into
the HTML — so the finished report stays a single self-contained file with no
runtime requests. **Zero new dependencies** (urllib / base64 / math are stdlib).

The tile provider requires attribution, shown on the map:
    © OpenStreetMap contributors © CARTO
"""
from __future__ import annotations

import base64
import math
import os
import urllib.request
from typing import Optional

# CARTO "dark_all" — a near-black basemap that matches the dashboard, so the
# coloured lean/speed track glows on top of real roads.
TILE_URL = "https://a.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}.png"
ATTRIB = "© OpenStreetMap © CARTO"
_UA = "motonav/1.0 (+https://github.com/shubham030/motonav) ride-report basemap"

BBox = tuple[float, float, float, float]   # (min_lat, min_lon, max_lat, max_lon)


def _deg2tile(lat: float, lon: float, z: int) -> tuple[float, float]:
    """Slippy-map tile coordinate (fractional) for a lat/lon at zoom z."""
    n = 2 ** z
    latr = math.radians(max(-85.05, min(85.05, lat)))
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.log(math.tan(latr) + 1.0 / math.cos(latr)) / math.pi) / 2.0 * n
    return x, y


def _pad(bbox: BBox, frac: float = 0.04) -> BBox:
    min_lat, min_lon, max_lat, max_lon = bbox
    dlat = (max_lat - min_lat) * frac or 1e-4
    dlon = (max_lon - min_lon) * frac or 1e-4
    return (min_lat - dlat, min_lon - dlon, max_lat + dlat, max_lon + dlon)


def _pick_zoom(bbox: BBox, max_tiles: int,
               zmax: int = 16, zmin: int = 3) -> tuple[int, int, int, int, int]:
    """Highest zoom whose tile grid over bbox fits within `max_tiles`."""
    min_lat, min_lon, max_lat, max_lon = bbox
    for z in range(zmax, zmin - 1, -1):
        x0f, y0f = _deg2tile(max_lat, min_lon, z)   # top-left
        x1f, y1f = _deg2tile(min_lat, max_lon, z)   # bottom-right
        x0, y0 = int(math.floor(x0f)), int(math.floor(y0f))
        x1, y1 = int(math.floor(x1f)), int(math.floor(y1f))
        if (x1 - x0 + 1) * (y1 - y0 + 1) <= max_tiles:
            return z, x0, y0, x1, y1
    z = zmin
    x0f, y0f = _deg2tile(max_lat, min_lon, z)
    x1f, y1f = _deg2tile(min_lat, max_lon, z)
    return (z, int(math.floor(x0f)), int(math.floor(y0f)),
            int(math.floor(x1f)), int(math.floor(y1f)))


def _fetch(z: int, x: int, y: int, cache_dir: Optional[str],
           timeout: float) -> Optional[bytes]:
    """One tile PNG, from the on-disk cache if present, else the network."""
    n = 2 ** z
    if not (0 <= x < n and 0 <= y < n):
        return None
    path = os.path.join(cache_dir, f"{z}_{x}_{y}.png") if cache_dir else None
    if path and os.path.exists(path):
        try:
            with open(path, "rb") as f:
                return f.read()
        except OSError:
            pass
    req = urllib.request.Request(TILE_URL.format(z=z, x=x, y=y), headers={"User-Agent": _UA})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            data = r.read()
    except Exception:   # network/timeout/HTTP — the map just falls back
        return None
    if data[:4] != b"\x89PNG":
        return None
    if path:
        try:
            os.makedirs(cache_dir, exist_ok=True)
            with open(path, "wb") as f:
                f.write(data)
        except OSError:
            pass
    return data


def build(bbox: Optional[BBox], cache_dir: Optional[str] = None,
          max_tiles: int = 64, timeout: float = 12.0) -> Optional[dict]:
    """Fetch the tiles covering `bbox` at an auto-chosen zoom and return a
    payload `{z, tiles: [{x, y, uri}], attrib}` for the HTML — or None if the
    bbox is degenerate or every fetch failed (caller keeps the abstract map)."""
    if not bbox:
        return None
    if bbox[2] - bbox[0] < 1e-6 and bbox[3] - bbox[1] < 1e-6:
        return None   # a single point (or no fixes) earns no basemap
    z, x0, y0, x1, y1 = _pick_zoom(_pad(bbox), max_tiles)
    tiles = []
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            data = _fetch(z, x, y, cache_dir, timeout)
            if data:
                tiles.append({"x": x, "y": y,
                              "uri": "data:image/png;base64," + base64.b64encode(data).decode()})
    if not tiles:
        return None
    return {"z": z, "tiles": tiles, "attrib": ATTRIB}

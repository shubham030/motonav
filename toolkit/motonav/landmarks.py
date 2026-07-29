"""Turn a coordinate into a human label — without a hardcoded place table.

The old dashboards carried a hand-typed dict of Goa landmarks; it only labelled
one region's rides. Here labelling is data-driven and degrades gracefully:

1. if the caller supplies a landmarks file (name -> [lat, lon]), snap to the
   nearest within `snap_km`;
2. else if `online=True`, reverse-geocode via OpenStreetMap Nominatim (cached,
   best-effort — any failure falls through);
3. else (and always as the fallback) format the raw coordinate.

Nothing here is required to produce a report; it only prettifies labels.
"""
from __future__ import annotations

import json
import os
import urllib.parse
import urllib.request
from typing import Optional

from .geo import haversine_km

_CACHE: dict[tuple[float, float], str] = {}


def load_landmarks(path: Optional[str]) -> dict[str, tuple[float, float]]:
    """Load a {name: [lat, lon]} JSON file. Missing/unreadable -> {}."""
    if not path or not os.path.exists(path):
        return {}
    try:
        with open(path) as f:
            raw = json.load(f)
        return {str(k): (float(v[0]), float(v[1])) for k, v in raw.items()}
    except (ValueError, KeyError, IndexError, TypeError):
        return {}


def _reverse_geocode(lat: float, lon: float, timeout: float) -> Optional[str]:
    key = (round(lat, 3), round(lon, 3))
    if key in _CACHE:
        return _CACHE[key]
    params = urllib.parse.urlencode({
        "lat": f"{lat:.5f}", "lon": f"{lon:.5f}",
        "format": "json", "zoom": "14",
    })
    url = f"https://nominatim.openstreetmap.org/reverse?{params}"
    req = urllib.request.Request(url, headers={"User-Agent": "motonav-toolkit/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            data = json.load(r)
        addr = data.get("address", {})
        label = (addr.get("suburb") or addr.get("village") or addr.get("town")
                 or addr.get("city") or addr.get("county") or data.get("name"))
        if label:
            _CACHE[key] = label
            return label
    except Exception:
        return None
    return None


def label_point(
    lat: float,
    lon: float,
    landmarks: Optional[dict[str, tuple[float, float]]] = None,
    snap_km: float = 2.5,
    online: bool = False,
    timeout: float = 8.0,
) -> str:
    """Best available label for a coordinate (see module docstring)."""
    if landmarks:
        name, dist = min(
            ((k, haversine_km(lat, lon, v[0], v[1])) for k, v in landmarks.items()),
            key=lambda t: t[1],
        )
        if dist <= snap_km:
            return name
        return f"{name} +{dist:.0f}km"
    if online:
        label = _reverse_geocode(lat, lon, timeout)
        if label:
            return label
    return f"{lat:.4f}, {lon:.4f}"

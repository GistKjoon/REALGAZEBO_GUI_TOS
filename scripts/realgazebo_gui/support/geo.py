#!/usr/bin/env python3
"""Pure geodesy helpers: local ENU meters <-> WGS84, Web Mercator tiles.

The simulation world frame is anchored at an operator-chosen origin
(lat0, lon0): world x = meters east, world y = meters north. For the few-km
areas this console works at, the equirectangular approximation is accurate
to well under a meter.
"""

import math

EARTH_RADIUS = 6378137.0
TILE_SIZE = 256


def latlon_to_meters(origin_lat, origin_lon, lat, lon):
    """WGS84 -> local ENU meters relative to the origin."""
    x = math.radians(float(lon) - float(origin_lon)) * EARTH_RADIUS * math.cos(
        math.radians(float(origin_lat))
    )
    y = math.radians(float(lat) - float(origin_lat)) * EARTH_RADIUS
    return x, y


def meters_to_latlon(origin_lat, origin_lon, x, y):
    """Local ENU meters -> WGS84."""
    lat = float(origin_lat) + math.degrees(float(y) / EARTH_RADIUS)
    lon = float(origin_lon) + math.degrees(
        float(x) / (EARTH_RADIUS * math.cos(math.radians(float(origin_lat))))
    )
    return lat, lon


def latlon_to_tile(lat, lon, zoom):
    """WGS84 -> fractional Web Mercator tile coordinates."""
    n = 2.0 ** int(zoom)
    x = (float(lon) + 180.0) / 360.0 * n
    lat_r = math.radians(float(lat))
    y = (1.0 - math.log(math.tan(lat_r) + 1.0 / math.cos(lat_r)) / math.pi) / 2.0 * n
    return x, y


def tile_to_latlon(tile_x, tile_y, zoom):
    """NW corner of a Web Mercator tile -> WGS84."""
    n = 2.0 ** int(zoom)
    lon = float(tile_x) / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * float(tile_y) / n))))
    return lat, lon


def meters_per_pixel(lat, zoom):
    return 156543.03392 * math.cos(math.radians(float(lat))) / (2.0 ** int(zoom))


def auto_zoom(radius_m, lat, target_px=2048, min_zoom=3, max_zoom=19):
    """Highest zoom whose stitched image for 2*radius stays near target_px wide."""
    for zoom in range(int(max_zoom), int(min_zoom) - 1, -1):
        if (2.0 * float(radius_m)) / meters_per_pixel(lat, zoom) <= float(target_px):
            return zoom
    return int(min_zoom)


def tile_range(lat, lon, radius_m, zoom):
    """Integer tile x/y range covering the radius around (lat, lon)."""
    dlat = math.degrees(float(radius_m) / EARTH_RADIUS)
    dlon = math.degrees(float(radius_m) / (EARTH_RADIUS * math.cos(math.radians(float(lat)))))
    x0, y0 = latlon_to_tile(float(lat) + dlat, float(lon) - dlon, zoom)
    x1, y1 = latlon_to_tile(float(lat) - dlat, float(lon) + dlon, zoom)
    n_max = (2 ** int(zoom)) - 1
    clamp = lambda v: max(0, min(n_max, int(math.floor(v))))
    return clamp(x0), clamp(y0), clamp(x1), clamp(y1)


def stitched_bounds_meters(origin_lat, origin_lon, x0, y0, x1, y1, zoom):
    """World-meter bounds (min_x, min_y, max_x, max_y) of the stitched tile block."""
    nw_lat, nw_lon = tile_to_latlon(x0, y0, zoom)
    se_lat, se_lon = tile_to_latlon(x1 + 1, y1 + 1, zoom)
    west_x, north_y = latlon_to_meters(origin_lat, origin_lon, nw_lat, nw_lon)
    east_x, south_y = latlon_to_meters(origin_lat, origin_lon, se_lat, se_lon)
    return west_x, south_y, east_x, north_y

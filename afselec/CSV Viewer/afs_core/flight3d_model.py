"""
3D flight replay model, shared by the desktop view (flight_3d.py + flight_3d.qml) and the web view.

Track: position from north_m / east_m / alt_m and attitude from the qw..qz quaternion (IMU axes ->
north-east-down), in scene coordinates (x = east, y = up, z = south). Also the rocket's meshes, the
terrain maths (Web-Mercator tiles, Terrarium elevation, the height grid and its shaded-relief
texture), camera framing and the HUD text. No user interface here.
"""
from __future__ import annotations

import math
import re

import numpy as np

from .tables import STATE_NAMES

STATE_RGBA = {0: (0.62, 0.62, 0.6, 1), 1: (1.0, 0.45, 0.18, 1), 2: (0.2, 0.55, 1.0, 1),
              3: (0.66, 0.48, 1.0, 1), 4: (0.62, 0.62, 0.6, 1)}
SPEEDS = [0.05, 0.1, 0.25, 0.5, 1, 2, 5, 10, 25, 100]
CAMERAS = ["Chase", "Overview", "Ground observer", "Onboard"]
PATH_POINTS = 6000          # max vertices in the drawn flight path

# Tile sources. Imagery: (label, url template, attribution, max zoom)
ELEV_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
ELEV_MAX_Z = 14
IMAGERY = {
    "satellite": ("Satellite", "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
                  "MapServer/tile/{z}/{y}/{x}", "Imagery © Esri, Maxar, Earthstar Geographics", 18),
    "street": ("Street map", "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
               "Map © OpenStreetMap contributors", 18),
    "relief": ("Shaded relief (elevation only)", None, "", 0),
}


# ----------------------------------------------------------------------------------------------
# Quaternion helpers (w, x, y, z), Hamilton convention, rotating body vectors into the frame
# ----------------------------------------------------------------------------------------------
def qmul(a, b):
    aw, ax, ay, az = np.moveaxis(np.asarray(a, float), -1, 0)
    bw, bx, by, bz = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def mat_to_quat(m):
    m = np.asarray(m, float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def qrotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


# NED -> scene (x = east, y = up, z = south)
Q_SCENE_FROM_NED = mat_to_quat([[0, 1, 0], [0, 0, -1], [-1, 0, 0]])


# ----------------------------------------------------------------------------------------------
# Meshes (positions, normals, triangle indices) for the rocket
# ----------------------------------------------------------------------------------------------
def grid_indices(rows, cols):
    """Two triangles per cell of a rows x cols vertex grid (row-major)."""
    r, c = np.meshgrid(np.arange(rows - 1), np.arange(cols - 1), indexing="ij")
    a = (r * cols + c).ravel()
    b, cc, d = a + cols, a + 1, a + cols + 1
    return np.column_stack([a, b, cc, cc, b, d]).ravel()


def lathe(ys, rs, segs=40):
    """Surface of revolution about +y from a profile r(y). Returns pos, normal, index."""
    ys, rs = np.asarray(ys, float), np.asarray(rs, float)
    th = np.linspace(0, 2 * np.pi, segs + 1)
    dr = np.gradient(rs, ys) if len(ys) > 2 else np.full_like(rs, (rs[-1] - rs[0]) / (ys[-1] - ys[0]))
    nr, ny = 1 / np.sqrt(1 + dr ** 2), -dr / np.sqrt(1 + dr ** 2)
    R, T = np.meshgrid(rs, th, indexing="ij")
    Y = np.repeat(ys[:, None], len(th), axis=1)
    pos = np.stack([R * np.cos(T), Y, R * np.sin(T)], -1).reshape(-1, 3)
    NR = np.repeat(nr[:, None], len(th), 1)
    nrm = np.stack([NR * np.cos(T), np.repeat(ny[:, None], len(th), 1), NR * np.sin(T)], -1).reshape(-1, 3)
    return pos, nrm, grid_indices(len(ys), len(th))


def disc(y, r, normal_y, segs=40):
    th = np.linspace(0, 2 * np.pi, segs + 1)
    pos = np.vstack([[0, y, 0], np.column_stack([r * np.cos(th), np.full_like(th, y), r * np.sin(th)])])
    nrm = np.tile([0, normal_y, 0], (len(pos), 1))
    idx = np.column_stack([np.zeros(segs), np.arange(1, segs + 1), np.arange(2, segs + 2)]).ravel()
    return pos, nrm, idx


def merge(*meshes):
    P, N, I, off = [], [], [], 0
    for p, n, i in meshes:
        P.append(p)
        N.append(n)
        I.append(np.asarray(i) + off)
        off += len(p)
    return np.vstack(P), np.vstack(N), np.concatenate(I)


def box(corners):
    """Flat-shaded hexahedron from 8 corners (0-3 one face, 4-7 the opposite face, same order)."""
    c = np.asarray(corners, float)
    faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    center = c.mean(axis=0)
    P, N, I = [], [], []
    for f in faces:
        q = c[list(f)]
        n = np.cross(q[1] - q[0], q[2] - q[0])
        if np.linalg.norm(n) < 1e-12:
            n = np.cross(q[2] - q[0], q[3] - q[0])
        n /= np.linalg.norm(n)
        if np.dot(n, q.mean(axis=0) - center) < 0:
            n = -n
        base = len(P) * 4
        P.append(q)
        N.append(np.tile(n, (4, 1)))
        I.append([base, base + 1, base + 2, base, base + 2, base + 3])
    return np.vstack(P), np.vstack(N), np.concatenate(I)


def rocket_meshes(length, diameter):
    """Body, nose, fins (+x fin separate) and flame, nose along +y, tail at y = 0."""
    R = diameter / 2
    ln = min(5 * R * 2, length * 0.35)               # tangent-ogive nose, ~5 calibers
    lb = length - ln
    body = merge(lathe([0, lb], [R, R]), disc(0, R, -1))
    rho = (R * R + ln * ln) / (2 * R)
    x = np.linspace(0, ln, 28)                         # 0 at the base of the nose, ln at the tip
    r = np.sqrt(np.maximum(rho ** 2 - x ** 2, 0)) + R - rho
    r[-1] = 0
    nose = lathe(lb + x, r)
    cr, ct, span = min(2.2 * diameter, length * 0.2), min(0.9 * diameter, length * 0.1), 1.1 * diameter
    thick = max(0.004, diameter * 0.06)
    fins = []
    for k in range(4):
        phi = k * np.pi / 2                            # fins at +x, +z, -x, -z (board axes)
        e = np.array([np.cos(phi), 0, np.sin(phi)])    # radial
        tn = np.array([-np.sin(phi), 0, np.cos(phi)]) * thick / 2
        y = np.array([0, 1.0, 0])
        # trapezoid: root chord along the body from the tail, swept leading edge, tip flush with the tail
        pts = [R * 0.98 * e, R * 0.98 * e + cr * y, (R + span) * e + ct * y, (R + span) * e]
        fins.append(box([p - tn for p in pts] + [p + tn for p in pts]))
    flame_y = np.linspace(0, -length * 0.45, 16)
    flame_r = R * 0.75 * np.sqrt(np.linspace(1, 0, 16)) * (1 + 0.15 * np.sin(np.linspace(0, 3, 16)))
    flame = lathe(flame_y, flame_r, segs=24)
    return dict(body=body, nose=nose, fin1=fins[0], fin=merge(*fins[1:]), flame=flame)


# ----------------------------------------------------------------------------------------------
# Flight track: positions and attitude in scene coordinates, sampled at any time
# ----------------------------------------------------------------------------------------------
class Track:
    ALT_COLS = ("alt_m", "baro_alt_m")
    STATE_COLS = ("flight_state", "state")

    def __init__(self, ds):
        self.ds = ds
        df = ds.df
        n = ds.n
        zeros = np.zeros(n)
        self.alt_col = next((c for c in self.ALT_COLS if c in df), None)
        self.has_pos = self.alt_col is not None or ("north_m" in df and "east_m" in df)
        self.has_att = all(c in df for c in ("qw", "qx", "qy", "qz"))
        N = ds.array("north_m") if "north_m" in df else zeros
        E = ds.array("east_m") if "east_m" in df else zeros
        U = ds.array(self.alt_col) if self.alt_col else zeros
        t = ds.time
        good = np.isfinite(t) & np.isfinite(N) & np.isfinite(E) & np.isfinite(U)
        if self.has_att:
            q = np.column_stack([ds.array(c) for c in ("qw", "qx", "qy", "qz")])
            norm = np.linalg.norm(q, axis=1)
            good &= np.isfinite(norm) & (norm > 0.5)
        self.rows = np.flatnonzero(good)
        self.t = t[self.rows]
        self.p = np.column_stack([E, U, -N])[self.rows]
        if self.has_att:
            q = q[self.rows] / norm[self.rows, None]
            q = qmul(Q_SCENE_FROM_NED, q)
            if len(q) > 1:   # keep neighbours on the same hemisphere so blending is smooth
                flip = np.cumprod(np.where(np.einsum("ij,ij->i", q[1:], q[:-1]) < 0, -1.0, 1.0))
                q[1:] *= flip[:, None]
        else:
            q = np.tile([1.0, 0, 0, 0], (len(self.rows), 1))
        self.q = q
        sc = next((c for c in self.STATE_COLS if c in df), None)
        self.state = np.nan_to_num(ds.array(sc)[self.rows], nan=-1).astype(int) if sc else None

        # decimated path (keeps every state change so path colours switch in the right place)
        n = len(self.t)
        k = max(1, n // PATH_POINTS)
        keep = np.arange(0, n, k)
        if self.state is not None and n > 1:
            keep = np.union1d(keep, np.flatnonzero(np.diff(self.state)) + 1)
        self.dec = np.union1d(keep, [n - 1]) if n else keep
        rgba = np.array([STATE_RGBA.get(s, (0.85, 0.85, 0.85, 1)) for s in
                         (self.state[self.dec] if self.state is not None else np.zeros(len(self.dec), int))])
        self.dec_rgba = rgba.reshape(-1, 4)

    @property
    def empty(self):
        return len(self.t) == 0

    def span(self):
        return (float(self.t[0]), float(self.t[-1])) if len(self.t) else (0.0, 0.0)

    def locate(self, t):
        """Index i and blend f so that sample = (1-f) * [i] + f * [i+1]."""
        n = len(self.t)
        if n < 2:
            return 0, 0.0
        i = int(np.clip(np.searchsorted(self.t, t, "right") - 1, 0, n - 2))
        t0, t1 = self.t[i], self.t[i + 1]
        f = float(np.clip((t - t0) / (t1 - t0), 0, 1)) if t1 > t0 else 0.0
        return i, f

    def sample(self, t):
        i, f = self.locate(t)
        if len(self.t) < 2:
            return self.p[0], self.q[0], 0
        p = self.p[i] * (1 - f) + self.p[i + 1] * f
        q = self.q[i] * (1 - f) + self.q[i + 1] * f
        q /= np.linalg.norm(q)
        return p, q, (i if f < 0.5 else i + 1)

    def events(self):
        """[(label, t)] for launch, burnout, apogee, landing."""
        ev = []
        if self.empty:
            return ev
        if self.state is not None:
            st, t = self.state, self.t
            for label, cond in (("Launch", st >= 1), ("Burnout", st >= 2), ("Landing", st == 4)):
                idx = np.flatnonzero(cond & (st <= 4))
                if len(idx):
                    ev.append((label, float(t[idx[0]])))
            fl = np.flatnonzero((st >= 1) & (st <= 3))
            seg = fl if len(fl) else np.arange(len(t))
        else:
            seg = np.arange(len(self.t))
        i = seg[int(np.argmax(self.p[seg, 1]))]
        ev.append(("Apogee", float(self.t[i])))
        return sorted(ev, key=lambda e: e[1])

    def robust_extent(self, idx=None):
        """Bounds that ignore the wildest 0.5 % of points (EKF divergence would dwarf the flight)."""
        p = self.p if idx is None else self.p[idx]
        if not len(p):
            return np.zeros(3), np.zeros(3)
        return np.percentile(p, 0.5, axis=0), np.percentile(p, 99.5, axis=0)


# ----------------------------------------------------------------------------------------------
# Terrain: elevation + imagery tiles around a launch site
# ----------------------------------------------------------------------------------------------
def meters_per_degree(lat):
    phi = math.radians(lat)
    m_lat = 111132.954 - 559.822 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return m_lat, m_lon


def world_px(lat, lon, z):
    """Global Web-Mercator pixel coordinates at zoom z (256 px tiles)."""
    n = 256.0 * (2 ** z)
    lat = np.clip(lat, -85.05, 85.05)
    x = (np.asarray(lon) + 180.0) / 360.0 * n
    y = (1 - np.arcsinh(np.tan(np.radians(lat))) / np.pi) / 2 * n
    return x, y


def zoom_for(lat, span_m, pixels, zmax):
    mpp = span_m / pixels
    z = int(math.floor(math.log2(156543.03 * max(math.cos(math.radians(lat)), 0.05) / mpp)))
    return max(1, min(zmax, z))


def tile_range(lat0, lon0, radius, z):
    m_lat, m_lon = meters_per_degree(lat0)
    dlat, dlon = radius / m_lat, radius / m_lon
    x0, y0 = world_px(lat0 + dlat, lon0 - dlon, z)
    x1, y1 = world_px(lat0 - dlat, lon0 + dlon, z)
    return int(x0 // 256), int(y0 // 256), int(x1 // 256), int(y1 // 256)


def bilinear(img, x, y):
    h, w = img.shape[:2]
    x = np.clip(x, 0, w - 1.001)
    y = np.clip(y, 0, h - 1.001)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    return (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy)
            + img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)


class Terrain:
    """Height grid (metres above the pad) over [-R, R] east and north of the pad."""

    def __init__(self, lat, lon, radius, heights, pad_elev, texture, attribution):
        self.lat, self.lon, self.R = lat, lon, radius
        self.h = heights                 # (G, G); row 0 = north edge, col 0 = west edge
        self.pad_elev = pad_elev
        self.texture = texture
        self.attribution = attribution

    def height_at(self, x, z):
        """Ground height under scene points (x = east, z = south)."""
        G = self.h.shape[0]
        col = (np.asarray(x) + self.R) / (2 * self.R) * (G - 1)
        row = (np.asarray(z) + self.R) / (2 * self.R) * (G - 1)
        inside = (col >= 0) & (col <= G - 1) & (row >= 0) & (row <= G - 1)
        return np.where(inside, bilinear(self.h, col, row), np.nan)

    def mesh(self):
        G = self.h.shape[0]
        s = np.linspace(-self.R, self.R, G)
        X, Z = np.meshgrid(s, s)                          # rows: z from -R (north) to +R (south)
        Y = self.h
        d = s[1] - s[0]
        dYdz, dYdx = np.gradient(Y, d, d)
        nrm = np.stack([-dYdx, np.ones_like(Y), -dYdz], -1)
        nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
        # Qt Quick 3D samples images with v = 0 at the bottom row, so north (z = -R) is v = 1
        uv = np.stack([(X + self.R) / (2 * self.R), (self.R - Z) / (2 * self.R)], -1)
        pos = np.stack([X, Y, Z], -1)
        return pos.reshape(-1, 3), nrm.reshape(-1, 3), uv.reshape(-1, 2), grid_indices(G, G)


# ----------------------------------------------------------------------------------------------
# Building a terrain from downloaded tiles (the front ends download and decode the images)
# ----------------------------------------------------------------------------------------------
TERRAIN_GRID = 201          # height grid is GRID x GRID samples
ELEV_ATTRIBUTION = "Elevation: AWS Terrain Tiles (Mapzen)"


def terrain_plan(lat, lon, radius, imagery):
    """Tiles to fetch: {"elev": (z, url, (x0, y0, x1, y1)), "img": (...)} (no "img" for shaded relief)."""
    ze = zoom_for(lat, 2 * radius, 256, ELEV_MAX_Z)
    plan = {"elev": (ze, ELEV_URL, tile_range(lat, lon, radius, ze))}
    _, url, _, zmax = IMAGERY.get(imagery, IMAGERY["relief"])
    if url:
        zi = zoom_for(lat, 2 * radius, 2048, zmax)
        while zi > 1:
            x0, y0, x1, y1 = tile_range(lat, lon, radius, zi)
            if (x1 - x0 + 1) * (y1 - y0 + 1) <= 64:
                break
            zi -= 1
        plan["img"] = (zi, url, tile_range(lat, lon, radius, zi))
    return plan


def heights_from_elevation(rgb, z, ox, oy, lat, lon, radius, grid=TERRAIN_GRID):
    """Height grid (m above the pad; row 0 = north edge, col 0 = west edge) and the pad elevation (m ASL)
    from a Terrarium elevation mosaic. rgb: (H, W, 3) float array whose top-left pixel is global
    Web-Mercator pixel (ox, oy) at zoom z."""
    elev = rgb[..., 0] * 256 + rgb[..., 1] + rgb[..., 2] / 256 - 32768
    m_lat, m_lon = meters_per_degree(lat)
    s = np.linspace(-radius, radius, grid)
    E, Nn = np.meshgrid(s, -s)                    # row 0 = north
    px, py = world_px(lat + Nn / m_lat, lon + E / m_lon, z)
    h = bilinear(elev, px - ox - 0.5, py - oy - 0.5)
    cx, cy = world_px(lat, lon, z)
    pad = float(bilinear(elev, np.array([cx - ox - 0.5]), np.array([cy - oy - 0.5]))[0])
    return h - pad, pad


def imagery_rect(lat, lon, radius, zi, iox, ioy):
    """(x, y, width, height) in pixels of the imagery mosaic (top-left at global pixel iox, ioy) that
    covers the terrain square."""
    m_lat, m_lon = meters_per_degree(lat)
    ax, ay = world_px(lat + radius / m_lat, lon - radius / m_lon, zi)
    bx, by = world_px(lat - radius / m_lat, lon + radius / m_lon, zi)
    return float(ax - iox), float(ay - ioy), float(bx - ax), float(by - ay)


def relief_rgb(h, cell):
    """Hillshaded, elevation-tinted RGB image (uint8, same size as h) from a height grid."""
    dzdy, dzdx = np.gradient(h, cell, cell)
    nrm = np.stack([-dzdx, dzdy, np.ones_like(h)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    sun = np.array([-0.5, 0.5, 0.7])
    sun /= np.linalg.norm(sun)
    shade = np.clip(nrm @ sun, 0, 1) * 0.5 + 0.6
    span = max(float(np.ptp(h)), 1.0)
    f = ((h - h.min()) / span)[..., None]
    low, mid, high = np.array([150, 178, 120]), np.array([214, 196, 150]), np.array([246, 244, 238])
    col = np.where(f < 0.6, low + (mid - low) * (f / 0.6), mid + (high - mid) * ((f - 0.6) / 0.4))
    return np.ascontiguousarray(np.clip(col * shade[..., None], 0, 255).astype(np.uint8))


def terrain_status(terrain):
    extra = f" ({terrain.note})" if getattr(terrain, "note", "") else ""
    return (f"Terrain {2 * terrain.R / 1000:.1f} km square, pad {terrain.pad_elev:.0f} m ASL, relief "
            f"{np.nanmin(terrain.h):+.0f} to {np.nanmax(terrain.h):+.0f} m{extra}.")


def auto_terrain_radius(track):
    """Half-width (m) of the terrain patch that covers the flight with some margin."""
    if track is not None and not track.empty:
        lo, hi = track.robust_extent()
        horiz = float(np.max(np.abs(np.r_[lo[[0, 2]], hi[[0, 2]]])))
        return float(np.clip(max(horiz * 1.6, hi[1] * 1.5, 1500), 1500, 15000))
    return 3000.0


def parse_latlon(text):
    """'34.05, -118.24' / '34.05 -118.24' / '34.05N 118.24W' -> (lat, lon) or None."""
    s = text.strip().upper()
    m = re.findall(r"([-+]?\d+(?:\.\d+)?)\s*°?\s*([NSEW])?", s)
    if len(m) < 2:
        return None
    vals = []
    for num, hemi in m[:2]:
        v = float(num)
        if hemi in ("S", "W"):
            v = -abs(v)
        vals.append((v, hemi))
    (a, ha), (b, hb) = vals
    if ha in ("E", "W") or hb in ("N", "S"):
        a, b = b, a
    if not (-90 <= a <= 90 and -180 <= b <= 180):
        return None
    return a, b


def gps_from_dataset(ds):
    """Launch location from GPS columns in the log, if it has any."""
    cols = {c.lower(): c for c in ds.df.columns}
    lat = next((cols[c] for c in cols if re.fullmatch(r"(gps_)?lat(itude)?(_deg)?", c)), None)
    lon = next((cols[c] for c in cols if re.fullmatch(r"(gps_)?(lon|lng|long|longitude)(_deg)?", c)), None)
    if not lat or not lon:
        return None
    a, b = ds.array(lat), ds.array(lon)
    ok = np.flatnonzero(np.isfinite(a) & np.isfinite(b) & ((a != 0) | (b != 0)))
    return (float(a[ok[0]]), float(b[ok[0]])) if len(ok) else None


def usable_for_3d(ds):
    cols = ds.df.columns
    return any(c in cols for c in ("alt_m", "baro_alt_m", "north_m")) or "qw" in cols


def best_3d_dataset(datasets):
    """Id of the first file with altitude and attitude, else None."""
    for ds in datasets.values():
        if "alt_m" in ds.df.columns and "qw" in ds.df.columns:
            return ds.id
    return None


# ----------------------------------------------------------------------------------------------
# Playback range, camera framing, HUD
# ----------------------------------------------------------------------------------------------
def playback_range(track, crop=None, flight=None, flight_only=False):
    """Time span the replay covers: the track, narrowed to the crop and (if asked) to the flight."""
    a, b = track.span()
    limits = [crop]
    if flight_only:
        limits.append(flight)
    for lim in limits:
        if lim and min(b, lim[1]) > max(a, lim[0]):
            a, b = max(a, lim[0]), min(b, lim[1])
    return (a, b if b > a else a + 1e-3)


def path_span(rng, flight=None, flight_only=False):
    """Time span the path is drawn over: the playback range, narrowed to the flight if asked."""
    a, b = rng
    if flight_only and flight:
        a2, b2 = max(a, flight[0]), min(b, flight[1])
        if b2 > a2:
            return a2, b2
    return a, b


def frame_scene(track, a, b):
    """Overview camera target and distance, fog distance and the ground observer's spot (x, z) for
    the part of the track between a and b."""
    i0, i1 = np.searchsorted(track.t, a), np.searchsorted(track.t, b, "right")
    idx = np.arange(i0, max(i1, i0 + 1))
    lo, hi = track.robust_extent(idx)
    lo, hi = np.minimum(lo, 0), np.maximum(hi, 0)
    size = float(np.max(hi - lo))
    center = (lo + hi) / 2
    ov = max(30.0, size * 1.25 + 20)
    apogee = float(hi[1])
    d = float(np.clip(0.45 * apogee, 60, 1500))
    observer = np.array([-0.35 * d, d]) / math.hypot(0.35, 1)
    return dict(overview_target=[float(v) for v in center], overview_dist=ov,
                fog_far=float(max(6000.0, ov * 6, size * 4)), observer_xz=[float(v) for v in observer])


def chase_distance(length, scale):
    return max(3.0, 4.5 * length * scale)


def onboard_camera(length, diameter):
    """Onboard camera position and rotation (w, x, y, z) in rocket axes: just below the nose, between the
    +x and +z fins, looking aft."""
    D = min(diameter, length / 3)
    c = math.sqrt(0.5)
    up, back = np.array([c, 0, c]), np.array([0, 1.0, 0])
    right = np.cross(up, back)
    q = mat_to_quat(np.column_stack([right, up, back]))
    return [c * D * 0.9, length * 0.66, c * D * 0.9], [float(v) for v in q]


def hud_lines(track, i, p, ground_y=None):
    """HUD text lines at track sample i (rocket position p, ground height under it when terrain is on).
    The first line is the flight state when known."""
    ds = track.ds
    row = int(track.rows[i])

    def val(col):
        if col in ds.df:
            v = ds.array(col)[row]
            return v if np.isfinite(v) else None
        return None

    lines = []
    st = track.state[i] if track.state is not None else None
    if st is not None:
        lines.append(STATE_NAMES.get(int(st), f"state {st}"))
    agl = p[1] - ground_y + 0.15 if ground_y is not None else None
    alt = f"Alt     {p[1]:9.1f} m"
    if agl is not None and abs(agl - p[1]) > 0.5:
        alt += f"  ({agl:.0f} m AGL)"
    lines.append(alt)
    spd = val("speed_mps")
    vd = val("vd_mps")
    if spd is not None:
        lines.append(f"Speed   {spd:9.1f} m/s")
    if vd is not None:
        lines.append(f"Climb   {-vd:+9.1f} m/s")
    mach = val("mach")
    if mach is not None:
        lines.append(f"Mach    {mach:9.3f}")
    lines.append(f"Range   {math.hypot(p[0], p[2]):9.1f} m")
    tilt, roll = val("tilt_deg"), val("roll_deg")
    if tilt is not None:
        lines.append(f"Tilt    {tilt:9.1f}°")
    if roll is not None:
        lines.append(f"Roll    {roll:9.1f}°")
    return lines, st is not None


def launch_time(track):
    return next((t for label, t in track.events() if label == "Launch"), None) if track.state is not None else None

#!/usr/bin/env python3

import argparse
import colorsys
import math
from dataclasses import dataclass, field
from typing import Tuple

import numpy as np
from PIL import Image

Color = Tuple[int, int, int]

PANEL_SIZE = 480

# Width in pixels of the soft fade at the pupil edge. The pupil is kept at
# least this far inside the iris so the fade has somewhere to live.
FADE_WIDTH = 6

# Ceiling on how opaque a vein gets at its strongest. Veins are in the sclera,
# not on it -- at 1.0 they read as drawn-on lines.
VEIN_STRENGTH = 0.20

# Meander control points along each vein.
KNOTS = 8


@dataclass
class EyeConfig:
    # Geometry, in pixels, against a 480 panel.
    iris_radius: int = 60
    pupil_radius: int = 20

    # Where the eye is looking, in pixels from centre. Clamped radially so the
    # iris disc never leaves the sclera.
    gaze: Tuple[float, float] = (0.0, 0.0)

    # Veins. The seed decorrelates the whole layout: change it for a different
    # eye, keep it for the same eye across runs.
    num_long_veins: int = 9
    num_short_veins: int = 14
    vein_fade: float = 0.35
    vein_seed: int = 0x5EED

    sclera_color: Color = (236, 232, 228)
    iris_color: Color = (34, 98, 162)
    striation_color: Color = (152, 206, 236)
    pupil_color: Color = (8, 8, 10)
    vein_color: Color = (178, 46, 46)
    eyelid_color: Color = (18, 18, 18)
    # The panel is round; these corners are never visible.
    overflow_color: Color = (0, 0, 0)


#------------------------------------------------------------------------------
# Scalar helpers
#------------------------------------------------------------------------------

def clamp01(value):
    return np.clip(value, 0.0, 1.0)


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def rotate_hue(color, turns):
    if not turns:
        return tuple(int(channel) for channel in color)
    hue, lightness, saturation = colorsys.rgb_to_hls(*[c / 255.0 for c in color])
    rgb = colorsys.hls_to_rgb((hue + turns) % 1.0, lightness, saturation)
    return tuple(int(round(channel * 255.0)) for channel in rgb)


def _mix32(h):
    """The C++ bit mixer, on Python ints or on a numpy integer array."""
    h = h & 0xFFFFFFFF
    h ^= h >> 16
    h = (h * 0x45D9F3B) & 0xFFFFFFFF
    h ^= h >> 11
    h = (h * 0x119DE1F3) & 0xFFFFFFFF
    h ^= h >> 15
    return h


def vein_hash(index, salt, seed):   
    h = _mix32(index * 0x9E3779B1 + salt * 0x85EBCA77 + seed)
    return (h >> 8) / 16777216.0


#------------------------------------------------------------------------------
# Value noise, for the iris striations
#------------------------------------------------------------------------------

def _ihash(ix, iy):
    # int64 throughout, masked back to 32 bits after each step, so the mixer
    # wraps exactly like the uint32 original instead of overflowing.
    h = _mix32(ix.astype(np.int64) * 1619 + iy.astype(np.int64) * 31337)
    return (h >> 8).astype(np.float32) * (1.0 / 16777216.0)


def _noise2(x, y):
    ix = np.floor(x).astype(np.int64)
    iy = np.floor(y).astype(np.int64)
    fx = x - ix
    fy = y - iy
    fx = fx * fx * (3.0 - 2.0 * fx)
    fy = fy * fy * (3.0 - 2.0 * fy)
    return ((1.0 - fy) * ((1.0 - fx) * _ihash(ix, iy) + fx * _ihash(ix + 1, iy))
            + fy * ((1.0 - fx) * _ihash(ix, iy + 1) + fx * _ihash(ix + 1, iy + 1)))


def _fbm(px, py):
    """Three octaves, each rotated so the lattice does not line up with itself."""
    total = 0.5 * _noise2(px, py)
    for weight, scale in ((0.25, 2.02), (0.125, 2.03)):
        px, py = ((0.80 * px - 0.60 * py) * scale,
                  (0.60 * px + 0.80 * py) * scale)
        total += weight * _noise2(px, py)
    return total / 0.875


#------------------------------------------------------------------------------
# Vein layout
#
# Each vein is a polyline in polar space: anchored at the panel edge and walking
# inward as a random zig-zag, drawn as a Catmull-Rom spline through the knots.
#------------------------------------------------------------------------------

@dataclass
class _Vein:
    angle0: float           # anchor angle at the outer end
    t_inner: float          # radial span, 0 = iris rim, 1 = panel edge
    t_outer: float
    half_width: float       # px at the outer end, tapers toward the tip
    strength: float         # opacity relative to VEIN_STRENGTH
    max_abs_lateral: float  # for the quick angular reject
    fade_outer_tip: bool    # fade the outer end (detached capillary tip)
    lateral: np.ndarray = field(default=None)  # zig-zag offsets, outer -> inner


def _build_veins(num_long, num_short, seed):
    veins = []
    for k in range(num_long + num_short):
        fine = k >= num_long
        # Stratified placement: each vein owns an equal sector of the circle and
        # jitters randomly inside it. The sector grid caps the largest bare
        # patch while the jitter keeps the layout organic. Fine veins are offset
        # half a sector so they interleave with the mains.
        slot = k - num_long if fine else k
        sector = 2.0 * math.pi / float(num_short if fine else num_long)
        jitter = vein_hash(k * 7 + 1, 91, seed) - 0.5
        angle0 = -math.pi + sector * (slot + 0.5 + 0.9 * jitter + (0.5 if fine else 0.0))

        # Main veins tuck under the iris rim (t<0) far enough to span the rim
        # crossfade band so they read as connected; fine veins stay out.
        if fine:
            t_inner = 0.40 + 0.25 * vein_hash(k, 12, seed)
            t_outer = 0.80 + 0.20 * vein_hash(k, 23, seed)
        else:
            t_inner = -0.18 + 0.04 * vein_hash(k, 12, seed)
            t_outer = 1.0

        # Random walk with only light damping: the lateral offset accumulates
        # step to step so the vein drifts into long, organic curves. The mild
        # 0.9 retention only reins in rare runaway excursions.
        step = 5.0 if fine else 9.0
        lateral = np.zeros(KNOTS, dtype=np.float64)
        offset = 0.0
        for j in range(KNOTS - 1, -1, -1):
            lateral[j] = offset
            offset = offset * 0.9 + (vein_hash(k * KNOTS + j, 56, seed) - 0.5) * step

        veins.append(_Vein(
            angle0=angle0,
            t_inner=t_inner,
            t_outer=t_outer,
            half_width=0.8 if fine else 0.9 + 0.5 * vein_hash(k, 34, seed),
            strength=(0.55 if fine else 1.0) * (0.75 + 0.25 * vein_hash(k, 45, seed)),
            max_abs_lateral=float(np.abs(lateral).max()),
            fade_outer_tip=fine,
            lateral=lateral,
        ))

    # Forks: each branch splits off a main vein partway out and runs toward the
    # iris at a diverging angle. A branch shares its parent's anchor angle, so
    # copying the parent's offset at the fork knot makes the two paths meet.
    num_branches = 3 if num_long >= 3 else 0
    for b in range(num_branches):
        k = num_long + num_short + b
        # Spaced parent picks (one per group of mains) so forks spread around
        # the eye instead of piling onto one vein.
        group = num_long // num_branches
        parent = veins[b * group + int(vein_hash(k, 78, seed) * group)]
        # Fork in the outer third of the parent, where it is still thick.
        fork_knot = 4 + int(vein_hash(k, 89, seed) * 3.0)

        # Constant sideways bias pulls the branch away from the parent so the
        # fork opens visibly; undamped, since damping would drag it back onto
        # the anchor ray. Noise keeps it as wiggly as the trunk.
        direction = -1.0 if vein_hash(k, 91, seed) < 0.5 else 1.0
        lateral = np.zeros(KNOTS, dtype=np.float64)
        offset = parent.lateral[fork_knot]
        for j in range(KNOTS - 1, -1, -1):
            lateral[j] = offset
            offset += direction * 2.0 + (vein_hash(k * KNOTS + j, 56, seed) - 0.5) * 5.0

        veins.append(_Vein(
            angle0=parent.angle0,
            # Stop just short of the rim: the parent already covers the
            # crossfade band.
            t_inner=0.02 + 0.10 * vein_hash(k, 12, seed),
            t_outer=parent.t_inner + (parent.t_outer - parent.t_inner)
                    * (fork_knot / float(KNOTS - 1)),
            half_width=parent.half_width * 0.7,
            strength=parent.strength * 0.85,
            max_abs_lateral=float(np.abs(lateral).max()),
            fade_outer_tip=False,  # the outer end joins the parent, must not fade
            lateral=lateral,
        ))

    return veins


def _vein_coverage(veins, t, angle, radius, vein_fade):
    """Vein opacity in [0,1] for each of a flat run of pixels."""
    coverage = np.zeros(t.shape, dtype=np.float64)

    for v in veins:
        span = (t >= v.t_inner) & (t <= v.t_outer)
        if not span.any():
            continue

        # Signed sideways distance (in px) from the vein's anchor angle.
        delta = (angle[span] - v.angle0 + math.pi) % (2.0 * math.pi) - math.pi
        lateral_px = delta * radius[span]

        near = np.abs(lateral_px) <= v.max_abs_lateral + 8.0
        if not near.any():
            continue
        index = np.flatnonzero(span)[near]
        lateral_px = lateral_px[near]

        # Centreline: Catmull-Rom spline through the knots, so the vein curves
        # smoothly instead of showing a sharp corner at every knot.
        u = (t[index] - v.t_inner) / (v.t_outer - v.t_inner)
        knot_pos = u * (KNOTS - 1)
        j = np.clip(knot_pos.astype(np.int64), 0, KNOTS - 2)
        frac = knot_pos - j
        p0 = v.lateral[np.maximum(j - 1, 0)]
        p1 = v.lateral[j]
        p2 = v.lateral[j + 1]
        p3 = v.lateral[np.minimum(j + 2, KNOTS - 1)]
        centre = 0.5 * (2.0 * p1
                        + (-p0 + p2) * frac
                        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * frac * frac
                        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * frac ** 3)

        width = v.half_width * (0.30 + 0.70 * u)  # taper toward the iris
        s = 1.0 - smoothstep(width, width + 1.6, np.abs(lateral_px - centre))

        # Fade in over the near-iris stretch (vein_fade = fraction of the vein's
        # length): the tip still touches the iris but arrives thin and faint,
        # not blunt. 0 disables the fade.
        if vein_fade > 0.0:
            s *= smoothstep(0.0, vein_fade, u)
        if v.fade_outer_tip:
            s *= 1.0 - smoothstep(0.85, 1.0, u)  # detached outer tip
        s *= v.strength

        np.maximum.at(coverage, index, s)

    return coverage


#------------------------------------------------------------------------------
# Renderer
#------------------------------------------------------------------------------

class EyeRenderer:
    """Bakes the sclera and iris once, then renders frames from them.

    The bake is colour-independent -- the iris comes out as weight tables, not
    pixels -- so a frame at a new hue costs a recolour, not a rebake. Geometry
    (radii, vein counts, seed) is still fixed at construction: change any of
    that and you want a new renderer. Once geometry animates too, this is where
    the C++ version's dirty flags go.

    It holds no clock. Colours and lid openness are pushed in through the
    setters and stay put until the next call, so the same renderer draws a
    still eye or an animated one depending only on who is driving it.
    """

    def __init__(self, size=PANEL_SIZE, config=None):
        self.size = int(size)
        self.config = config or EyeConfig()

        self.iris_color = self.config.iris_color
        self.striation_color = self.config.striation_color
        self.openness = 1.0

        # Visible round-eye radius. The iris may travel up to (edge - radius)
        # before it would poke outside the sclera.
        self.edge_radius = 0.5 * self.size
        self.iris_radius = int(np.clip(self.config.iris_radius, 8,
                                       int(self.edge_radius)))
        self.pupil_radius = int(np.clip(self.config.pupil_radius, 4,
                                        self.iris_radius - FADE_WIDTH - 4))
        self.max_iris_travel = max(0.0, self.edge_radius - self.iris_radius)

        self._sclera = None        # (size, size, 3) float
        # All iris-local, (2R+1, 2R+1): how much of each colour a pixel takes.
        self._w_iris = None
        self._w_striation = None
        self._w_pupil = None
        self._iris_alpha = None    # coverage, for the anti-aliased rim
        self._recolour_cache = (None, None)

    #-- bake ------------------------------------------------------------------

    def bake(self):
        self._sclera = self._bake_sclera()
        (self._w_iris, self._w_striation, self._w_pupil,
         self._iris_alpha) = self._bake_iris()

    def _bake_sclera(self):
        """Sclera colour per pixel: veins, edge shading, round-panel overflow."""
        cfg = self.config
        size = self.size
        centre = (size - 1) * 0.5

        axis = np.arange(size, dtype=np.float64) - centre
        dx = axis[None, :]
        dy = axis[:, None]
        radius = np.hypot(dx, dy)

        # 0 at the iris rim -> 1 at the panel edge. Slightly negative just under
        # the rim, where veins tuck in and show through the iris edge crossfade.
        ring = self.edge_radius - self.iris_radius
        inv_ring = 1.0 / ring if ring > 1.0 else 0.0
        t = (radius - self.iris_radius) * inv_ring

        vein_t = np.zeros((size, size), dtype=np.float64)
        # No sclera ring (the iris fills the panel) means no room for veins.
        if inv_ring > 0.0:
            veins = _build_veins(max(cfg.num_long_veins, 0),
                                 max(cfg.num_short_veins, 0),
                                 cfg.vein_seed & 0xFFFFFFFF)
            # Only the ring can hold veins; solving for a few thousand pixels of
            # iris and corner is wasted work.
            band = np.flatnonzero((t > -0.20).ravel() & (radius < self.edge_radius).ravel())
            angle = np.arctan2(np.broadcast_to(dy, (size, size)),
                               np.broadcast_to(dx, (size, size)))
            vein_t.ravel()[band] = _vein_coverage(
                veins, t.ravel()[band], angle.ravel()[band],
                radius.ravel()[band], clamp01(cfg.vein_fade))
            vein_t *= VEIN_STRENGTH

        sclera = np.array(cfg.sclera_color, dtype=np.float64)
        vein = np.array(cfg.vein_color, dtype=np.float64)
        colour = (sclera * (1.0 - vein_t)[..., None] + vein * vein_t[..., None])

        # Subtle darkening toward the edge sells the eyeball's curvature.
        colour *= (1.0 - smoothstep(0.8, 1.05, radius / self.edge_radius) * 0.12)[..., None]

        # Corners outside the round eye are never visible on the panel.
        outside = radius >= self.edge_radius
        colour[outside] = cfg.overflow_color
        return colour

    def _bake_iris(self):
        """The iris disc in its own coordinates, as colour weights.

        Returns (w_iris, w_striation, w_pupil, alpha). The first three say how
        much of each colour a pixel takes; what they leave over goes to black,
        which is how the limbal ring and the pupil fade get their darkness. No
        colour is applied here, so the palette can change per frame without
        redoing any of this.

        alpha crossfades to nothing over the last 8% of the radius. render()
        lerps against whatever the background happens to be, which is what lets
        the veins tucked under the rim stay visible through the crossfade.
        """
        radius_px = self.iris_radius
        inv_r = 1.0 / radius_px

        axis = np.arange(-radius_px, radius_px + 1, dtype=np.float64)
        dx = axis[None, :]
        dy = axis[:, None]
        distance = np.hypot(dx, dy)
        r = distance * inv_r
        angle = np.arctan2(np.broadcast_to(dy, distance.shape),
                           np.broadcast_to(dx, distance.shape))

        # Gradient: striation colour (inner) -> iris colour (outer).
        grad = np.clip(r / 0.75, 0.0, 1.0)

        # Limbal ring: darkens fully by r=0.92, before the sclera crossfade
        # starts, so the dark ring survives as a band between iris and white.
        limbal = np.clip((r - 0.78) / 0.14, 0.0, 1.0) * 0.75

        # FBM striation fibres in polar coords. The smoothstep window and
        # ceiling set fibre strength: typical fbm output (~0.5) lands mid-window
        # for a ~0.4 weight, so the striation colour reads clearly.
        striation = smoothstep(0.15, 0.9, _fbm(20.0 * angle, 6.0 * r)) * 0.85

        # Pupil edge soft fade.
        fade_inner = self.pupil_radius * inv_r
        fade_outer = (self.pupil_radius + FADE_WIDTH) * inv_r
        pupil_fade = np.clip(1.0 - (r - fade_inner) / (fade_outer - fade_inner),
                             0.0, 1.0)

        # Weights against black: the remainder of (w_iris + w_striation) is how
        # dark the pixel goes.
        base = (1.0 - limbal) * (1.0 - striation) * (1.0 - pupil_fade)
        w_iris = grad * base
        w_striation = (1.0 - grad) * base + striation * (1.0 - pupil_fade)

        # Pupil, with a one-pixel edge so it does not alias against the fade.
        # Folded into the weights rather than paint on top: the pupil covers
        # whatever is under it, so the other two weights are scaled down by it
        # here instead of being blended away every frame.
        w_pupil = np.clip(self.pupil_radius + 0.5 - distance, 0.0, 1.0)
        w_iris *= 1.0 - w_pupil
        w_striation *= 1.0 - w_pupil

        # Crossfade to the background over the last few pixels of the iris, so
        # the rim is anti-aliased instead of a jagged circle edge.
        alpha = 1.0 - smoothstep(0.92, 1.0, r)
        return w_iris, w_striation, w_pupil, alpha

    #-- render ----------------------------------------------------------------

    def set_iris_colors(self, iris_color, striation_color):
        self.iris_color = tuple(int(channel) for channel in iris_color)
        self.striation_color = tuple(int(channel) for channel in striation_color)

    def set_openness(self, openness):
        """Lid openness in [0,1]: 1.0 retracts the lids out of sight, 0.0 shuts."""
        self.openness = float(clamp01(openness))

    def render(self):
        """One frame, from the colours and openness currently set."""
        if self._sclera is None:
            self.bake()

        frame = self._sclera.copy()
        offset_x, offset_y = self._clamped_gaze()
        self._composite_iris(frame, offset_x, offset_y, self._iris_layer())
        self._draw_eyelids(frame, offset_x, offset_y, self.openness)
        return Image.fromarray(np.clip(frame, 0.0, 255.0).astype(np.uint8), "RGB")

    def _iris_layer(self):
        """Paint the baked weights with the colours currently set.

        Cached on the colour pair: a still eye pays for this once no matter how
        many frames it renders, and two frames close enough in hue to round to
        the same 8-bit colours share it too.
        """
        key = (self.iris_color, self.striation_color)
        if self._recolour_cache[0] == key:
            return self._recolour_cache[1]

        layer = (np.array(self.iris_color, dtype=np.float64) * self._w_iris[..., None]
                 + np.array(self.striation_color, dtype=np.float64) * self._w_striation[..., None]
                 + np.array(self.config.pupil_color, dtype=np.float64) * self._w_pupil[..., None])
        self._recolour_cache = (key, layer)
        return layer

    def _clamped_gaze(self):
        """Gaze offset in pixels, clamped radially to keep the iris on the eye."""
        x, y = self.config.gaze
        distance = math.hypot(x, y)
        if distance > self.max_iris_travel and distance > 0.0:
            scale = self.max_iris_travel / distance
            x, y = x * scale, y * scale
        return int(round(x)), int(round(y))

    def _composite_iris(self, frame, offset_x, offset_y, iris_layer):
        size = self.size
        radius_px = self.iris_radius
        left = size // 2 + offset_x - radius_px
        top = size // 2 + offset_y - radius_px
        span = 2 * radius_px + 1

        # Clip the disc against the canvas; a gaze at full travel on a panel
        # whose iris is large can push it past the edge.
        x0, y0 = max(left, 0), max(top, 0)
        x1, y1 = min(left + span, size), min(top + span, size)
        if x0 >= x1 or y0 >= y1:
            return

        source = (slice(y0 - top, y1 - top), slice(x0 - left, x1 - left))
        target = (slice(y0, y1), slice(x0, x1))
        alpha = self._iris_alpha[source][..., None]
        frame[target] = frame[target] * (1.0 - alpha) + iris_layer[source] * alpha

    def _draw_eyelids(self, frame, offset_x, offset_y, openness):
        """Lids close over an ellipse centred on the gaze position.

        An ellipse rather than a parabola: its corners are rounded and tangent
        instead of the pointed canthi a parabola gives, and centring it on the
        gaze makes the aperture track the iris. Height scales with openness (a
        blink); width stays fixed.
        """
        colour = np.array(self.config.eyelid_color, dtype=np.float64)
        if openness >= 1.0:
            return  # Fully open: the aperture spans the eye, lids are hidden.
        if openness <= 0.0:
            # Shut. Worth special-casing rather than letting the maths handle
            # it: at zero the aperture collapses to a line and the centre row
            # would keep a half-blended seam of sclera across the closed lid.
            frame[:] = colour
            return

        size = self.size
        centre_x = size // 2 + offset_x
        centre_y = size // 2 + offset_y
        half_width = self.edge_radius
        half_height = openness * self.edge_radius

        u = (np.arange(size, dtype=np.float64) - centre_x) / half_width
        aperture = half_height * np.sqrt(np.clip(1.0 - u * u, 0.0, None))
        rows = np.abs(np.arange(size, dtype=np.float64) - centre_y)

        # 0 inside the aperture, 1 under the lid, with a one-pixel edge.
        lid = np.clip(rows[:, None] - aperture[None, :] + 0.5, 0.0, 1.0)
        lid[:, np.abs(u) >= 1.0] = 1.0

        frame *= (1.0 - lid)[..., None]
        frame += colour * lid[..., None]


def render_eye(size=PANEL_SIZE, config=None):
    """One eye, as a PIL RGB image. Convenience wrapper for a one-off frame.

    This bakes and throws the bake away. For a sequence, hold an EyeRenderer
    and call render() on it instead -- same picture, ~20x the speed.
    """
    return EyeRenderer(size, config).render()


#------------------------------------------------------------------------------
# Main entry for testing.
#------------------------------------------------------------------------------

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="draw the eye to a file")
    parser.add_argument("--size", type=int, default=PANEL_SIZE,
                        help="frame size in pixels, square (default 480)")
    parser.add_argument("--out", default="eye.png",
                        help="where to write it; format follows the extension "
                                "(default eye.png)")
    parser.add_argument("--quality", type=int, default=60,
                        help="JPEG quality, if --out is a .jpg (default 60)")
    parser.add_argument("--contact-sheet", metavar="PATH",
                        help="render 8 hues evenly spaced round the colour "
                                "wheel into one 4x2 sheet, to check the palette")
    args = parser.parse_args()

    import time
    eye = EyeRenderer(args.size)
    started = time.monotonic()

    if args.contact_sheet:
        cell = args.size // 2
        columns, count = 4, 8
        image = Image.new("RGB", (columns * cell, (count // columns) * cell))
        for index in range(count):
            turns = index / float(count)
            eye.set_iris_colors(rotate_hue(eye.config.iris_color, turns),
                                rotate_hue(eye.config.striation_color, turns))
            frame = eye.render().resize((cell, cell))
            image.paste(frame, ((index % columns) * cell, (index // columns) * cell))
        out = args.contact_sheet
    else:
        image = eye.render()
        out = args.out

    elapsed = time.monotonic() - started
    if out.lower().endswith((".jpg", ".jpeg")):
        image.save(out, quality=args.quality, subsampling=2)
    else:
        image.save(out)
    print(f"wrote {out} ({image.width}x{image.height}, "
            f"rendered in {elapsed * 1000:.0f} ms)")

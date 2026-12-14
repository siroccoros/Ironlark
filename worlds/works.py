"""Architecture, rail works and planting for Ironlark's mountain industrial site.

Coordinates are metres, Z up. Structural pieces are Webots Solids. Paint, shallow
surface trim and small fittings are visual only, like the existing floor markings.
"""

import math
import random
from dataclasses import dataclass

from worlds import assets
from worlds.assets import box_solid as box
from worlds.assets import cyl_solid as cylinder
from worlds.assets import pbr

STEEL = pbr("", color=(0.18, 0.215, 0.235), roughness=0.55, metalness=0.25)
ZINC = pbr("", color=(0.56, 0.59, 0.59), roughness=0.43, metalness=0.37)
TEAL = pbr("", color=(0.16, 0.31, 0.31), roughness=0.65)
OCHRE = pbr("", color=(0.83, 0.40, 0.10), roughness=0.58)
PAINT = pbr("", color=(0.81, 0.79, 0.67))
BULB = pbr("", color=(1, 0.8, 0.4), emissive=(1, 0.60, 0.18))
PI = math.pi


@dataclass(frozen=True)
class Trim:
    """A non-colliding box in world space or relative to a parent Pose."""

    center: tuple
    size: tuple
    app: str
    pitch: float = 0

    def __str__(self):
        x, y, z = self.center
        w, d, h = self.size
        return f"""Pose {{
  translation {x:.3f} {y:.3f} {z:.3f}
  rotation 0 1 0 {self.pitch:.4f}
  children [ Shape {{ appearance {self.app} geometry Box {{ size {w:.3f} {d:.3f} {h:.3f} }} castShadows FALSE }} ]
}}"""


def batch_trim(parts):
    """Draw nearby paint, slats and fittings of one finish in a single mesh.

    Preserve Webots' box UV mapping on textured details. Local parts of the
    animated extractors stay inside their parent Pose.
    """
    batches = {}
    for part in parts:
        if not isinstance(part, Trim) or not part.app.startswith("PBRAppearance") or "ImageTexture" in part.app:
            yield part
            continue
        x, y, _ = part.center
        batches.setdefault((part.app, round(x / 14), round(y / 14)), []).append(part)

    # Four corners counterclockwise on the lower face seen from above, then the upper four.
    faces = ((3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
    for (app, _, _), boxes in batches.items():
        if len(boxes) == 1:
            yield boxes[0]
            continue
        points, indices = [], []
        for part in boxes:
            x, y, z = (round(v, 3) for v in part.center)
            w, d, h = (round(v, 3) / 2 for v in part.size)
            angle = round(part.pitch, 4)
            c, s = math.cos(angle), math.sin(angle)
            base = len(points)
            for dz in (-h, h):
                for dx, dy in ((-w, -d), (w, -d), (w, d), (-w, d)):
                    points.append(f"{x + c * dx + s * dz:.5f} {y + dy:.5f} {z - s * dx + c * dz:.5f}")
            for face in faces:
                indices.append(" ".join(str(base + k) for k in face) + " -1")
        yield f"""Shape {{
  appearance {app}
  geometry IndexedFaceSet {{
    coord Coordinate {{ point [ {", ".join(points)} ] }}
    coordIndex [ {" ".join(indices)} ]
  }}
  castShadows FALSE
}}"""


def plate(number, center, yaw, size, tex):
    """Enamel sector marker. Local front is -Y."""
    x, y, z = center
    app = pbr(tex, f"bay{number}.png", roughness=0.64)
    s = size / 2
    return f"""Pose {{
  translation {x} {y} {z}
  rotation 0 0 1 {yaw}
  children [
    {Trim((0, 0.04, 0), (size + 0.08, 0.06, size + 0.08), STEEL)}
    Shape {{
      appearance {app}
      geometry IndexedFaceSet {{
        coord Coordinate {{ point [ {-s} 0 {-s}, {s} 0 {-s}, {s} 0 {s}, {-s} 0 {s} ] }}
        texCoord TextureCoordinate {{ point [ 0 0, 1 0, 1 1, 0 1 ] }}
        coordIndex [ 0 1 2 3 -1 ]
      }}
      castShadows FALSE
    }}
  ]
}}"""


def truss(name, x, y, z, width, height, color, bays):
    """Through truss along X, with a structural beam and alternating diagonal webs."""
    span = width / bays
    parts = [
        box(name, (x, y, z), (width, 0.34, 0.24), color),
        box(name + "_top", (x, y, z + height), (width, 0.26, 0.17), color),
    ]
    for i in range(bays):
        parts.append(
            Trim(
                (x - width / 2 + (i + 0.5) * span, y, z + height / 2),
                (math.hypot(span, height), 0.16 if i % 2 else 0.18, 0.13),
                color,
                (-1 if i % 2 else 1) * math.atan2(height, span),
            )
        )
    return parts


def helipad():
    parts = []
    for i in range(4):
        a = i * PI / 2
        x, y = math.cos(a), math.sin(a)
        parts.append(
            box(
                f"pad_{i}_lane",
                (x * 3.65, y * 3.65, 0.006),
                (0.085, 7.20 if i % 2 else 7.4, 0.008),
                PAINT,
                yaw=a,
                collide=False,
                cast_shadows=False,
            )
        )
        for j in (-1, 1):
            pos = (x * 3.94 - y * j * 3.4, y * 3.94 + x * j * 3.4)
            parts.extend([Trim((*pos, 0.03), (0.32, 0.32, 0.06), STEEL), Trim((*pos, 0.07), (0.21, 0.21, 0.035), BULB)])
    return parts


def utility_road(tex):
    """Intake control house beside the bend, overhead supply and bunker ventilation."""
    concrete = assets.app_proto("FormedConcrete", scale=(2, 1))
    glass = pbr(tex, "glazing.png", scale=(3, 1), roughness=0.19)
    parts = [
        box("intake", (10, -1.12, 1.45), (3.0, 2.8, 2.9), TEAL),
        box("intake_foundation", (10, -1.12, 0.22), (3.18, 2.96, 0.44), concrete),
        box("intake_roof", (10, -1.12, 3), (3.62, 3.40, 0.20), STEEL),
        Trim((10, -1.12, 2.07), (3.05, 2.86, 1.04), glass),
        Trim((10, -1.12, 2.73), (3.09, 2.89, 0.1), OCHRE),
        Trim((10, 0.32, 1.09), (0.96, 0.06, 2.18), STEEL),
        Trim((10.34, 0.28, 1.14), (0.08, 0.06, 0.38), ZINC),
        Trim((8.46, -1.12, 1.03), (0.06, 1.9, 0.53), STEEL),
        plate(1, (20.49, -5.35, 2.85), -PI / 2, 2.85, tex),
        box("bunker_hood", (19.94, 0, 4.85), (1.8, 7.55, 0.22), TEAL),
        Trim((19.02, 0, 4.86), (0.06, 7.6, 0.12), OCHRE),
        Trim((19.62, 0, 4.71), (0.14, 4.7, 0.055), BULB),
        box("bunker_fan_room", (26.5, 4, 6.65), (5, 7, 2.1), TEAL),
        box("bunker_fan_cap", (26.5, 4, 7.8), (5.4, 7.4, 0.2), STEEL),
    ]
    for i in range(6):
        parts.append(Trim((8.41, -1.12, 0.82 + 0.08 * i), (0.05, 1.83, 0.032), ZINC))
    for x, y, z, width in [(20.54, 6.5, 2.9, 4.3), (23.93, 4, 6.65, 5.8)]:
        parts.append(Trim((x, y, z), (0.09, width, 1.62), STEEL))
        for i in range(9):
            parts.append(Trim((x - 0.1, y, z - 0.72 + i * 0.18), (0.15, width - 0.12, 0.066), ZINC))
    for i, y in enumerate((-7.6, -6.05)):
        parts.append(cylinder(f"vent_stack_{i}", (25, y, 8.6), 0.54, 6, ZINC, subdiv=24))
        for z in (6, 8, 10.8, 11.52):
            parts.append(cylinder(f"stack_band_{i}_{z}", (25, y, z), 0.58, 0.16, STEEL, collide=False))
    # A pipe rack crosses the approach above the road and continues to the tank farm.
    for i, y in enumerate((6.3, -4.6, -13.6, -22.6)):
        parts.extend(
            [
                box(f"rack_foot_{i}", (14.9, y, 0.5), (1.6, 0.8, 1), concrete),
                box(f"rack_leg_{i}", (14.9, y, 2.87), (0.42, 0.41, 4.26), STEEL),
                box(f"rack_cap_{i}", (14.9, y, 5), (2, 0.52, 0.28), STEEL),
            ]
        )
    for i, x in enumerate((14.52, 15.28)):
        parts.extend(
            [
                cylinder(f"main_{i}", (x, -8.15, 5.43), 0.29, 28.9, OCHRE if i else ZINC, (1, 0, 0, PI / 2)),
                cylinder(f"riser_{i}", (x, 6.3, 2.71), 0.29, 5.42, OCHRE if i else ZINC),
                cylinder(f"feed_{i}", (x, -22.6, 2.71), 0.29, 5.42, OCHRE if i else ZINC),
            ]
        )
        for y in (-22, -14, -5, 0.2, 5.7):
            parts.append(cylinder(f"joint_{i}_{y}", (x, y, 5.43), 0.34, 0.16, STEEL, (1, 0, 0, PI / 2), collide=False))
    # Interior service conduits and wall stripe, outside the central flight lanes.
    for y in (-9.73, 9.73):
        parts.append(Trim((30.2, y, 1.42), (17.4, 0.05, 0.38), TEAL))
        for z in (3.45, 3.85):
            parts.append(
                cylinder(f"return_{y}_{z}", (30, y, z), 0.15, 17, ZINC if z < 3.6 else OCHRE, (0, 1, 0, PI / 2))
            )
    parts.extend([Trim((38.98, 0, 1.42), (0.06, 19.6, 0.38), TEAL), plate(1, (38.88, -2.4, 3.08), -PI / 2, 2.5, tex)])
    return parts


def street(tex):
    """Offset brick mill and taller offices, linked over the street to the parking deck."""
    concrete = assets.app_proto("FormedConcrete", scale=(4, 2))
    brick = assets.app_proto("RedBricks", scale=(6, 4))
    glass = pbr(tex, "glazing.png", scale=(8, 1), roughness=0.2)
    parts = [
        box("gallery", (0, 14.3, 6.25), (10.6, 2.4, 2.6), glass),
        box("gallery_sill", (0, 14.3, 4.98), (10.8, 2.55, 0.45), STEEL),
        box("gallery_cap", (0, 14.3, 7.58), (10.8, 2.7, 0.24), STEEL),
        Trim((0, 13, 5.24), (10.84, 0.14, 0.14), OCHRE),
        plate(2, (-4.95, 21.49, 2.65), 0, 2.8, tex),
        box("deck_parapet", (0, 22, 5.57), (21.9, 0.32, 0.54), concrete),
        Trim((0, 21.53, 4.92), (20.9, 0.12, 0.46), TEAL),
        Trim((0, 39.77, 1.36), (20.55, 0.07, 0.53), TEAL),
        plate(2, (0, 39.68, 3.02), 0, 2.2, tex),
    ]
    for i, (x, y, w, d, h) in enumerate(
        ((-9.3, 13, 8, 8.2, 9), (9, 14.6, 7.4, 8.8, 12), (-24, 25, 10, 15, 15), (-36, 30, 8, 18, 8.5))
    ):
        front = y - d / 2
        parts.append(
            assets.building_block(
                f"mill_{i}", (x, y, h / 2), (w, d, h), brick if i % 2 == 0 else concrete, STEEL, tex_url=tex
            )
        )
        parts.extend(
            [
                box(f"sidewalk_{i}", (x, y, 0.08), (w + 1.8, d + 2.7, 0.16), concrete),
                Trim((x, front - 0.05, 1.45), (2.06, 0.1, 2.9), STEEL),
                Trim((x, front - 0.13, 1.45), (1.8, 0.1, 2.5), TEAL),
                Trim((x, front - 0.2, 1.45), (0.06, 0.06, 2.46), ZINC),
                box(f"entry_{i}", (x, front - 0.5, 3), (3.5, 1.15, 0.18), STEEL),
                box(f"mill_hvac_{i}", (x + 1, y + 1, h + 0.95), (3.8, 3, 1.34), ZINC),
            ]
        )
        for dx in (-w * 0.42, w * 0.42):
            parts.append(Trim((x + dx, front - 0.09, (h - 0.04) / 2), (0.39, 0.24, h - 0.04), concrete))
    for x in (-16, -19):
        parts.append(cylinder(f"mill_stack_{x}", (x, 35, 10), 1.25, 20, brick, subdiv=28))
        for z in (14, 17, 19.7):
            parts.append(cylinder(f"hoop_{x}_{z}", (x, 35, z), 1.32, 0.31, STEEL, collide=False, subdiv=28))
    for x in range(-3, 4):
        parts.append(Trim((x, 8.1, 0.007), (0.47, 1.83, 0.01), PAINT))
    for y in (10.9, 14, 17.1, 20.2):
        parts.append(Trim((0, y, 0.008), (0.1, 1.54, 0.01), PAINT))
    for x in (-3.95, 3.95):
        parts.append(Trim((x, 14.3, 0.007), (0.095, 10.5, 0.009), PAINT))
    for x in (-10.13, 10.13):
        parts.append(Trim((x, 31, 1.36), (0.08, 17.4, 0.53), TEAL))
        for y in (26.7, 30.25, 33.75, 36.95):
            parts.append(box(f"wheel_stop_{x}_{y}", (x * 0.91, y, 0.09), (0.24, 1.8, 0.18), STEEL))
    return parts


def freight(tex):
    """Travelling gantry over two container rows, clerestory roofs and loading bays."""
    parts = [
        plate(3, (6.3, -21.49, 2.97), PI, 3.18, tex),
        box("dock_canopy", (0, -20.94, 5.28), (21.7, 2.65, 0.28), STEEL),
        Trim((0, -19.59, 5.28), (21.8, 0.09, 0.19), OCHRE),
        box("trolley", (4, -12, 7.44), (3, 3.7, 0.67), STEEL),
        box("crane_cab", (5, -10.9, 8.56), (1.88, 1.6, 1.65), pbr(tex, "glazing.png", scale=(2, 1), roughness=0.15)),
        box("crane_cab_cap", (5, -10.9, 9.45), (2.14, 1.87, 0.16), OCHRE),
        box("spreader", (4, -12, 5.22), (2, 2.56, 0.34), OCHRE),
    ]
    for x in (-11.65, 11.65):
        parts.append(box(f"crane_track_{x}", (x, -13.55, 0.065), (0.25, 14.3, 0.13), STEEL))
        parts.append(box(f"bogie_{x}", (x, -12, 0.44), (0.87, 5, 0.62), STEEL))
        for y in (-13.45, -10.55):
            parts.extend(
                [
                    box(f"crane_{x}_{y}", (x, y, 3.64), (0.48, 0.51, 6), OCHRE),
                    Trim((x, y, 1.25), (0.52, 0.55, 0.66), STEEL),
                ]
            )
    for y in (-13.45, -10.55):
        parts.extend(truss(f"gantry_{y}", 0, y, 6.65, 25, 1.29, OCHRE, 16))
    for x in (3.3, 4.7):
        for y in (-13, -11):
            parts.append(cylinder(f"hoist_{x}_{y}", (x, y, 6.3), 0.046, 2, STEEL))
    for y in (-25.8, -31, -36.2):
        parts.extend(
            [
                box(f"clerestory_{y}", (0, y, 6.73), (18, 2.2, 1.46), pbr(tex, "glazing.png", scale=(12, 1))),
                box(f"monitor_{y}", (0, y, 7.51), (18.6, 2.8, 0.17), STEEL),
            ]
        )
    for x in (-7.8, 7.8):
        for layer in range(2):
            parts.append(
                assets.shipping_container(
                    f"cargo_{x}_{layer}",
                    (x, -14, 1.3 + layer * 2.6),
                    PI / 2,
                    [(0.50, 0.21, 0.13), (0.23, 0.36, 0.40)][layer ^ int(x > 0)],
                )
            )
    parts.append(assets.shipping_container("dispatch", (-2.8, -12, 1.3), 0, (0.63, 0.56, 0.42)))
    for x in (-6, 0, 6):
        parts.append(Trim((x, -20.75, 5.11), (3.4, 0.18, 0.066), BULB))
    for x in (-2.36, 2.36):
        parts.append(Trim((x, -31, 0.007), (0.09, 17.5, 0.01), PAINT))
    return parts


def bench(name, center, size, app, rng):
    """Fractured rock course with continuous strata around its perimeter.

    Start at the SW corner and walk counterclockwise. Pairs of adjacent rings
    share joints. The outer envelope stays within the static Box collider.
    """
    width, depth, height = size
    edges = []
    distance = 0
    for dx, dy in ((width, 0), (0, depth), (-width, 0), (0, -depth)):
        length = abs(dx or dy)
        count = math.ceil(length / 1.15)
        for i in range(count):
            t = i / count
            edges.append((distance + t * length, rng.uniform(0.01, 0.21)))
        distance += length
    edges.append((distance, edges[0][1]))
    points, uv, indices = [], [], []
    n = len(edges)
    for row, (fraction, setback) in enumerate(((0, 0.1), (0.14, 0.02), (0.77, 0.04), (1, 0.21))):
        for i, (d, fault) in enumerate(edges):
            if i == n - 1:
                points.append(points[-i])
            else:
                x = min(width, d) - min(width, max(0, d - width - depth)) - width / 2
                y = min(depth, max(0, d - width)) - max(0, d - 2 * width - depth) - depth / 2
                cut = setback + fault + rng.uniform(0, 0.105)
                x *= 1 - 2 * cut / width
                y *= 1 - 2 * cut / depth
                z = height * (fraction - 0.5)
                if row in (1, 2):
                    z += rng.uniform(-0.14, 0.14)
                points.append((x, y, z))
            uv.append(f"{d / 6:.3f} {points[-1][2] / 5:.3f}")
            if row and i:
                k = row * n + i
                indices.append(f"{k - n - 1} {k - n} {k} -1 {k - n - 1} {k} {k - 1} -1")
    # A central fan closes the horizontal ledge with separate planar UVs.
    k = len(points)
    points.append((0, 0, height / 2))
    uv.append("0 0")
    for i in range(n):
        p = points[3 * n + i]
        points.append(p)
        x, y, _ = p
        uv.append(f"{x / 5:.3f} {y / 5:.3f}")
        if i:
            indices.append(f"{k} {k + i} {k + i + 1} -1")
    coords = ", ".join(f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in points)
    x, y, z = center
    return f"""Solid {{
  name "{name}"
  translation {x} {y} {z}
  children [ Shape {{
    appearance {app}
    geometry IndexedFaceSet {{
      coord Coordinate {{ point [ {coords} ] }}
      texCoord TextureCoordinate {{ point [ {", ".join(uv)} ] }}
      coordIndex [ {" ".join(indices)} ]
      creaseAngle 0.38
    }}
  }} ]
  boundingObject Box {{ size {width} {depth} {height} }}
}}"""


def quarry(tex, seed, direction=-1):
    """Stepped quarry benches, rail spur and timber-lined drift. Mirror for standalone canyon."""
    s = direction
    portal = -22 if s < 0 else 21
    timber = assets.app_proto("RoughOak", scale=(1, 4), color=(0.63, 0.5, 0.38))
    parts = [
        box("adit_head", (portal - s * 0.85, 0, 6.36), (1.4, 3, 2.28), STEEL),
        Trim((portal - s * 1.6, 0, 7.55), (0.16, 3.12, 0.12), OCHRE),
        box("adit_beam", (portal - s * 0.88, 0, 4.93), (0.96, 8.4, 0.64), timber),
        Trim((portal - s * 1.4, 0, 4.94), (0.08, 4.2, 0.084), BULB),
        plate(4, (portal - s * 1.62, 0, 6.32), -s * PI / 2, 2, tex),
    ]
    # Continuous ledges: the widest course defines each footprint. Inset upper
    # courses keep horizontal bedding visible along the skyline and at eye level.
    rng = random.Random(seed)
    for i, (x, y, w, d, base, height) in enumerate(
        (
            (32, 0, 21, 22.5, 5.6, 5),
            (38, 2, 10, 17, 10.6, 3.5),
            (19.7, 8.5, 4.7, 9, 0, 9),
            (19.4, -8.5, 5.2, 9, 0, 7.8),
            (15.5, 6.3, 5.3, 5, 0, 4.5),
            (15, -7.9, 5.4, 6.7, 0, 5.4),
        )
    ):
        levels = math.ceil(height / 1.7)
        h = height / levels
        for j in range(levels):
            inset = j * 0.38
            tone = rng.uniform(0.78, 1)
            face = pbr(tex, "sandstone.png", "sandstone_normal.png", color=(tone, tone, tone), roughness=0.96)
            parts.append(
                bench(f"bench_{i}_{j}", (s * x, y, base + (j + 0.5) * h), (w - inset, d - inset, h), face, rng)
            )
    for side in (-1, 1):
        parts.extend(
            [
                box(f"adit_post_{side}", (portal - s * 0.88, side * 3.46, 2.36), (0.9, 0.7, 4.72), timber),
                box(f"rail_{side}", (s * 22.7, side * 0.6, 0.13), (30.2, 0.085, 0.12), ZINC),
            ]
        )
        for j in range(3):
            parts.append(Trim((portal - s * 1.36, side * 3.46, 0.6 + j * 1.74), (0.08, 0.72, 0.19), STEEL))
    for i in range(49):
        parts.append(Trim((s * (7.9 + i * 0.62), 0, 0.039), (0.23, 1.94, 0.078), timber))
    for i, x in enumerate((10.2, 12.7)):
        parts.extend(
            [
                box(f"skip_axle_{i}", (s * x, 0, 0.41), (2.16, 1.4, 0.43), STEEL),
                box(f"skip_{i}", (s * x, 0, 1), (2.2, 1.6, 0.88), OCHRE),
                Trim((s * x, 0, 1.41), (2.24, 1.66, 0.15), STEEL),
            ]
        )
        for dx in (-0.72, 0.72):
            for y in (-0.65, 0.65):
                parts.append(
                    cylinder(
                        f"wheel_{i}_{dx}_{y}",
                        (s * x + dx, y, 0.39),
                        0.21,
                        0.22,
                        STEEL,
                        (1, 0, 0, PI / 2),
                        collide=False,
                    )
                )
    for y in (-8.9, 8.9):
        parts.append(cylinder(f"duct_{y}", (s * 31, y, 4.15), 0.32, 17.4, ZINC, (0, 1, 0, PI / 2)))
    return parts


def tank_farm(tex):
    parts = []
    for i, (x, y, h) in enumerate(((21, -22, 9), (28, -22, 12), (35, -22, 12), (28, -31, 7), (35, -31, 7))):
        parts.append(
            cylinder(
                f"tank_{i}", (x, y, h / 2), 2.95, h, pbr(tex, "concrete.png", scale=(5, 3), roughness=0.48), subdiv=32
            )
        )
        for z, height, app in ((0.22, 0.44, STEEL), (h - 1.6, 1.1, TEAL), (h - 0.12, 0.24, ZINC)):
            parts.append(cylinder(f"band_{i}_{z}", (x, y, z), 3, height, app, collide=False, subdiv=32))
        parts.append(cylinder(f"hatch_{i}", (x, y, h + 0.25), 0.75, 0.5, STEEL))
    for i, y in enumerate((-22, -22.6)):
        parts.append(cylinder(f"manifold_{i}", (16.6, y, 1.1 + i * 0.6), 0.26, 3.7, ZINC, (0, 1, 0, PI / 2)))
    return parts


def grasses(seed, patches):
    """Clustered 3D sedge tussocks with finite-width solid blades and upward-blended normals."""
    rng = random.Random(seed)
    rnd = rng.random
    cos = math.cos
    sin = math.sin
    sqrt = math.sqrt
    tau = 2.0 * PI
    blades = (([], []), ([], []), ([], []))
    for cx, cy, rx, ry in patches:
        for _ in range(max(4, int(10 * rx * ry))):
            r = sqrt(rnd())
            a0 = rnd() * tau
            x = cx + rx * r * cos(a0)
            y = cy + ry * r * sin(a0)
            h = (0.16 + 0.28 * rnd()) * (1.0 - 0.45 * r)
            base_ang = rnd() * tau
            for k in range(5):
                a = base_ang + (k + 0.65 * (rnd() - 0.5)) * (tau / 5.0)
                dx = cos(a)
                dy = sin(a)
                # Right-handed local basis: u = (dx, dy) along lean, v = (-dy, dx) lateral.
                w = 0.036 + 0.022 * rnd()
                t = 0.024 + 0.014 * rnd()
                wt = 0.42 * w
                tt = 0.42 * t
                lean = (0.18 + 0.55 * rnd()) * h
                bx = x + dx * 0.07
                by = y + dy * 0.07
                tx = bx + dx * lean
                ty = by + dy * lean
                hz = h * (0.64 + 0.36 * rnd())
                pts, nrms = blades[int(rnd() * 3)]
                # 3-sided solid tapered prism rooted below z=0 (no coplanar double-sided faces or 0-width needle tips).
                pts.append(
                    f"{bx - t * dx:.2f} {by - t * dy:.2f} -0.02, "
                    f"{bx + 0.35 * t * dx + w * dy:.2f} {by + 0.35 * t * dy - w * dx:.2f} -0.02, "
                    f"{bx + 0.35 * t * dx - w * dy:.2f} {by + 0.35 * t * dy + w * dx:.2f} -0.02, "
                    f"{tx - tt * dx:.2f} {ty - tt * dy:.2f} {hz:.2f}, "
                    f"{tx + 0.35 * tt * dx + wt * dy:.2f} {ty + 0.35 * tt * dy - wt * dx:.2f} {hz:.2f}, "
                    f"{tx + 0.35 * tt * dx - wt * dy:.2f} {ty + 0.35 * tt * dy + wt * dx:.2f} {hz:.2f}"
                )
                # Soft upward-hemisphere normals eliminate harsh sunlit/dark side strobing across blades.
                n0x, n0y = -0.26 * dx, -0.26 * dy
                n1x, n1y = 0.14 * dx + 0.22 * dy, 0.14 * dy - 0.22 * dx
                n2x, n2y = 0.14 * dx - 0.22 * dy, 0.14 * dy + 0.22 * dx
                ntx, nty = 0.16 * dx, 0.16 * dy
                nrms.append(
                    f"{n0x:.2f} {n0y:.2f} 0.96, {n1x:.2f} {n1y:.2f} 0.96, {n2x:.2f} {n2y:.2f} 0.96, "
                    f"{ntx:.2f} {nty:.2f} 0.98, {ntx:.2f} {nty:.2f} 0.98, {ntx:.2f} {nty:.2f} 0.98"
                )
    parts = []
    for (pts, nrms), color in zip(blades, ((0.26, 0.31, 0.15), (0.34, 0.37, 0.18), (0.20, 0.26, 0.14))):
        if not pts:
            continue
        coords = ", ".join(pts)
        normals = ", ".join(nrms)
        faces = " ".join(
            f"{i} {i + 1} {i + 4} {i + 3} -1 "
            f"{i + 1} {i + 2} {i + 5} {i + 4} -1 "
            f"{i + 2} {i} {i + 3} {i + 5} -1 "
            f"{i + 3} {i + 4} {i + 5} -1"
            for i in range(0, len(pts) * 6, 6)
        )
        parts.append(f"""Shape {{
  appearance {pbr("", color=color, roughness=0.95)}
  geometry IndexedFaceSet {{
    coord Coordinate {{ point [ {coords} ] }}
    normal Normal {{ vector [ {normals} ] }}
    coordIndex [ {faces} ]
  }}
  castShadows FALSE
}}""")
    return parts


def settling_pool(tex):
    """A low walled basin in the grove, crossed by a maintenance footbridge."""
    curb = assets.app_proto("FormedConcrete", scale=(5, 1))
    water = pbr(tex, normal="ripples.png", color=(0.11, 0.26, 0.26), roughness=0.15, metalness=0.19)
    parts = [
        box("settling_pool", (28, 28, 0.22), (12, 11, 0.44), water),
        box("footbridge", (28, 26, 0.87), (14, 1.84, 0.26), assets.app_proto("RoughOak", scale=(6, 1))),
    ]
    for side in (-1, 1):
        parts.extend(
            [
                box(f"pool_end_{side}", (28 + 6 * side, 28, 0.36), (0.38, 11.4, 0.72), curb),
                box(f"pool_side_{side}", (28, 28 + 5.5 * side, 0.36), (11.60, 0.38, 0.72), curb),
                box(f"walk_rail_{side}", (28, 26 + side * 0.86, 1.92), (13.9, 0.08, 0.08), OCHRE),
            ]
        )
        for i in range(8):
            parts.append(
                box(f"walk_post_{side}_{i}", (21.1 + i * 1.97, 26 + side * 0.86, 1.46), (0.07, 0.07, 0.98), STEEL)
            )
        for j in range(4):
            parts.append(
                box(
                    f"step_{side}_{j}",
                    (28 + side * (7.15 + j * 0.3), 26, 0.4 - 0.1 * j),
                    (0.3, 1.84, 0.8 - 0.2 * j),
                    curb,
                )
            )
    return parts


def tree_line(seed, rim_box, existing=()):
    """Unified 3D alpine woodland along the non-flyable perimeter slopes.

    Uses the exact same 3D Webots Pine, Cypress, and Oak PROTOs as the site trees
    (no flat 2D billboard sticker cards), with enableBoundingObject FALSE outside
    the flyable arena so they add zero ODE collision cost and share GPU VBOs/textures.
    """
    rng = random.Random(seed + 731)
    species = ("Pine", "Pine", "Pine", "Cypress", "Cypress", "Oak")
    placed = list(existing)
    trees = []
    min_dist_sq = 6.8 * 6.8
    for _ in range(900):
        x, y = rng.uniform(-76, 76), rng.uniform(-76, 76)
        if max(abs(x), abs(y)) < 46.0:
            continue
        # Vary stand density naturally so clearings still reveal the alpine ridge line.
        if math.sin(x / 9.0) * math.cos(y / 11.0) > rng.uniform(0.15, 1.2):
            continue
        if any((x - px) * (x - px) + (y - py) * (y - py) < min_dist_sq for px, py in placed):
            continue
        placed.append((x, y))
        z = assets.rim_height(x, y, rim_box, 22, seed) - 0.45
        kind = rng.choice(species)
        yaw = rng.uniform(0, 2 * PI)
        idx = len(trees)
        trees.append(
            f"    {kind} {{ translation {x:.2f} {y:.2f} {z:.2f} rotation 0 0 1 {yaw:.3f} "
            f'name "ridge_tree_{idx}" enableBoundingObject FALSE }}'
        )
        if len(trees) >= 130:
            break
    body = "\n".join(trees)
    return f"""DEF RIDGE_FOREST Group {{
  children [
{body}
  ]
}}"""


def water_loop(tex):
    """Water from the basin enters the pump house. Above-ground returns feed the storage yard."""
    concrete = assets.app_proto("FormedConcrete", scale=(3, 1))
    # An intake pier and covered screen house serve the far bank.
    parts = [
        box("intake_pier", (29, 36.05, 0.36), (7.25, 4.70, 0.72), concrete),
        box("screen_house", (29, 36.22, 2.23), (6.1, 3.92, 3.02), TEAL),
        box("screen_canopy", (29, 35.8, 3.83), (6.75, 5.2, 0.2), STEEL),
        Trim((29, 34.22, 2.71), (5.86, 0.09, 1.28), pbr(tex, "glazing.png", scale=(5, 1))),
        Trim((29, 33.17, 3.82), (6.61, 0.08, 0.11), OCHRE),
        Trim((32.03, 35.99, 1.85), (0.12, 1.15, 2.22), STEEL),
    ]
    for i in range(3):
        parts.append(
            box(f"screen_step_{i}", (32.8 + i * 0.34, 36, 0.27 - 0.09 * i), (0.34, 1.75, 0.54 - 0.18 * i), concrete)
        )
    for i, x in enumerate((27.35, 31.65)):
        parts.extend(
            [
                cylinder(f"draw_{i}", (x, 32.15, 1.05), 0.34, 1.45, OCHRE),
                cylinder(f"screen_{i}", (x, 33.17, 1.65), 0.34, 2.23, OCHRE, (1, 0, 0, PI / 2)),
                cylinder(f"pump_feed_{i}", (x, 16.22, 1.04), 0.43, 11.7, ZINC, (1, 0, 0, PI / 2)),
                cylinder(f"lift_{i}", (x, 10.96, 2.41), 0.3, 2.82, OCHRE),
                cylinder(f"wall_feed_{i}", (x, 10.35, 3.82), 0.24, 1.4, OCHRE, (1, 0, 0, PI / 2)),
            ]
        )
        for y in (12, 16, 20):
            parts.append(box(f"cradle_{i}_{y}", (x, y, 0.36), (1.18, 0.56, 0.72), concrete))
            parts.append(cylinder(f"collar_{i}_{y}", (x, y, 1.04), 0.5, 0.21, STEEL, (1, 0, 0, PI / 2), collide=False))
    # A secondary containment wall around the tanks with an opening for service access.
    for i, (x, y, w, d) in enumerate(
        (
            (28, -34.9, 22, 0.36),
            (39, -26.45, 0.36, 16.50),
            (28, -18, 22, 0.36),
            (17, -21.5, 0.36, 6.64),
            (17, -32.14, 0.36, 5.16),
        )
    ):
        parts.append(box(f"bund_{i}", (x, y, 0.48), (w, d, 0.96), concrete))
    for i, x in enumerate((21, 28, 35)):
        parts.append(cylinder(f"takeoff_{i}", (x, -18.8, 1.78), 0.23, 2, ZINC, (1, 0, 0, PI / 2)))
        parts.append(box(f"return_stand_{i}", (x, -17.9, 0.72), (0.63, 0.73, 1.44), STEEL))
        if i:
            parts.append(cylinder(f"crossfeed_{i}", (x, -26.5, 1.7), 0.32, 3.4, OCHRE, (1, 0, 0, PI / 2)))
    parts.append(cylinder("tank_return", (27.94, -17.9, 1.78), 0.27, 14.5, OCHRE, (0, 1, 0, PI / 2)))
    # A service road runs below the southern face of the pump hall.
    for x in range(17, 41, 4):
        parts.append(Trim((x, -14.05, 0.007), (1.95, 0.12, 0.009), PAINT))
    for x in (20, 38):
        parts.append(
            f'StreetLight {{ translation {x} -16.83 0 rotation 0 0 1 {PI / 2} on FALSE name "service_light_{x}" }}'
        )
    return parts


def silo_yard(tex):
    """Covered bulk loading line on the south side of the quarry silos."""
    concrete = assets.app_proto("RoughConcrete", scale=(2, 1))
    roof = assets.app_proto("CorrugatedMetal", scale=(9, 2), color=(0.58, 0.71, 0.68))
    parts = [
        box("weighbridge", (-17, -32, 0.105), (3.57, 11.22, 0.21), STEEL),
        box("scale_house", (-21, -34.88, 1.53), (3.06, 4.48, 3.06), TEAL),
        Trim((-20.98, -34.88, 2.08), (3.12, 4.54, 1.13), pbr(tex, "glazing.png", scale=(3, 1))),
        box("scale_roof", (-20.86, -34.88, 3.18), (3.92, 5.17, 0.24), roof),
        box("load_shed", (-30.5, -34.4, 6.34), (16.25, 6.92, 0.3), roof),
        Trim((-30.5, -37.89, 6.23), (16.29, 0.1, 0.33), OCHRE),
    ]
    for side in (-1, 1):
        parts.append(Trim((-17 + side * 1.67, -32, 0.22), (0.14, 11, 0.018), OCHRE))
        for y in (-36.9, -31.75):
            x = -30.5 + side * 7.34
            parts.append(box(f"scale_post_{x}_{y}", (x, y, 3.1), (0.34, 0.38, 6.2), STEEL))
            parts.append(box(f"scale_base_{x}_{y}", (x, y, 0.56), (0.76, 0.8, 1.12), concrete))
    for i, x in enumerate((-36, -30, -25)):
        parts.extend(
            [
                cylinder(f"gravity_feed_{i}", (x, -31.5, 7.8), 0.38, 6.35, ZINC, (1, 0, 0, -1.13)),
                box(f"loading_bin_{i}", (x, -34.42, 5.51), (2.34, 2.06, 1.38), OCHRE),
                cylinder(f"chute_{i}", (x, -34.42, 4.41), 0.54, 0.82, STEEL),
                Trim((x, -36.42, 6.16), (2, 0.28, 0.09), BULB),
                Trim((x + 2.42, -34.37, 0.007), (0.12, 7.47, 0.01), PAINT),
            ]
        )
    for i in range(7):
        parts.append(Trim((-37 + i * 3.6, -19.1, 0.007), (1.85, 0.1, 0.011), PAINT))
    return parts


def mill_lane(tex):
    """Steam lines from the paired stacks, rack and covered loading doors in the mill alley."""
    parts = [
        box("dock", (-24, 15.98, 0.56), (8.88, 3.18, 1.12), STEEL),
        box("dock_roof", (-24, 15.7, 4.9), (9.92, 3.79, 0.25), TEAL),
        Trim((-24, 13.75, 4.9), (9.91, 0.12, 0.16), OCHRE),
        box("steam_rack", (-13.8, 24.2, 5.55), (10.9, 1.25, 0.24), STEEL),
    ]
    for i, x in enumerate((-26.18, -21.82)):
        parts.append(Trim((x, 17.44, 2.92), (3.34, 0.18, 3.66), STEEL))
        for j in range(8):
            parts.append(Trim((x, 17.32, 1.31 + j * 0.42), (3.07, 0.1, 0.39), ZINC))
        parts.append(Trim((x, 17.3, 4.62), (3.11, 0.11, 0.09), BULB))
    for i, x in enumerate((-19, -16)):
        y = 23.91 + i * 0.61
        parts.extend(
            [
                cylinder(f"steam_main_{i}", (x, (35 + y) / 2, 6), 0.26, 35 - y, ZINC, (1, 0, 0, PI / 2)),
                cylinder(f"steam_branch_{i}", ((x - 8.84) / 2, y, 6), 0.26, -x - 8.84, OCHRE, (0, 1, 0, PI / 2)),
                cylinder(f"steam_drop_{i}", (-8.84, y, 5.61), 0.26, 0.82, OCHRE),
                box(f"steam_post_{i}", (-18.54 + 6.38 * i, 24.2, 2.72), (0.28, 0.47, 5.44), STEEL),
            ]
        )
    for i in range(7):
        parts.append(Trim((-14.13, 16 + 3.5 * i, 0.007), (0.12, 1.72, 0.01), PAINT))
    for y in (29, 37):
        parts.append(f'StreetLight {{ translation -12.23 {y} 0 on FALSE rotation 0 0 1 {PI} name "lane_{y}" }}')
    return parts

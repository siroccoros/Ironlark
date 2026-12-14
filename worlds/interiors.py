"""Equipment in the water works and the rail loading drift, in world metres."""

import math
import random

from worlds import assets
from worlds.works import (
    BULB,
    OCHRE,
    PAINT,
    PI,
    STEEL,
    TEAL,
    ZINC,
    bench,
    box,
    cylinder,
    pbr,
    Trim,
    batch_trim,
)

IRON = pbr("", color=(0.08, 0.105, 0.12), roughness=0.58)
RED = pbr("", color=(0.66, 0.19, 0.10), roughness=0.58)
MINT = pbr("", color=(0.35, 0.65, 0.62), emissive=(0.18, 0.84, 0.69), emissive_intensity=1.2)
X_AXIS = (0, 1, 0, PI / 2)
Y_AXIS = (1, 0, 0, PI / 2)


def _disc(center, radius, length, material, axis=X_AXIS):
    """Non-colliding cylindrical detail, such as a flange or gauge face."""
    return f"""Pose {{
  translation {" ".join(map(str, center))}
  rotation {" ".join(map(str, axis))}
  children [ Shape {{ appearance {material}
    geometry Cylinder {{ radius {radius} height {length} subdivision 24 }}
    castShadows FALSE }} ]
}}"""


def _fan(name, center, facing):
    """Recessed extractor. Only the rotor behind the grille turns."""
    x, y, z = center
    vanes = []
    for i in range(7):
        vane = Trim((0, 0, 0.59), (0.07, 0.26, 0.82), ZINC, 0.08)
        vanes.append(f"Pose {{ rotation 1 0 0 {i * math.tau / 7} children [ {vane} ] }}")
    parts = [
        cylinder(name.lower() + "_housing", (x, y, z), 1.24, 0.34, STEEL, X_AXIS, subdiv=32),
        _disc((x + facing * 0.18, y, z), 1.09, 0.04, IRON),
        f"DEF {name} Pose {{ translation {x + facing * 0.31} {y} {z} children [ {' '.join(vanes)} ] }}",
        _disc((x + facing * 0.33, y, z), 0.25, 0.19, OCHRE),
    ]
    for i in range(-5, 6):
        dz = i * 0.19
        parts.append(Trim((x + facing * 0.45, y, z + dz), (0.035, 2 * math.sqrt(1.13**2 - dz**2), 0.036), STEEL))
    for dy in (-1.14, 1.14):
        parts.append(Trim((x + facing * 0.3, y + dy, z), (0.32, 0.09, 2.3), STEEL))
    return parts


def _pump_discharge(i, x):
    """Sweep a pipe out of the volute and turn up into the lower flange."""
    sides, steps = 24, 10
    points, faces = [], []
    # The elbow Solid is rotated about X, so +Y is up and -Z points out
    # of the pump. Keep the original two simple cylinder collision proxies.
    for row in range(steps + 2):
        bend = max(0, row - 1) * PI / (2 * steps)
        for j in range(sides):
            a = j * math.tau / sides
            radius = 0.49 + 0.33 * math.sin(a)
            up = 0.49 - radius * math.cos(bend)
            out = radius * math.sin(bend) if row else -0.20
            points.append(f"{0.33 * math.cos(a):.5f} {up:.5f} {-out:.5f}")
            if row:
                p = (row - 1) * sides + j
                q = (row - 1) * sides + (j + 1) % sides
                faces.append(f"{p} {q} {q + sides} {p + sides} -1")
    # Both ends are buried, one inside the pump and one inside the flange.
    return f"""Solid {{
  translation {x} 5.96 0.93
  rotation 1 0 0 1.571
  name "elbow_{i}"
  children [ Shape {{
    appearance {OCHRE}
    geometry IndexedFaceSet {{
      coord Coordinate {{ point [ {", ".join(points)} ] }}
      coordIndex [ {" ".join(faces)} ]
      creaseAngle 0.65
    }}
  }} ]
  boundingObject Cylinder {{ height 1.10 radius 0.34 }}
}}
Solid {{
  translation {x} 6.45 2.36
  name "discharge_{i}"
  children [ Pose {{
    translation 0 0 0.26
    children [ Shape {{ appearance {OCHRE} geometry Cylinder {{ radius 0.33 height 2.40 subdivision 24 }} }} ]
  }} ]
  boundingObject Cylinder {{ height 2.92 radius 0.33 }}
}}"""


def pump_hall(tex):
    """Two vertical pump sets, a horizontal pressure vessel and a raised control booth."""
    concrete = pbr(tex, "concrete.png", "concrete_normal.png", scale=(2, 1), color=(0.7, 0.72, 0.71))
    enamel = pbr("", color=(0.12, 0.41, 0.43), roughness=0.38, metalness=0.15)
    parts = _fan("PUMP_EXTRACTOR", (38.83, 2.25, 2.65), -1)
    # The high feed pipe crosses the pump bank, with two branches into the wall mains.
    parts.extend(
        [
            cylinder("water_header", (29.5, 6.45, 3.82), 0.29, 6.4, OCHRE, X_AXIS),
            box("pump_raft", (29.5, 4.93, 0.16), (7.5, 3.65, 0.32), concrete),
            Trim((29.5, 3.09, 0.24), (7.48, 0.04, 0.09), OCHRE),
        ]
    )
    for i, x in enumerate((27.35, 31.65)):
        angle = -0.48 + i * 1.24
        parts.extend(
            [
                cylinder(f"volute_{i}", (x, 4.8, 1.01), 1.24, 1.38, enamel, subdiv=32),
                cylinder(f"motor_{i}", (x, 4.8, 2.27), 0.84, 1.14, TEAL, subdiv=32),
                _pump_discharge(i, x),
                _disc((x, 6.45, 3.82), 0.38, 0.84, OCHRE),
                cylinder(f"branch_{i}", (x, 8.06, 3.82), 0.24, 3.2, OCHRE, Y_AXIS),
                _disc((x, 3.58, 1.06), 0.47, 0.18, STEEL, Y_AXIS),
                _disc((x, 3.47, 1.06), 0.36, 0.06, PAINT, Y_AXIS),
                Trim(
                    (x + 0.115 * math.sin(angle), 3.416, 1.06 + 0.115 * math.cos(angle)),
                    (0.033, 0.03, 0.255),
                    RED,
                    angle,
                ),
                _disc((x, 3.40, 1.06), 0.05, 0.05, IRON, Y_AXIS),
            ]
        )
        for tick in range(-4, 5):
            a = tick * 0.55
            parts.append(
                Trim(
                    (x + 0.292 * math.sin(a), 3.435, 1.06 + 0.292 * math.cos(a)),
                    (0.022, 0.018, 0.074),
                    RED if tick == 4 else STEEL,
                    a,
                )
            )
        for z, r in ((0.41, 1.31), (1.66, 1.29), (1.85, 0.94), (2.82, 0.93)):
            parts.append(_disc((x, 4.8, z), r, 0.12, ZINC, (0, 0, 1, 0)))
        for j in range(14):
            a = math.tau * j / 14
            parts.append(Trim((x + 0.84 * math.cos(a), 4.8 + 0.84 * math.sin(a), 2.31), (0.11, 0.11, 0.83), enamel))
        for z in (1.45, 3.32):
            parts.append(_disc((x, 6.45, z), 0.43, 0.14, STEEL, (0, 0, 1, 0)))
    # The vessel sits across the south bay on saddles. Its outlet joins the low return.
    parts.extend(
        [
            cylinder("surge_vessel", (26.4, -5.97, 1.72), 1.31, 4.55, PAINT, Y_AXIS, subdiv=32),
            cylinder("surge_return", (26.4, -8.87, 1.72), 0.33, 1.34, ZINC, Y_AXIS),
            cylinder("surge_riser", (26.4, -9.47, 2.6), 0.24, 1.76, ZINC),
            _disc((26.4, -3.66, 1.72), 1.2, 0.14, TEAL, Y_AXIS),
            _disc((26.4, -3.54, 1.72), 0.7, 0.17, STEEL, Y_AXIS),
            _disc((26.4, -3.42, 1.72), 0.52, 0.09, ZINC, Y_AXIS),
        ]
    )
    for y in (-7.45, -4.5):
        parts.append(box(f"saddle_{y}", (26.4, y, 0.54), (2.63, 0.48, 1.08), concrete))
        parts.append(_disc((26.4, y, 1.72), 1.36, 0.27, STEEL, Y_AXIS))
    # Walk-in switchgear aisle on the back wall with paired pilot lamps.
    for i in range(4):
        y = 4.36 + 1.28 * i
        parts.append(box(f"switchgear_{i}", (38.33, y, 1.32), (1.26, 1.23, 2.64), TEAL))
        parts.append(Trim((37.68, y, 1.69), (0.06, 1.07, 1.31), STEEL))
        for j in range(3):
            parts.append(Trim((37.64, y + j * 0.28 - 0.28, 2), (0.04, 0.16, 0.11), BULB if i == 2 and j == 0 else MINT))
            parts.append(Trim((37.64, y, 1.25 + j * 0.13), (0.04, 0.79, 0.06), IRON))
    glass = pbr(tex, "glazing.png", scale=(4, 1), roughness=0.22)
    parts.extend(
        [
            box("operator_plinth", (36.82, -6.97, 0.6), (4.28, 5.3, 1.2), concrete),
            box("operator_cabin", (36.96, -6.97, 1.68), (3.98, 5.27, 0.96), TEAL),
            box("operator_windows", (36.96, -6.97, 2.94), (3.97, 5.26, 1.56), glass),
            box("operator_canopy", (36.75, -6.97, 3.85), (4.44, 5.42, 0.26), STEEL),
            Trim((34.505, -6.97, 3.85), (0.06, 5.39, 0.1), BULB),
            Trim((34.91, -8.35, 2.40), (0.15, 1.24, 2.36), STEEL),
            Trim((34.81, -8.35, 2.9), (0.06, 0.95, 0.86), glass),
        ]
    )
    for i in range(7):
        x, h = 32.25 + i * 0.37, (i + 1) * 1.2 / 7
        parts.append(box(f"operator_step_{i}", (x, -8.35, h / 2), (0.37, 1.55, h), STEEL))
        parts.append(Trim((x - 0.18, -8.35, h - 0.027), (0.035, 1.54, 0.07), OCHRE))
        if i % 3 == 0:
            parts.append(Trim((x, -7.64, h + 0.5), (0.08, 0.08, 1), OCHRE))
    parts.append(Trim((33.36, -7.64, 1.68), (2.78, 0.10, 0.09), OCHRE, -0.434))
    for y in (-2.38, 2.38):
        parts.append(Trim((29.42, y, 0.007), (15.54, 0.12, 0.01), OCHRE))
    for i in range(9):
        parts.append(Trim((22.5 + i * 1.78, -2.12, 0.007), (0.93, 0.08, 0.01), PAINT))
    return parts


def ore_station(tex, seed, direction):
    """Mine railway terminus. The standalone canyon approaches from the opposite side."""
    s = direction
    timber = assets.app_proto("RoughOak", scale=(1, 4), color=(0.66, 0.52, 0.38))
    ore = pbr(tex, "basalt.png", "basalt_normal.png", color=(0.63, 0.58, 0.56), roughness=0.97)
    rng = random.Random(seed + 301)
    rear = 39.63 if s < 0 else 40.63
    parts = _fan("MINE_EXTRACTOR", (s * rear, -2.42, 2.66), -s)
    # Offset outcrops form two recesses for the winch and the intake hopper.
    for i, (x, y, w, d) in enumerate(
        ((26.6, -8.8, 7.4, 4.6), (29.3, -6.83, 4.2, 3.3), (37.7, 7.8, 5.4, 6.15), (25.5, 9.6, 6.2, 3.6))
    ):
        for j in range(3):
            inset = (0.04, 0.4, 0.19)[j]
            parts.append(
                bench(f"drift_face_{i}_{j}", (s * x, y, 0.87 + 1.74 * j), (w - inset, d - inset, 1.74), ore, rng)
            )
    # The line through the entrance runs under the discharge gate to a buffer.
    for side in (-1, 1):
        parts.append(box(f"buffer_leg_{side}", (s * 37.8, side * 0.6, 0.64), (0.24, 0.23, 1.22), STEEL))
    parts.append(box("buffer_stop", (s * 37.8, 0, 1.19), (0.32, 2.3, 0.38), RED))
    for i in range(3):
        parts.append(Trim((s * 37.62, 0.7 * (i - 1), 1.19), (0.06, 0.29, 0.36), PAINT))
    # A loaded skip directly under the hopper. The rails contact the wheel treads.
    x = s * 33.3
    parts.extend(
        [
            box("loaded_skip", (x, 0, 1.02), (2.92, 1.75, 1.02), OCHRE),
            box("skip_rim", (x, 0, 1.56), (3.04, 1.86, 0.14), STEEL),
            bench("skip_ore", (x, 0, 1.71), (2.88, 1.73, 0.32), ore, rng),
        ]
    )
    for dx in (-1, 1):
        for side in (-1, 1):
            parts.append(_disc((x + dx, side * 0.6, 0.43), 0.24, 0.21, IRON, Y_AXIS))
            parts.append(Trim((x + dx, side * 0.88, 1), (0.16, 0.085, 1.05), STEEL))
    # A steel loading frame straddles the track. Leave the full west/east bypass open south of it.
    for dx in (-1.38, 1.38):
        for y in (-1.72, 1.72):
            parts.append(box(f"load_post_{dx}_{y}", (x + dx, y, 2.19), (0.31, 0.33, 4.38), TEAL))
            parts.append(Trim((x + dx, y, 0.49), (0.36, 0.38, 0.98), OCHRE))
        parts.append(box(f"load_cap_{dx}", (x + dx, 0, 4.24), (0.36, 4.08, 0.34), STEEL))
    parts.extend(
        [
            box("ore_hopper", (x, 0, 3.73), (2.52, 2.86, 1.18), OCHRE),
            box("hopper_throat", (x, 0, 2.94), (1.5, 1.67, 0.4), RED),
            box("hopper_gate", (x, 0, 2.69), (1.65, 1.88, 0.18), STEEL),
            Trim((x - s * 1.29, 0, 3.84), (0.09, 2.21, 0.18), BULB),
            box("crusher", (x, 8.23, 1.39), (3.04, 2.58, 2.78), TEAL),
            box("crusher_lip", (x, 8.23, 2.8), (3.15, 2.71, 0.26), OCHRE),
            bench("run_of_mine", (x, 8.23, 3.01), (3.03, 2.48, 0.56), ore, rng),
        ]
    )
    # Inclined flight of the feed conveyor. Give the belt its own pitched collider.
    slope = math.atan2(2.82, 6.1)
    length = math.hypot(2.82, 6.1)
    parts.append(f"""Solid {{
      translation {x} 4.27 2.64
      rotation 1 0 0 {-slope}
      name "ore_conveyor"
      children [
        {Trim((0, 0, 0), (1.58, length, 0.33), IRON)}
        {Trim((-0.86, 0, 0), (0.12, length, 0.58), OCHRE)}
        {Trim((0.86, 0, 0), (0.12, length, 0.58), OCHRE)}
      ]
      boundingObject Box {{ size 1.78 {length} 0.58 }}
    }}""")
    for i in range(10):
        t = (i + 0.5) / 10
        parts.append(_disc((x, 1.22 + t * 6.1, 3.92 - t * 2.82), 0.17, 1.92, ZINC))
    # Drum hoist in the opposite bay with a cable running to the shuttered haulage drift.
    parts.extend(
        [
            box("winch_bed", (s * 35.2, -7.41, 0.37), (3.58, 3.04, 0.74), STEEL),
            cylinder("winding_drum", (s * 35.2, -7.41, 1.67), 0.89, 2.41, RED, Y_AXIS, subdiv=28),
            box("haulage_shutter", (s * rear, -7.25, 1.98), (0.31, 4.89, 3.96), IRON),
            Trim((s * (rear - 0.3), -7.25, 4.06), (0.17, 3.38, 0.1), BULB),
            cylinder("haul_rope", (s * (35.2 + rear) / 2, -7.41, 2.48), 0.054, rear - 35.2, STEEL, X_AXIS),
        ]
    )
    for i in range(8):
        parts.append(_disc((s * 35.2, -8.04 + i * 0.18, 1.67), 0.92, 0.15, STEEL))
        parts.append(Trim((s * (rear - 0.17), -7.25, 0.36 + i * 0.47), (0.07, 4.6, 0.16), STEEL))
    for side in (-1, 1):
        parts.append(_disc((s * 35.2, -7.41 + side * 1.13, 1.67), 1.05, 0.14, OCHRE, Y_AXIS))
        parts.append(box(f"shaft_post_{side}", (s * (rear - 0.35), -7.25 + side * 2.4, 2.2), (0.47, 0.42, 4.4), timber))
    for i in range(5):
        parts.append(Trim((s * (24.7 + i * 3), -2.62, 0.024), (0.85, 0.15, 0.035), BULB))
    return parts


def service_van(name, x, y, facing, paint):
    """Parked maintenance fleet. Local +X faces the aisle, rear wheels against the stop."""
    glass = pbr("", color=(0.09, 0.16, 0.19), roughness=0.26, metalness=0.18)
    pieces = [
        Trim((0, 0, -0.22), (4.48, 1.83, 0.87), paint),
        Trim((-0.44, 0, 0.57), (3.6, 1.82, 0.86), paint),
        Trim((1.41, 0, 0.53), (0.15, 1.73, 0.8), glass, -0.28),
        Trim((2.24, 0, -0.5), (0.16, 1.88, 0.24), STEEL),
        Trim((2.24, 0, -0.12), (0.08, 0.89, 0.46), IRON),
        Trim((2.3, 0, -0.43), (0.09, 0.51, 0.14), PAINT),
        Trim((-0.57, 0, 1.11), (0.29, 0.76, 0.15), OCHRE),
    ]
    for i in range(4):
        pieces.append(Trim((2.289, 0, 0.044 - i * 0.106), (0.04, 0.83, 0.024), STEEL))
    for side in (-1, 1):
        pieces.extend(
            [
                Trim((0.82, side * 0.91, 0.56), (0.92, 0.05, 0.61), glass),
                Trim((-0.74, side * 0.92, 0.02), (3, 0.05, 0.16), OCHRE),
                Trim((1.13, side * 1.01, 0.39), (0.14, 0.22, 0.25), STEEL),
                Trim((2.245, side * 0.68, -0.03), (0.055, 0.46, 0.265), STEEL),
                Trim((2.283, side * 0.66, -0.02), (0.035, 0.32, 0.156), ZINC),
                Trim((2.284, side * 0.853, -0.02), (0.034, 0.058, 0.16), OCHRE),
                Trim((1.59, side * 0.4, 0.255), (0.045, 0.66, 0.036), IRON),
                Trim((0.56, side * 0.939, 0.175), (0.21, 0.033, 0.044), STEEL),
                Trim((-2.24, side * 0.78, 0.09), (0.07, 0.14, 0.62), RED),
            ]
        )
        for axle in (-1.49, 1.47):
            pieces.append(_disc((axle, side * 0.87, -0.7), 0.36, 0.25, IRON, Y_AXIS))
            pieces.append(_disc((axle, side * 1.0, -0.7), 0.2, 0.035, ZINC, Y_AXIS))
    return f"""Solid {{
  translation {x} {y} 1.06
  rotation 0 0 1 {facing}
  name "{name}"
  children [ {" ".join(map(str, batch_trim(pieces)))} ]
  boundingObject Box {{ size 4.56 2 2.12 }}
}}"""

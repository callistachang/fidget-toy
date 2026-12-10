# /// script
# requires-python = ">=3.10,<3.13"
# dependencies = ["cadquery>=2.4"]
# ///
"""Swappable fidget tops for the haptic knob's 32 mm hollow-shaft gimbal motor.

    hub      slides over the motor's rotor (crush ribs), with a hex post on top
    tops     drop onto the hex post (it carries the torque) and are held by one
             M3 screw from the top, hidden in the thumb dimple; an M3 nut sits
             in a trap under the hub floor (fit it before pressing the hub on)

Run:   uv run cad/knob_tops.py            build everything into cad/out/
       uv run cad/knob_tops.py flywheel   build just one part

Each part comes out as STEP (to open in Fusion/Onshape) and STL (to slice),
and the run prints each top's mass and spin inertia so you can compare them.

Measure your motor first and set MOTOR below: rotor_od with calipers, and
grip_depth no more than how far the rotor stands above your base. Print the hub
first, check the fit on the rotor, and adjust FIT.press if needed.

A new top is a function returning a solid that sits on z=0 (the side that
faces the hub), passed through socket() so it fits the hub; add it to TOPS.
Print tops and the hub upright as modelled (hub: bore down; tops: socket down).
No magnets: they would upset the MT6701 under the rotor.
"""

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt


@dataclass
class Motor:
    rotor_od: float = 32.0  # measure: the rotor's outer diameter
    grip_depth: float = 5.0  # how far the hub sleeve slides down the rotor
    relief_d: float = 14.0  # hub floor stands clear of the middle of the motor top
    relief_h: float = 1.2


@dataclass
class Fit:
    press: float = 0.10  # hub bore oversize; the crush ribs grip
    rib: float = 0.35  # how far each crush rib stands into the bore
    slip: float = 0.20  # hex post clearance per side, so tops swap easily
    weight: float = 0.10  # weight pockets oversize (press-fit; a dab of glue helps)


@dataclass
class Interface:
    post_af: float = 16.0  # hex post, across flats
    post_h: float = 5.0
    wall: float = 2.4  # hub sleeve wall
    top_floor: float = 1.8  # top material between screw head and hex socket
    screw_d: float = 3.4  # M3 clearance
    head_d: float = 6.4  # M3 button head (ISO 7380) is 5.7 across...
    head_h: float = 1.8  # ...and 1.65 tall, so it hides under a shallow dimple
    nut_af: float = 5.8  # M3 nut 5.5 + room
    nut_h: float = 2.6
    nut_cover: float = 1.0  # hub material between the nut and the post


MOTOR, FIT, IFACE = Motor(), Fit(), Interface()
PLA_G_PER_MM3 = 1.24e-3  # solid PLA; print the weighted tops with 4+ walls, high infill


def hex_prism(af: float, h: float, z: float = 0) -> cq.Workplane:
    return cq.Workplane().workplane(offset=z).polygon(6, af / math.cos(math.pi / 6)).extrude(h)


def cyl(d: float, h: float, z: float = 0, x: float = 0, y: float = 0) -> cq.Workplane:
    return cq.Workplane().workplane(offset=z).center(x, y).circle(d / 2).extrude(h)


def ring(n: int, radius: float, make, phase: float = 0) -> cq.Workplane:
    """n copies of make(x, y) spaced evenly around a circle."""
    out = None
    for i in range(n):
        a = phase + 2 * math.pi * i / n
        part = make(radius * math.cos(a), radius * math.sin(a))
        out = part if out is None else out.union(part)
    return out


# ---------------------------------------------------------------- hub


def hub_floor() -> float:
    return MOTOR.relief_h + IFACE.nut_h + IFACE.nut_cover


def hub() -> cq.Workplane:
    bore = MOTOR.rotor_od + FIT.press
    outer = bore + 2 * IFACE.wall
    floor = hub_floor()
    grip = MOTOR.grip_depth

    body = cyl(outer, grip + floor).edges(">Z").chamfer(0.6)
    body = body.cut(cyl(bore, grip))
    # lead-in so the sleeve starts straight onto the rotor
    body = body.cut(cq.Workplane().add(cq.Solid.makeCone(bore / 2 + 0.6, bore / 2, 0.6)))
    # crush ribs: thin vertical ridges that deform as it presses on
    ribs = ring(8, bore / 2 + 0.5 - FIT.rib, lambda x, y: cyl(1.0, grip - 0.6, 0.6, x, y))
    body = body.union(ribs)

    body = body.cut(cyl(MOTOR.relief_d, MOTOR.relief_h, grip))
    body = body.cut(hex_prism(IFACE.nut_af, IFACE.nut_h, grip + MOTOR.relief_h))

    post = hex_prism(IFACE.post_af, IFACE.post_h, grip + floor).edges(">Z").chamfer(0.6)
    body = body.union(post)
    return body.cut(cyl(IFACE.screw_d, grip + floor + IFACE.post_h + 1))


# ---------------------------------------------------------------- tops: shared bits


def socket(top: cq.Workplane, height: float, dish: float = 0) -> cq.Workplane:
    """Hex socket for the hub's post, screw hole and head counterbore.
    dish: depth of the thumb dimple, which the screw head must stay below."""
    depth = IFACE.post_h + 0.3
    room = height - dish - (depth + IFACE.top_floor + IFACE.head_h)
    if room < 0:
        raise ValueError(f"top is {-room:.1f} mm too thin at the middle to hide the screw head")
    top = top.cut(hex_prism(IFACE.post_af + 2 * FIT.slip, depth))
    top = top.cut(cyl(IFACE.screw_d, height + 1))
    return top.cut(cyl(IFACE.head_d, height, depth + IFACE.top_floor))


def dimple(top: cq.Workplane, height: float, d: float, depth: float) -> cq.Workplane:
    """Shallow spherical dish in the top face for a thumb."""
    r = (d * d / 4 + depth * depth) / (2 * depth)
    return top.cut(cq.Workplane().sphere(r).translate((0, 0, height + r - depth)))


def flutes(top: cq.Workplane, d: float, height: float, n: int, groove: float) -> cq.Workplane:
    """Grip: n rounded grooves down the rim."""
    cuts = ring(n, d / 2 + groove * 0.15, lambda x, y: cyl(groove, height + 2, -1, x, y))
    return top.cut(cuts)


# ---------------------------------------------------------------- tops
# Each returns (solid, extra weights as [(grams, radius mm), ...]) for the summary.


def dial():
    """Light, knurled dial with a thumb dimple: best for crisp clicks."""
    d, h = 40.0, 14.0
    top = cyl(d, h).edges(">Z").fillet(2.0).edges("<Z").chamfer(0.6)
    top = flutes(top, d, h, 30, 2.4)
    top = dimple(top, h, 26, 1.8)
    return socket(top, h, 1.8), []


# M6 nut: 10 mm across flats, 5 mm thick, about 2.4 g. Set to your nuts.
NUT_AF, NUT_H, NUT_G = 10.0, 5.0, 2.4


def flywheel():
    """Heavy-rimmed disc: nuts pressed into the rim, so flicks coast longer."""
    d, h, n = 62.0, 12.0, 8
    ring_r = d / 2 - NUT_AF / 2 / math.cos(math.pi / 6) - 2.4
    top = cyl(d, h).edges(">Z").fillet(2.0).edges("<Z").chamfer(0.6)
    top = flutes(top, d, h, 48, 2.4)
    top = dimple(top, h, 30, 2.0)
    # hollow out between the socket and the nuts, to keep the mass at the rim
    inner = IFACE.post_af / math.cos(math.pi / 6) / 2 + 2.4
    outer = ring_r - NUT_AF / 2 / math.cos(math.pi / 6) - 2.0
    if outer - inner > 2:
        top = top.cut(cq.Workplane().circle(outer).circle(inner).extrude(h - 2.0 - 2.4))
    pockets = ring(
        n, ring_r,
        lambda x, y: hex_prism(NUT_AF + FIT.weight, NUT_H + 0.2).rotate((0, 0, 0), (0, 0, 1),
                                                                       math.degrees(math.atan2(y, x))).translate((x, y, 0)),
    )
    top = top.cut(pockets)
    return socket(top, h, 2.0), [(NUT_G, ring_r)] * n


# 608 skateboard bearing, the classic spinner weight: 22 x 7 mm, about 12 g.
BEARING_D, BEARING_H, BEARING_G = 22.0, 7.0, 12.0


def spinner():
    """Three-lobe fidget spinner with a 608 bearing in each lobe as a weight."""
    arms, reach, h = 3, 30.0, 8.0
    center_h = 11.0  # the middle stands proud, deep enough to hide the screw
    lobe = BEARING_D + 2 * 3.0
    body = cyl(30, h).union(ring(arms, reach, lambda x, y: cyl(lobe, h, 0, x, y)))
    for i in range(arms):
        a = 360 * i / arms
        arm = cq.Workplane().center(reach / 2, 0).rect(reach, 14).extrude(h).rotate((0, 0, 0), (0, 0, 1), a)
        body = body.union(arm)
    try:
        body = body.edges("|Z").fillet(3.0)
    except Exception:
        pass  # cosmetic; skip if the kernel can't round this outline
    try:
        body = body.edges(">Z or <Z").chamfer(0.6)
    except Exception:
        pass
    body = body.cut(ring(arms, reach, lambda x, y: cyl(BEARING_D + FIT.weight, h + 1, -0.5, x, y)))
    boss = cyl(24, center_h - h + 0.01, h - 0.01).edges(">Z").fillet(1.5)
    body = dimple(body.union(boss), center_h, 18, 1.2)
    return socket(body, center_h, 1.2), [(BEARING_G, reach)] * arms


TOPS = {"dial": dial, "flywheel": flywheel, "spinner": spinner}


# ---------------------------------------------------------------- build


def mass_and_inertia(solid: cq.Workplane, weights) -> tuple[float, float]:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.val().wrapped, props)
    mass = props.Mass() * PLA_G_PER_MM3
    inertia = props.MomentOfInertia(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))) * PLA_G_PER_MM3
    mass += sum(g for g, _ in weights)
    inertia += sum(g * r * r for g, r in weights)
    return mass, inertia / 100  # g, g*cm^2


def screw_length() -> str:
    """Shortest standard M3 that grips the nut without poking out below it.
    The top sits on the hub's shoulder; the head seats top_floor above the socket."""
    to_nut = IFACE.top_floor + IFACE.post_h + 0.3 + IFACE.nut_cover
    for length in (6, 8, 10, 12, 14, 16, 20):
        if to_nut + 1.8 <= length <= to_nut + IFACE.nut_h:
            return f"M3x{length} button head"
    return f"M3 button head, {to_nut + 1.8:.1f}-{to_nut + IFACE.nut_h:.1f} mm long (cut one down)"


def export(name: str, solid: cq.Workplane, out: Path) -> None:
    cq.exporters.export(solid, str(out / f"{name}.step"))
    cq.exporters.export(solid, str(out / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)


def main(names: list[str]) -> None:
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    unknown = set(names) - {"hub", *TOPS}
    if unknown:
        sys.exit(f"unknown part(s): {', '.join(sorted(unknown))}; have hub, {', '.join(TOPS)}")
    names = names or ["hub", *TOPS]

    if "hub" in names:
        export("hub", hub(), out)
        print(f"hub       bore {MOTOR.rotor_od + FIT.press:.2f} mm, sleeve {MOTOR.grip_depth} mm deep")
    for name in names:
        if name == "hub":
            continue
        solid, weights = TOPS[name]()
        export(name, solid, out)
        bb = solid.val().BoundingBox()
        mass, inertia = mass_and_inertia(solid, weights)
        print(f"{name:9} {bb.xlen:.0f} mm across, {mass:5.1f} g, {inertia:6.1f} g*cm^2 spin inertia, "
              f"{bb.zlen:.0f} mm tall")
    print(f"screw     {screw_length()}, with an M3 nut in the hub's trap")
    print(f"wrote {out}/")


if __name__ == "__main__":
    main(sys.argv[1:])

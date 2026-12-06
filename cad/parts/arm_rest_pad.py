"""The stowed arm's rest pad (spec "The rest" of the 2026-12-04 arm stow fold design; rulings SR1, SR2, S2-2): TPU,
bonded to P.ARM_REST_LINK's (the upper arm's) two cheeks, where the folding forearm's wrist-servo holder lands. Built
in that link's frame, mm, so its mesh pose is the identity (cad.so101.rest_meshes).

One part of two solids (pads()), one per cheek, the low cheek's (-z, along the elbow axis) first. Each is:
- a block whose outer face is the rectangle P.ARM_REST_PAD_SIZE[k] (along, across), centred P.ARM_REST_PAD_T out along
  P.ARM_REST_PAD_NORMAL from P.ARM_REST_PAD_AT[k], a point of its cheek's flat face, and that reaches SINK past it
  into the cheek;
- less the link's official solids (official_solids: its STEPs), so its back is the cheek's own surface (SR1). It is
  bonded there (P.ARM_REST_PAD_BOND), not clipped, and no official part is cut.

The two AT points differ only along the elbow axis, which lies in the outer faces (square to the normal), so the two
outer faces lie in one plane and the forearm, closing about that axis, meets a line across both. The pads' axes
(axes()): across is the elbow axis, ARM_REST_LINK's z (ACROSS; cad.arm_rest.elbow_axis measures it); along is across
x normal. build() reads params only: the seat with the pad is measured from it (cad.arm_rest.fold_contact).

Print pose: both outer faces down on the bed, the backs (the cheeks' surface) up: every face is a side square to the
bed or faces up, so no supports.
"""
from __future__ import annotations

import functools

import numpy as np
from build123d import Align, Box, Location, Part, Plane, Shape, Vector

from cad import params as P
from cad.part import BuiltPart

NAME = "arm_rest_pad"
SINK = 1.0                # mm: each block reaches this far past its cheek's flat face into the cheek before the cheek
                          # is cut out of it, so its back takes the cheek's surface there (the flat, and the rounds at
                          # the cheek's edges where they lie within this of the flat's plane)
ACROSS = (0.0, 0.0, 1.0)  # the pads' across axis: the elbow's axis, ARM_REST_LINK's z (cad.arm_rest.elbow_axis;
                          # test_pad_normal_is_params)


def axes() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The pads' unit axes in ARM_REST_LINK's frame: (along, across, normal). Normal is P.ARM_REST_PAD_NORMAL (out of
    the outer faces), across ACROSS (the elbow axis), along across x normal: a right-handed frame."""
    normal = np.asarray(P.ARM_REST_PAD_NORMAL, dtype=float)
    normal = normal / np.linalg.norm(normal)
    across = np.asarray(ACROSS, dtype=float)
    return np.cross(across, normal), across, normal


@functools.cache
def official_solids() -> list[tuple[str, Shape]]:
    """ARM_REST_LINK's official solids (its STEPs, cad.arm._placed over the XML's link: the pad left out), by label,
    in the link's frame. FileNotFoundError naming the fetch without the official STEPs."""
    from cad import arm, so101
    arm._need_official_steps()
    link = next(l for l in so101.official_links() if l.name == P.ARM_REST_LINK)
    return arm._placed(link)


def outer_centres() -> list[Vector]:
    """Each pad's outer face's centre, ARM_REST_LINK's frame: its AT point P.ARM_REST_PAD_T out along the normal."""
    _, _, normal = axes()
    return [Vector(*(np.asarray(at, dtype=float) + P.ARM_REST_PAD_T * normal)) for at in P.ARM_REST_PAD_AT]


@functools.cache
def build() -> BuiltPart:
    along, across, normal = axes()
    solids = []
    for centre, (length, width) in zip(outer_centres(), P.ARM_REST_PAD_SIZE):
        plane = Plane(origin=centre, x_dir=tuple(along), z_dir=tuple(normal))      # its y is across
        block = Box(length, width, P.ARM_REST_PAD_T + SINK, align=(Align.CENTER, Align.CENTER, Align.MAX))
        pad = Part(block.moved(Location(plane)).wrapped)
        for _, s in official_solids():
            pad -= s
        solids.append(pad)
    solid = Part((solids[0] + solids[1]).wrapped)
    if len(solid.solids()) != len(P.ARM_REST_PAD_AT):
        raise ValueError(f"the rest pad is {len(solid.solids())} solids, not one per cheek")

    # print pose: the outer faces down (the normal turned to -z)
    turn = Location(Plane(origin=(0, 0, 0), x_dir=tuple(along), z_dir=tuple(-normal))).inverse()
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    low, high = outer_centres()
    return BuiltPart(
        name=NAME, solid=solid, material="TPU", print_class="foot", print_location=print_location,
        datums={"outer_low": low, "outer_high": high}, screws=[], nuts=0, nut_pockets=[],
    )


def pads() -> list[Shape]:
    """build()'s two solids, the low cheek's (-z along ACROSS) first: P.ARM_REST_PAD_SIZE's and _AT's order."""
    return sorted(build().solid.solids(), key=lambda s: float(np.dot(tuple(s.center()), ACROSS)))

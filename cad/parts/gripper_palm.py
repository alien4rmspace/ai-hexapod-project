"""The palm of the twin-jaw gripper (the 2026-12-03 twin-jaw design, spec G3, G4): the stock gripper body
(Wrist_Roll_Follower_SO101.step, the follower), its finger cut away, cut for the gears and for jaw B's swing, carrying
jaw B's pin. Built in the follower's mesh frame (twin_jaw.palm_location places it on the gripper link); its pieces are
made in the gripper frame (cad.twin_jaw), mm.

The solid:
- the follower from P.TWIN_PALM_CUT_Z up: its wrist-horn seat and the servo's pocket as they are (spec G3);
- less the gear band (R1): a disc of the gears' tip radius and SERVO_CLEAR about each hinge, from past the housing's
  -y outline to the inner washer's face (twin_jaw.pin_stack);
- less jaw B's swing room (twin_jaw.swing_room) below the servo's top and in the band slab, so the wrist seat (the
  follower above the servo's top, gripper z -11.0, outside the band) stays whole. Jaw B's carrier comes within
  SERVO_CLEAR of the seat's -x edge from gripper 94.7 deg and meets it at 96.6, short of P.TWIN_TRAVEL_DEG's 100
  (spec G5: the palm may end the range). The room takes the end wall's -x part outside 14.5 of the pin, and a 0.28 mm
  sliver of the floor's underside under the servo's -x end, as the jaws close;
- plus jaw B's pin bosses (R9): the outer one (P.TWIN_BOSS_T, under the bolt's head), a plate outside the band that
  runs from the boss to the cusp where the two discs leave the follower's top plate standing, and a neck in that
  cusp, through the band, back to the follower; the inner one (P.TWIN_PIN_BOSS_R round the pin) out of the follower's
  -x end wall, to twin_jaw.pin_inner_y;
- less the pin's M3_CLEAR hole, through both bosses to past the bolt's tip, and the nyloc's side-loaded slot
  (M3_NYLOC_H + FIT_SLIP thick, cad.fasteners.NutSlot) between the inner boss's two M3_NUT_WALL walls, its channel out
  through the follower's -x end face;
- plus the camera bracket's two bosses on the +y face (camera_bosses; the camera plan's C4, spec C2, C5, [M6]): at
  P.CAMERA_BOSSES, P.CAMERA_BOSS_H tall, each an M3 nut in a side-loaded slot (cad.fasteners.NutSlot,
  M3_NUT_DEPTH) M3_NUT_WALL under its top, the channel opening outward along x, and a blind M3_CLEAR hole for
  the bracket's screw (camera_boss_screw). They stand ARM_STOW_CLEAR off the wrist's roll and both jaws (ruling
  P3).

It prints the way it sits on the arm, standing on its cut (P.TWIN_PALM_CUT_Z): the largest face it can stand on (298
mm^2; the -x end face, cut back by jaw B's room, is 243, the top's horn ring 63), with supports under the servo
pocket's roof as the stock body, and under the camera bosses. One M3 bolt (twin_jaw.pin_bolt_length), its nyloc nut
and two washers; the camera bosses' two M3 nuts (their screws are the bracket's, cad.parts.wrist_cam_bracket). Not in
cad.parts.PART_COUNTS (plan D1: it is built from the fetched STEP).
"""
from __future__ import annotations

import copy
import functools
import math

import numpy as np
from build123d import Axis, Location, Part, Plane, Polyline, extrude, make_face

from cad import params as P
from cad import twin_jaw
from cad.fasteners import NutSlot, nut_slot, screw_length
from cad.part import BuiltPart

NAME = "gripper_palm"
FAR = 200.0                # mm: past anything of the palm, for the cuts' boxes
OVER = 1.0                 # mm: a cut runs this far past the faces it opens through (no coplanar cut)
BOSS_POINTS = 72           # the outer boss plate's outline takes the boss's circle as this many points
CAMERA_STEM_X = (-6.2, 8.5)  # mm, gripper x: the camera bosses' stem, from the +y face out to their heads: from the
                           # heads' -x end (0.6 mm off the face's counterbore at x -6.8, over the servo's case screw)
                           # to 4.34 mm off jaw A at its nearest (to x 9.5 it would be 3.55)
CAMERA_STEM_TOP = -8.6     # mm, gripper z: the stem's top, under the wrist's lowest sweep at the face (the heads, out
                           # past y 28, rise higher: the wrist's sweep is higher there)
CAMERA_HEAD_PAD = 0.05     # mm: each camera boss's head stands this far outside its nut's walls (M3_NUT_WALL round
                           # the slot: cad.fasteners.nut_wall_violations' grown hex)


def camera_boss_screw() -> int:
    """The camera bracket's two boss screws' length (M3): through the bracket's foot (P.CAMERA_BRACKET_T) and the
    boss's top wall (M3_NUT_WALL) into its nut (cad.fasteners.screw_length)."""
    return screw_length(P.CAMERA_BRACKET_T + P.M3_NUT_WALL)


def _camera_layout() -> tuple[float, float, float, float]:
    """The camera bosses' heights along y (gripper frame): (the slot's face toward the screw's tip, the head's base,
    the head's top, the screw's hole's floor). The slot (M3_NUT_DEPTH) lies M3_NUT_WALL under the top, the head
    M3_NUT_WALL past it either way; the hole runs M3_PROTRUDE past the screw's tip."""
    top = P.CAMERA_BOSSES[0][1] + P.CAMERA_BOSS_H
    slot = top - P.M3_NUT_WALL - P.M3_NUT_DEPTH
    floor = top + P.CAMERA_BRACKET_T - camera_boss_screw() - P.M3_PROTRUDE
    return slot, slot - P.M3_NUT_WALL, top, floor


def camera_slots() -> list[NutSlot]:
    """The camera bosses' nut slots in the gripper frame, P.CAMERA_BOSSES' order: each M3_NUT_DEPTH thick, its face
    toward the screw's tip M3_NUT_WALL + M3_NUT_DEPTH under the boss's top, +z toward the head (+y), the channel along
    x away from the other boss, out through the head's end."""
    slot = _camera_layout()[0]
    mid = sum(x for x, _, _ in P.CAMERA_BOSSES) / len(P.CAMERA_BOSSES)
    return [NutSlot(Plane(origin=(x, slot, z), x_dir=(math.copysign(1.0, x - mid), 0, 0), z_dir=(0, 1, 0)),
                    depth=P.M3_NUT_DEPTH) for x, _, z in P.CAMERA_BOSSES]


def camera_bosses():
    """The camera bracket's two bosses in the gripper frame (spec C2, C5, [M6]; the camera plan's C4), mm, cut for
    their nuts and screws. The two share P.CAMERA_BOSSES' y (the +y face) and z:
    - one head across both, from M3_NUT_WALL under each slot to the bosses' top (that y + P.CAMERA_BOSS_H),
      CAMERA_HEAD_PAD outside each nut's walls (cad.fasteners.nut_wall_violations' grown hex: its corners along x, its
      flats along z);
    - a stem from inside the +y face (OVER) out to the head, over CAMERA_STEM_X, from the head's foot up to
      CAMERA_STEM_TOP;
    - less each nut's slot (camera_slots, its channel out through the head's end) and each screw's blind M3_CLEAR hole
      from past the top down to M3_PROTRUDE past the screw's tip."""
    slot, base, top, floor = _camera_layout()
    (x0, y0, z0), (x1, _, _) = P.CAMERA_BOSSES
    flats = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / 2 + CAMERA_HEAD_PAD     # the walled nut's half across-flats (z)
    corner = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / math.sqrt(3) + CAMERA_HEAD_PAD    # ... and to its corners (x)
    head = twin_jaw.box(min(x0, x1) - corner, max(x0, x1) + corner, base, top, z0 - flats, z0 + flats)
    stem = twin_jaw.box(*CAMERA_STEM_X, y0 - OVER, base, z0 - flats, CAMERA_STEM_TOP)
    cuts = [nut_slot(corner + OVER, s.depth).moved(s) for s in camera_slots()]
    cuts += [twin_jaw.along_y(P.M3_CLEAR / 2, x, z, floor, top + OVER) for x, _, z in P.CAMERA_BOSSES]
    return (head + stem) - twin_jaw._union(cuts)


def _gripper_frame_slot() -> NutSlot:
    """The nyloc's slot in the gripper frame: its face toward the bolt's tip one M3_NUT_WALL inside the inner boss's
    far end (pin_inner_y), +z toward the bolt's head (-y), the nut bearing on the face M3_NYLOC_H + FIT_SLIP nearer
    the head; its channel along -x, out through the follower's -x end."""
    (x, _, z), _ = twin_jaw.pin_axis()
    face = twin_jaw.pin_inner_y() - P.M3_NUT_WALL
    return NutSlot(Plane(origin=(x, face, z), x_dir=(-1, 0, 0), z_dir=(0, -1, 0)), depth=P.M3_NYLOC_H + P.FIT_SLIP)


def _palm_frame(loc: NutSlot) -> NutSlot:
    """A slot in the gripper frame, moved into the palm's frame (the follower's mesh frame)."""
    return NutSlot(twin_jaw.palm_location().inverse() * loc, depth=loc.depth)


def nyloc_slot() -> NutSlot:
    """The nyloc's slot (_gripper_frame_slot) in the palm's frame, the follower's mesh frame."""
    return _palm_frame(_gripper_frame_slot())


def _outer_plate(xb: float, zh: float, corners: list[tuple[float, float]], y0: float, y1: float):
    """The outer boss's plate from y0 to y1: the convex hull, in x and z, of the boss's circle (P.TWIN_PIN_BOSS_R about
    the pin at (xb, zh)) and the corners given."""
    from scipy.spatial import ConvexHull
    t = np.linspace(0.0, 2 * math.pi, BOSS_POINTS, endpoint=False)
    pts = np.vstack([np.c_[xb + P.TWIN_PIN_BOSS_R * np.cos(t), zh + P.TWIN_PIN_BOSS_R * np.sin(t)], corners])
    hull = pts[ConvexHull(pts).vertices]
    # sketched with (x, z) as its (X, Y), extruded up Z, then turned so its X, Y, Z run along x, z and -y
    face = make_face(Polyline(*[(float(x), float(z)) for x, z in hull], close=True))
    slab = extrude(face, amount=y1 - y0, dir=(0, 0, 1))
    return slab.moved(Location((0, y1, 0), (90, 0, 0)))


@functools.cache
def build() -> BuiltPart:
    from cad import arm
    follower = twin_jaw.stock_solid(twin_jaw.FOLLOWER)
    servo_top = twin_jaw.stock_solid(twin_jaw.SERVO).bounding_box().max.Z
    stack = twin_jaw.pin_stack()
    (xb, _, zh), _ = twin_jaw.pin_axis()
    xa = twin_jaw.hinge_a()[0]
    fb = follower.bounding_box()
    y_out, y_in = stack["outer_boss"][0], stack["inner_washer"][1]      # -27.8, -17.6
    slab_top = P.TWIN_GEAR_Y + P.M3_WASHER_T + P.TWIN_AXIAL_PLAY       # -17.4: the band slab's top

    # the gear band: discs of the tip radius and SERVO_CLEAR about both hinges
    r = twin_jaw.gear_radii()["ra"] + P.SERVO_CLEAR
    discs = (twin_jaw.along_y(r, xa, zh, fb.min.Y - OVER, y_in)
             + twin_jaw.along_y(r, xb, zh, fb.min.Y - OVER, y_in))
    # jaw B's swing room, but for the wrist seat (above the servo's top, outside the band slab)
    room = twin_jaw.swing_room(twin_jaw.JAWS[1]).moved(twin_jaw.location(twin_jaw.mesh_frames(0.0)[twin_jaw.JAWS[1]]))
    room = room - twin_jaw.box(-FAR, FAR, slab_top, FAR, servo_top, FAR)

    # the cusp the discs leave between them, up to the follower's top in the band slab: the neck, from the outer
    # boss's outer face to the inner washer's face, joins the outer boss's plate to the follower
    top = (follower & twin_jaw.box(-FAR, FAR, y_out, y_in, -FAR, FAR)).bounding_box().max.Z
    half = math.sqrt(r * r - (top - zh) ** 2)
    x_left, x_right = xb + half, xa - half                             # where each disc meets the top
    z_cross = zh + math.sqrt(r * r - (twin_jaw.mirror_x() - xb) ** 2)  # where the discs cross, on the mirror plane
    neck = twin_jaw.box(xb, xa, y_out, y_in, zh, top) - discs
    plate = _outer_plate(xb, zh, [(x_left, top), (x_right, top), (twin_jaw.mirror_x(), z_cross)],
                         y_out, stack["outer_boss"][1])
    inner = twin_jaw.along_y(P.TWIN_PIN_BOSS_R, xb, zh, stack["inner_boss"][0], stack["inner_boss"][1])

    # the pin's hole (past the bolt's tip) and the nyloc's slot (its channel out past the -x end)
    tip = twin_jaw.pin_shank().bounding_box().max.Y
    hole = twin_jaw.along_y(P.M3_CLEAR / 2, xb, zh, y_out - OVER, tip + OVER)
    slot = _gripper_frame_slot()
    channel = xb - fb.min.X + OVER
    below = twin_jaw.box(-FAR, FAR, -FAR, FAR, -FAR, P.TWIN_PALM_CUT_Z)

    # made in the follower's own frame, from a deep copy of its STEP solid (build123d's booleans change their
    # arguments in place: the cached solid stays as read)
    inv = twin_jaw.palm_location().inverse()
    palm = copy.deepcopy(arm.step_solid(twin_jaw.FOLLOWER)) - (below + discs).moved(inv)
    palm = palm + (neck + plate + inner + camera_bosses()).moved(inv)
    palm = palm - (room + hole + nut_slot(channel, slot.depth).moved(slot)).moved(inv)
    solid = Part(palm.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                   # the cut (mesh +z, gripper -z) down, as it sits
    bb = solid.moved(turn).bounding_box()
    point, direction = twin_jaw.pin_axis()
    at = (inv * Location(tuple(point))).position
    ahead = (inv * Location(tuple(point + direction))).position - at
    return BuiltPart(
        name=NAME, solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"pin": Axis(at, ahead)},
        screws=[twin_jaw.pin_bolt_length()], nuts=1 + len(P.CAMERA_BOSSES),
        nut_pockets=[nyloc_slot(), *(_palm_frame(s) for s in camera_slots())])

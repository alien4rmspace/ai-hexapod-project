"""cad.arm_screen, the stow screen's vectorised kernel (spec D5): its forward kinematics and statics pinned to
hexapod.arm on random poses within the joint ranges (a fixed seed), its boxes to ARM_COLLISION, and its
separating-axis gap and test and self pairs on cases worked by hand. No STEP needed."""
import itertools
import math

import numpy as np
import pytest

from cad import arm_screen, so101
from cad import params as P
from hexapod import arm as harm

SEED = 20261202


def _poses(n: int = 200) -> np.ndarray:
    """n poses (rad) drawn evenly within hexapod.arm.joint_limits(), the gripper's too."""
    lim = harm.joint_limits()
    return lim[:, 0] + np.random.default_rng(SEED).random((n, len(harm.ARM_JOINTS))) * (lim[:, 1] - lim[:, 0])


def test_fk_is_hexapod_arms():
    q = _poses()
    frames = arm_screen.link_transforms_many(q)
    for k, row in enumerate(q):
        for link, t in harm.link_transforms(row).items():
            assert np.abs(frames[link][k] - t).max() <= 1e-9, (link, row)


def test_statics_are_hexapod_arms():
    q = _poses()
    tau = arm_screen.holding_torques_many(arm_screen.link_transforms_many(q))
    for k, row in enumerate(q):
        assert np.abs(tau[k] - harm.holding_torques(row)).max() <= 1e-9, row


def test_com_z_is_the_links():
    """The turning links' CoM height: their inertials (so101.links) where hexapod.arm puts them."""
    q = _poses(20)
    z = arm_screen.com_z_many(arm_screen.link_transforms_many(q))
    links = [l for l, _, j, _ in harm._chain() if j is not None]
    for k, row in enumerate(q):
        f = harm.link_transforms(row)
        want = sum(l.inertial.mass * (f[l.name][:3, :3] @ np.array(l.inertial.com) + f[l.name][:3, 3])[2]
                   for l in links) / sum(l.inertial.mass for l in links)
        assert z[k] == pytest.approx(want, abs=1e-12)


def test_boxes_are_arm_collision_placed():
    """Every ARM_COLLISION box, its corners where its link's frame (hexapod.arm, mm) puts them."""
    boxes = arm_screen.collision_boxes()
    assert [(link, tuple(c), tuple(h)) for link, c, h, _ in boxes] == [
        (link, tuple(c), tuple(h)) for link, prims in P.ARM_COLLISION.items() for _, h, c, _ in prims]
    q = _poses(5)
    c, ax, corners = arm_screen.placed_boxes(arm_screen.link_transforms_many(q))
    for k, row in enumerate(q):
        f = harm.link_transforms(row)
        for b, (link, centre, half, rot) in enumerate(boxes):
            r, p = f[link][:3, :3], f[link][:3, 3] * 1000
            assert c[k, b] == pytest.approx(r @ centre + p, abs=1e-9)
            assert ax[k, b] == pytest.approx(r @ rot, abs=1e-12)
            want = np.array([r @ (rot @ (s * half) + centre) + p for s in arm_screen.CORNER_SIGNS])
            assert np.abs(corners[k, b] - want).max() <= 1e-9


def test_turned_box_placed_like_the_sim(monkeypatch):
    """A box with a turned quaternion (10 deg about y) is accepted, and its 8 placed corners are the sim's: the link's
    frame times (the box's centre + its quaternion's rotation of each corner), by the quaternion's own formula."""
    turn = math.radians(10.0)
    quat = (math.cos(turn / 2), 0.0, math.sin(turn / 2), 0.0)      # (w, x, y, z): 10 deg about y
    prim = ("box", (7.0, 11.0, 3.0), (5.0, -2.0, 9.0), quat)
    link = next(iter(P.ARM_COLLISION))
    monkeypatch.setattr(P, "ARM_COLLISION", {**P.ARM_COLLISION, link: (prim,)})
    arm_screen.collision_boxes.cache_clear()
    try:
        q = _poses(1)
        frames = arm_screen.link_transforms_many(q)
        corners = arm_screen.placed_boxes(frames)[2]
        b = [x[0] for x in arm_screen.collision_boxes()].index(link)
        w, x, y, z = quat
        f = frames[link][0]
        for k, s in enumerate(arm_screen.CORNER_SIGNS):
            v = s * np.array(prim[1])
            t = 2 * np.cross((x, y, z), v)                      # v + w t + u x t: the quaternion's rotation of v
            turned = v + w * t + np.cross((x, y, z), t)
            want = f[:3, :3] @ (np.array(prim[2]) + turned) + f[:3, 3] * 1000
            assert corners[0, b, k] == pytest.approx(want, abs=1e-9)
    finally:
        monkeypatch.undo()
        arm_screen.collision_boxes.cache_clear()


def test_obb_apart_by_hand():
    """Two unit cubes (half size 0.5), 3 apart centre to centre along x: a 2 mm gap. Apart with a margin under 2, not
    over it; the second turned 45 deg about z reaches 0.5 sqrt(2) along x, so its gap is 2.5 - 0.5 sqrt(2)."""
    eye, half = np.eye(3), np.full(3, 0.5)
    a, b = np.zeros(3), np.array([3.0, 0.0, 0.0])
    assert arm_screen.obb_apart(a, eye, half, b, eye, half, 1.99)
    assert not arm_screen.obb_apart(a, eye, half, b, eye, half, 2.01)
    c, s = math.cos(math.pi / 4), math.sin(math.pi / 4)
    turned = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    gap = 2.5 - 0.5 * math.sqrt(2)
    assert arm_screen.obb_apart(a, eye, half, b, turned, half, gap - 1e-6)
    assert not arm_screen.obb_apart(a, eye, half, b, turned, half, gap + 1e-6)
    assert not arm_screen.obb_apart(a, eye, half, a + 0.2, turned, half, 0.0)        # overlapping


def test_obb_gap_is_the_separating_gap():
    """obb_gap (cad.arm.unfold_path_clears' box distance): two unit cubes (half size 1) 5 apart along x are 5 apart,
    two 0.5 into each other -0.5, and the 45 deg turned cube of test_obb_apart_by_hand 2.5 - 0.5 sqrt(2) from its
    neighbour. Over random boxes it is a lower bound on their distance: no two points sampled in the boxes (their
    corners and 200 inside each) lie nearer than it. obb_apart holds them apart exactly where it is over the margin."""
    eye = np.eye(3)
    for x, want in ((7.0, 5.0), (1.5, -0.5)):
        assert arm_screen.obb_gap(np.zeros(3), eye, np.ones(3), np.array([x, 0.0, 0.0]), eye, np.ones(3)) == \
            pytest.approx(want)
    c, s = math.cos(math.pi / 4), math.sin(math.pi / 4)
    turned = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    half = np.full(3, 0.5)
    assert arm_screen.obb_gap(np.zeros(3), eye, half, np.array([3.0, 0.0, 0.0]), turned, half) == \
        pytest.approx(2.5 - 0.5 * math.sqrt(2))
    rng = np.random.default_rng(SEED)
    n = 500
    ra, rb = (np.linalg.qr(rng.normal(size=(n, 3, 3)))[0] for _ in range(2))
    ca, cb = rng.uniform(-20, 20, (n, 3)), rng.uniform(-20, 20, (n, 3))
    ha, hb = rng.uniform(1, 10, (n, 3)), rng.uniform(1, 10, (n, 3))
    gap = arm_screen.obb_gap(ca, ra, ha, cb, rb, hb)
    assert (gap > 0).any() and (gap < 0).any()
    signs = np.vstack([arm_screen.CORNER_SIGNS, rng.uniform(-1, 1, (200, 3))])
    for k in np.flatnonzero(gap > 0):
        pa, pb = ca[k] + (signs * ha[k]) @ ra[k].T, cb[k] + (signs * hb[k]) @ rb[k].T
        assert np.linalg.norm(pa[:, None] - pb[None], axis=-1).min() >= gap[k] - 1e-9, k
    for margin in (0.0, 2.0, 5.0):
        assert np.array_equal(arm_screen.obb_apart(ca, ra, ha, cb, rb, hb, margin), gap > margin), margin


def test_self_pairs_skip_links_that_share_a_joint():
    """The self pairs are every pair of boxes on two links that share no joint (neither is the other's parent, nor
    are they the twin jaws, which the gripper joint turns both of) and aren't the wrist with a jaw link (ruling S32: the
    sim's excludes, test_self_pairs_are_the_sims), each once."""
    links = [b[0] for b in arm_screen.collision_boxes()]
    parent = {l.name: l.parent for l, *_ in harm._chain()}
    twins = {"moving_jaw_so101_v1", "jaw_b"}
    wrist_jaws = ({"wrist", "moving_jaw_so101_v1"}, {"wrist", "jaw_b"})
    pi, pj = arm_screen.self_pairs()
    got = {(int(i), int(j)) for i, j in zip(pi, pj)}
    want = {(i, j) for i in range(len(links)) for j in range(i + 1, len(links))
            if links[i] != links[j] and parent[links[i]] != links[j] and parent[links[j]] != links[i]
            and {links[i], links[j]} != twins and {links[i], links[j]} not in wrist_jaws}
    assert got == want and len(got) == len(pi)
    named = {(links[i], links[j]) for i, j in got}
    assert ("upper_arm", "wrist") in named and ("upper_arm", "jaw_b") in named
    assert not any({links[i], links[j]} in ({"upper_arm", "lower_arm"}, twins, *wrist_jaws) for i, j in got)


def test_self_pairs_are_the_sims():
    """Ruling S32: the screen counts exactly the arm's own pairs the sim counts. Every arm-arm exclude the sim's model
    adds beyond hexapod.arm.adjacent's (the wrist with each jaw link: WRIST_JAW_EXCLUDES, whose meshes clear by 1 mm or
    more over the wrist roll's window, S31) is left out of self_pairs(), and every other pair of boxed links that don't
    share a joint is in it."""
    from hexapod.model_builder import load_model
    m = load_model()
    body = {f"arm_{l.name}": l.name for l in so101.links()}
    excluded = set()
    for signature in m.exclude_signature:
        a, b = (m.body(int(k)).name for k in divmod(int(signature), 1 << 16))
        if a in body and b in body:
            excluded.add(frozenset((body[a], body[b])))
    beyond = {pair for pair in excluded if not harm.adjacent(*pair)}
    assert beyond == {frozenset(("wrist", "moving_jaw_so101_v1")), frozenset(("wrist", "jaw_b"))}
    links = [b[0] for b in arm_screen.collision_boxes()]
    kept = {frozenset((links[i], links[j])) for i, j in zip(*arm_screen.self_pairs())}
    boxed = sorted(set(links))
    assert not kept & beyond
    assert kept == {frozenset((a, b)) for a, b in itertools.combinations(boxed, 2) if not harm.adjacent(a, b)} - beyond


def test_many_match_the_shared_with_a_mimic_link():
    """With jaw B's link on the arm (so101.links(), a mimic of the gripper joint), at 3 random poses: the vectorised
    FK, statics and CoM height are hexapod.arm's per pose to 1e-12, jaw B's frame, its turn at minus the gripper's angle
    and its mass among them. Its boxes pair with those of links that share no joint with it (the lower arm's), never
    with the moving jaw's (one joint turns both) or the wrist's (an exclude of the sim's, ruling S32)."""
    q = _poses(3)
    frames = arm_screen.link_transforms_many(q)
    tau, z = arm_screen.holding_torques_many(frames), arm_screen.com_z_many(frames)
    turning = [l for l in so101.links() if l.parent is not None]
    assert "jaw_b" in frames and "jaw_b" in [l.name for l in turning]
    for k, row in enumerate(q):
        f = harm.link_transforms(row)
        assert list(f) == list(frames)
        for link, t in f.items():
            assert np.abs(frames[link][k] - t).max() <= 1e-12, link
        assert np.abs(tau[k] - harm.holding_torques(row)).max() <= 1e-12, row
        want = sum(l.inertial.mass * (f[l.name][:3, :3] @ np.array(l.inertial.com) + f[l.name][:3, 3])[2]
                   for l in turning) / sum(l.inertial.mass for l in turning)
        assert z[k] == pytest.approx(want, abs=1e-12)
    links = [b[0] for b in arm_screen.collision_boxes()]
    pairs = {frozenset((links[i], links[j])) for i, j in zip(*arm_screen.self_pairs())}
    assert "jaw_b" in links and frozenset(("lower_arm", "jaw_b")) in pairs
    assert frozenset(("wrist", "jaw_b")) not in pairs
    assert frozenset(("moving_jaw_so101_v1", "jaw_b")) not in pairs and frozenset(("gripper", "jaw_b")) not in pairs


def test_axes_many_are_the_singles():
    """S4: the vectorised approach axes and camera pitches are cad.arm's approach_axis and look_pitch_deg, on 20 random
    poses."""
    from cad import arm
    q = _poses(20)
    frames = arm_screen.link_transforms_many(q)
    axes, pitches = arm_screen.approach_axes_many(frames), arm_screen.look_pitch_many(frames)
    assert axes.shape == (20, 3) and pitches.shape == (20,)
    for k, row in enumerate(np.degrees(q)):
        assert np.abs(axes[k] - arm.approach_axis(row)).max() <= 1e-9, row
        assert pitches[k] == pytest.approx(arm.look_pitch_deg(row), abs=1e-9), row


def test_rest_levers_are_rest_lever():
    """S3: the vectorised lever is cad.arm_rest.rest_lever on 20 random poses (seed 0)."""
    from cad import arm_rest
    lim = np.degrees(harm.joint_limits())
    q = lim[:, 0] + np.random.default_rng(0).random((20, len(harm.ARM_JOINTS))) * (lim[:, 1] - lim[:, 0])
    got = arm_screen.rest_levers_many(np.radians(q))
    assert got.shape == (20, 6)
    for k, row in enumerate(q):
        assert np.abs(got[k] - arm_rest.rest_lever(row)).max() <= 1e-6, row

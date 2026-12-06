import pytest

from hexapod.config import GaitParams
from hexapod.keys import HEIGHT_STEP, KEY, KeyControls
from hexapod.sim import Simulation


@pytest.fixture
def controls():
    sim = Simulation()
    return KeyControls(sim.controller)


def test_arrows_drive_and_turn(controls):
    controls.handle(KEY["UP"])
    controls.handle(KEY["UP"])
    controls.handle(KEY["LEFT"])
    vx, vy, wz = controls.controller.target_command
    assert vx == pytest.approx(0.04) and vy == 0 and wz == pytest.approx(0.1)


def test_home_end_strafe(controls):
    controls.handle(KEY["END"])
    assert controls.controller.target_command[1] == pytest.approx(-0.02)


def test_speed_is_capped(controls):
    controls.controller.params.max_stride = 1.0  # lift the stride limit to reach the key caps
    for _ in range(100):
        controls.handle(KEY["UP"])
        controls.handle(KEY["RIGHT"])
    vx, _, wz = controls.controller.target_command
    assert vx == pytest.approx(0.3) and wz == pytest.approx(-1.0)


def test_delete_stops(controls):
    controls.handle(KEY["UP"])
    controls.handle(KEY["DELETE"])
    assert controls.controller.target_command == (0, 0, 0)


def test_insert_cycles_gait(controls):
    assert controls.handle(KEY["INSERT"]) == "ripple"
    assert controls.handle(KEY["INSERT"]) == "wave"
    assert controls.handle(KEY["INSERT"]) == "tripod"


def test_page_keys_change_height(controls):
    controls.handle(KEY["PAGE_UP"])
    assert controls.height_target == pytest.approx(GaitParams().body_height + HEIGHT_STEP)
    for _ in range(50):
        controls.handle(KEY["PAGE_DOWN"])
    assert controls.height_target == pytest.approx(GaitParams().min_body_height)


def test_unknown_key_ignored(controls):
    assert controls.handle(65) is None
    assert controls.controller.target_command == (0, 0, 0)


def test_no_key_windup_past_achievable_speed(controls):
    for _ in range(15):
        controls.handle(KEY["UP"])
    top = controls.controller.target_command[0]
    assert top == pytest.approx(0.16)  # tripod: max_stride 0.08 / (duty 0.5 * cycle 1 s: its 0.5 s swing / (1 - duty))
    controls.handle(KEY["DOWN"])
    assert controls.controller.target_command[0] == pytest.approx(0.14)

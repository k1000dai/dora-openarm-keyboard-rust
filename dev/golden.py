# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generate golden values for the Rust port's tests from upstream Python.

Runs the actual upstream ``dora_openarm_keyboard.teleop`` module (which
imports neither ``dora`` nor ``pynput``) and prints the values hardcoded
into ``tests/golden.rs``.  Regenerate with::

    uv run --no-project --with numpy --with scipy python dev/golden.py

The upstream checkout is expected at ``../../upstream/dora-openarm-keyboard``
relative to this repository.
"""

import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

UPSTREAM = os.path.join(
    os.path.dirname(__file__), "..", "..", "..", "upstream", "dora-openarm-keyboard", "src"
)
sys.path.insert(0, os.path.abspath(UPSTREAM))

from dora_openarm_keyboard.teleop import (  # noqa: E402
    LEFT,
    RIGHT,
    TeleopState,
    map_grip_to_angle,
)


def show(name, values):
    array = np.asarray(values, dtype=np.float64)
    body = ", ".join(repr(float(v)) for v in array.ravel())
    print(f"{name} = [{body}]")


print("numpy", np.__version__, "scipy", __import__("scipy").__version__)

# ── rotation primitives ─────────────────────────────────────────────────────
show("euler_home_quat_xyzw", Rotation.from_euler("xyz", (0.0, -90.0, 0.0), degrees=True).as_quat())
show("euler_102030_quat_xyzw", Rotation.from_euler("xyz", (10.0, 20.0, 30.0), degrees=True).as_quat())
show("rotvec_quat_xyzw", Rotation.from_rotvec([0.01, -0.02, 0.03]).as_quat())
show("rotvec_small_quat_xyzw", Rotation.from_rotvec([1e-5, -2e-5, 3e-5]).as_quat())
composed = Rotation.from_euler("xyz", (10.0, 20.0, 30.0), degrees=True) * Rotation.from_rotvec(
    [0.05, -0.1, 0.2]
)
show("composed_quat_xyzw", composed.as_quat())
show("composed_euler_xyz_deg", composed.as_euler("xyz", degrees=True))

# ── grip mapping ────────────────────────────────────────────────────────────
show(
    "grip_angles",  # (grip, side) pairs: (0, L), (0, R), (0.25, L), (0.25, R), (1, L), (1, R)
    [
        map_grip_to_angle(0.0, LEFT),
        map_grip_to_angle(0.0, RIGHT),
        map_grip_to_angle(0.25, LEFT),
        map_grip_to_angle(0.25, RIGHT),
        map_grip_to_angle(1.0, LEFT),
        map_grip_to_angle(1.0, RIGHT),
    ],
)

# ── initial poses ───────────────────────────────────────────────────────────
state = TeleopState()
show("initial_pose_right", state.pose(RIGHT))
show("initial_pose_left", state.pose(LEFT))
print("describe_home =", repr(state.describe()))

# ── held linear keys: w (left +x) for 3 steps of dt=0.02 ────────────────────
state = TeleopState()
for _ in range(3):
    state.step(0.02, {"w"})
show("linear_pose_left", state.pose(LEFT))
show("linear_pose_right", state.pose(RIGHT))

# ── tool-frame rotation: e (left +pitch) x5 then q (left +yaw) x3, dt=0.02 ──
state = TeleopState()
for _ in range(5):
    state.step(0.02, {"e"})
for _ in range(3):
    state.step(0.02, {"q"})
show("rotation_pose_left", state.pose(LEFT))
print("describe_rotation =", repr(state.describe()))

# ── grip integration: g (left close) held, dt=0.1 steps ─────────────────────
state = TeleopState()
state.step(0.1, {"g"})
state.step(0.1, {"g"})
show("grip_pose_left_after_0_2s", state.pose(LEFT))
for _ in range(10):
    state.step(0.1, {"g"})
show("grip_pose_left_saturated", state.pose(LEFT))
state = TeleopState()
state.step(0.1, {"g", "v"})
show("grip_pose_left_cancelled", state.pose(LEFT))

# ── position bounds: w+u into a tight box, dt=0.1 x50 ───────────────────────
state = TeleopState(
    pos_min=np.array([-0.25, -0.25, -0.25]),
    pos_max=np.array([0.25, 0.25, 0.25]),
)
for _ in range(50):
    state.step(0.1, {"w", "u"})
show("bounds_pose_right", state.pose(RIGHT))
show("bounds_pose_left", state.pose(LEFT))

# ── snap-in clip: home outside the box is clamped on the first step ─────────
state = TeleopState(
    pos_min=np.array([-0.1, -0.1, -0.1]),
    pos_max=np.array([0.1, 0.1, 0.1]),
)
state.step(0.02, set())
show("snap_pose_right", state.pose(RIGHT))

# ── speed scale sequences ───────────────────────────────────────────────────
state = TeleopState()
ups = [state.scale_speed(1.25) for _ in range(12)]
downs = [state.scale_speed(1 / 1.25) for _ in range(25)]
show("scale_ups", ups)
show("scale_downs", downs)

# ── combined scenario: both arms, speed scale, mixed keys ───────────────────
state = TeleopState()
state.scale_speed(1.25)
state.scale_speed(1.25)
for _ in range(4):
    state.step(0.03, {"u", "h", "o", ";", "t", "w"})
for _ in range(2):
    state.step(0.05, {"i", "y", "p", "g", "v", "."})
show("combo_pose_right", state.pose(RIGHT))
show("combo_pose_left", state.pose(LEFT))

# ── custom home/rpy via constructor (mirrors CLI args) ──────────────────────
state = TeleopState(
    home_right=np.array([0.1, -0.2, 0.3]),
    home_left=np.array([0.1, 0.2, 0.3]),
    home_rotation=Rotation.from_euler("xyz", (10.0, 20.0, 30.0), degrees=True),
    linear_speed=0.1,
    angular_speed=1.0,
    grip_speed=4.0,
)
state.step(0.05, {"u", "i", ";"})
show("custom_pose_right", state.pose(RIGHT))
show("custom_pose_left", state.pose(LEFT))

# ── reset returns exactly to home ───────────────────────────────────────────
state = TeleopState()
for _ in range(7):
    state.step(0.02, {"w", "e", "g", "u", "i", ";"})
state.reset()
show("reset_pose_right", state.pose(RIGHT))
show("reset_pose_left", state.pose(LEFT))

// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! The pose integrator's discrete behavior: speed clamping, held-key
//! integration, position bounds, tool-frame rotation, and reset.  Exact
//! numerical parity with upstream is covered separately in
//! `tests/golden.rs`.

use std::collections::HashSet;

use dora_openarm_keyboard_rust::keymap::Side;
use dora_openarm_keyboard_rust::rotation::Rotation;
use dora_openarm_keyboard_rust::teleop::{
    DEFAULT_HOME_LEFT, DEFAULT_HOME_RIGHT, MAX_SPEED_SCALE, MIN_SPEED_SCALE, TeleopConfig,
    TeleopState, map_grip_to_angle,
};

fn held(keys: &[&str]) -> HashSet<String> {
    keys.iter().map(|key| (*key).to_owned()).collect()
}

fn assert_pos(actual: [f64; 3], expected: [f64; 3]) {
    for axis in 0..3 {
        assert!(
            (actual[axis] - expected[axis]).abs() <= 1e-12,
            "axis {axis}: {} != {}",
            actual[axis],
            expected[axis]
        );
    }
}

fn assert_quat_close(actual: [f64; 4], expected: [f64; 4]) {
    for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (actual - expected).abs() <= 1e-15,
            "quaternion component {index}: {actual} != {expected}"
        );
    }
}

#[test]
fn speed_scale_starts_at_one_and_clamps() {
    let mut state = TeleopState::default();
    assert!((state.speed_scale - 1.0).abs() <= f64::EPSILON);

    for _ in 0..100 {
        state.scale_speed(1.25);
    }
    assert!((state.speed_scale - MAX_SPEED_SCALE).abs() <= f64::EPSILON);

    for _ in 0..100 {
        state.scale_speed(1.0 / 1.25);
    }
    assert!((state.speed_scale - MIN_SPEED_SCALE).abs() <= f64::EPSILON);
}

#[test]
fn scale_speed_returns_the_new_value() {
    let mut state = TeleopState::default();
    assert!((state.scale_speed(1.25) - 1.25).abs() <= f64::EPSILON);
    assert!((state.scale_speed(1.0 / 1.25) - 1.0).abs() <= f64::EPSILON);
}

#[test]
fn non_positive_dt_is_a_no_op() {
    let mut state = TeleopState::new(TeleopConfig {
        // Home is outside these bounds, so even the unconditional clip
        // must not run for dt <= 0.
        pos_min: [-0.1, -0.1, -0.1],
        pos_max: [0.1, 0.1, 0.1],
        ..TeleopConfig::default()
    });
    state.step(0.0, &held(&["w"]));
    state.step(-1.0, &held(&["w"]));
    assert_pos(state.arm(Side::Right).pos, DEFAULT_HOME_RIGHT);
    assert_pos(state.arm(Side::Left).pos, DEFAULT_HOME_LEFT);
}

#[test]
fn held_linear_key_advances_by_speed_scale_dt() {
    let mut state = TeleopState::default();
    for _ in 0..3 {
        state.step(0.02, &held(&["w"]));
    }
    // 3 steps * 0.05 m/s * 1.0 scale * 0.02 s = 0.003 m along left +x.
    let expected = [
        DEFAULT_HOME_LEFT[0] + 0.003,
        DEFAULT_HOME_LEFT[1],
        DEFAULT_HOME_LEFT[2],
    ];
    assert_pos(state.arm(Side::Left).pos, expected);
    assert_pos(state.arm(Side::Right).pos, DEFAULT_HOME_RIGHT);
}

#[test]
fn speed_scale_multiplies_linear_motion() {
    let mut state = TeleopState::default();
    state.scale_speed(1.25);
    state.step(0.02, &held(&["u"]));
    let expected = [
        DEFAULT_HOME_RIGHT[0] + 0.05 * 1.25 * 0.02,
        DEFAULT_HOME_RIGHT[1],
        DEFAULT_HOME_RIGHT[2],
    ];
    assert_pos(state.arm(Side::Right).pos, expected);
}

#[test]
fn opposite_linear_keys_cancel() {
    let mut state = TeleopState::default();
    state.step(0.05, &held(&["w", "s"]));
    assert_pos(state.arm(Side::Left).pos, DEFAULT_HOME_LEFT);
}

#[test]
fn unbound_keys_are_ignored_by_the_integrator() {
    let mut state = TeleopState::default();
    state.step(0.05, &held(&["5", "x", "m", "[", " "]));
    assert_pos(state.arm(Side::Left).pos, DEFAULT_HOME_LEFT);
    assert_pos(state.arm(Side::Right).pos, DEFAULT_HOME_RIGHT);
    assert_quat_close(
        state.arm(Side::Left).rot.as_quat_xyzw(),
        TeleopConfig::default().home_rotation.as_quat_xyzw(),
    );
}

#[test]
fn position_clamps_to_bounds_per_axis() {
    let mut state = TeleopState::new(TeleopConfig {
        pos_min: [-0.25, -0.25, -0.25],
        pos_max: [0.25, 0.25, 0.25],
        ..TeleopConfig::default()
    });
    for _ in 0..50 {
        state.step(0.1, &held(&["w", "u"]));
    }
    // x saturates at the bound; y and z stay untouched.
    assert_pos(
        state.arm(Side::Left).pos,
        [0.25, DEFAULT_HOME_LEFT[1], DEFAULT_HOME_LEFT[2]],
    );
    assert_pos(
        state.arm(Side::Right).pos,
        [0.25, DEFAULT_HOME_RIGHT[1], DEFAULT_HOME_RIGHT[2]],
    );
}

#[test]
fn out_of_bounds_home_snaps_in_on_the_first_step_like_upstream() {
    // Upstream clips unconditionally, so a home outside the box is pulled
    // onto it by the first step even with no keys held.
    let mut state = TeleopState::new(TeleopConfig {
        pos_min: [-0.1, -0.1, -0.1],
        pos_max: [0.1, 0.1, 0.1],
        ..TeleopConfig::default()
    });
    state.step(0.02, &held(&[]));
    assert_pos(state.arm(Side::Right).pos, [0.1, -0.1, -0.1]);
    assert_pos(state.arm(Side::Left).pos, [0.1, 0.1, -0.1]);
}

#[test]
fn rotation_integrates_in_the_tool_frame() {
    let mut state = TeleopState::default();
    state.step(0.02, &held(&["e"]));
    // One step of left +pitch: home_rot * from_rotvec([0, w*dt, 0]).
    let expected = TeleopConfig::default()
        .home_rotation
        .compose(Rotation::from_rotvec([0.0, 0.5 * 0.02, 0.0]));
    let actual = state.arm(Side::Left).rot.as_quat_xyzw();
    let expected = expected.as_quat_xyzw();
    for index in 0..4 {
        assert!((actual[index] - expected[index]).abs() <= 1e-15);
    }
}

#[test]
fn cancelling_angular_keys_leave_the_rotation_untouched() {
    let mut state = TeleopState::default();
    let before = state.arm(Side::Left).rot;
    state.step(0.05, &held(&["q", "z"]));
    // The rotvec is exactly zero, so upstream skips the update entirely
    // (no renormalization drift either).
    assert_eq!(state.arm(Side::Left).rot, before);
}

#[test]
fn grip_accumulates_and_clamps_to_the_unit_interval() {
    let mut state = TeleopState::default();
    state.step(0.1, &held(&["g"]));
    // 2.0 fraction/s * 0.1 s = 0.2 closed.
    assert!((state.arm(Side::Left).grip - 0.2).abs() <= 1e-12);
    for _ in 0..10 {
        state.step(0.1, &held(&["g"]));
    }
    assert!((state.arm(Side::Left).grip - 1.0).abs() <= f64::EPSILON);
    for _ in 0..20 {
        state.step(0.1, &held(&["v"]));
    }
    assert!(state.arm(Side::Left).grip.abs() <= f64::EPSILON);
}

#[test]
fn opposed_grip_keys_cancel_without_touching_the_fraction() {
    let mut state = TeleopState::default();
    state.step(0.1, &held(&["g", "v"]));
    assert!(state.arm(Side::Left).grip.abs() <= f64::EPSILON);
}

#[test]
fn grip_maps_to_mirrored_angles() {
    assert!((map_grip_to_angle(0.0, Side::Left) - 0.785).abs() <= 1e-12);
    assert!((map_grip_to_angle(0.0, Side::Right) + 0.785).abs() <= 1e-12);
    assert!((map_grip_to_angle(0.25, Side::Left) - 0.58875).abs() <= 1e-12);
    assert!((map_grip_to_angle(0.25, Side::Right) + 0.58875).abs() <= 1e-12);
    assert!(map_grip_to_angle(1.0, Side::Left).abs() <= f64::EPSILON);
    assert!(map_grip_to_angle(1.0, Side::Right).abs() <= f64::EPSILON);
}

#[test]
fn reset_returns_both_arms_to_home_and_opens_the_grippers() {
    let mut state = TeleopState::default();
    for _ in 0..7 {
        state.step(0.02, &held(&["w", "e", "g", "u", "i", ";"]));
    }
    state.reset();
    let home_rotation = TeleopConfig::default().home_rotation;
    for side in [Side::Right, Side::Left] {
        let arm = state.arm(side);
        assert_quat_close(arm.rot.as_quat_xyzw(), home_rotation.as_quat_xyzw());
        assert!(arm.grip.abs() <= f64::EPSILON);
    }
    assert_pos(state.arm(Side::Right).pos, DEFAULT_HOME_RIGHT);
    assert_pos(state.arm(Side::Left).pos, DEFAULT_HOME_LEFT);
}

#[test]
fn reset_does_not_touch_the_speed_scale() {
    // Upstream's reset() resets poses only; the scale survives.
    let mut state = TeleopState::default();
    state.scale_speed(1.25);
    state.reset();
    assert!((state.speed_scale - 1.25).abs() <= f64::EPSILON);
}

#[test]
fn describe_matches_the_upstream_format_at_home() {
    let state = TeleopState::default();
    assert_eq!(
        state.describe(),
        "scale=1.00 | right: p=(+0.216,-0.153,-0.220) rpy=(+0,-90,+0) grip=0.00 | \
         left: p=(+0.216,+0.153,-0.220) rpy=(+0,-90,+0) grip=0.00"
    );
}

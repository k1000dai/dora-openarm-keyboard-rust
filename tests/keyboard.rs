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

#![allow(missing_docs)]

use dora_openarm_keyboard_rust::keyboard::{KeyAction, KeyboardTeleop};
use dora_openarm_keyboard_rust::keymap::Side;
use dora_openarm_keyboard_rust::teleop::{DEFAULT_HOME_LEFT, TeleopState};

fn event(teleop: &KeyboardTeleop, action: KeyAction, name: &str) {
    teleop
        .sender()
        .send((action, name.to_owned()))
        .expect("keyboard event receiver is alive");
}

#[test]
fn motion_events_are_held_until_release_and_controls_are_edge_triggered() {
    let mut teleop = KeyboardTeleop::new(TeleopState::default());
    event(&teleop, KeyAction::Press, "w");
    event(&teleop, KeyAction::Press, "=");
    event(&teleop, KeyAction::Press, "=");
    teleop.step(0.1);

    assert_eq!(teleop.events_seen(), 3);
    assert!((teleop.state.speed_scale - 1.25).abs() < f64::EPSILON);
    assert!((teleop.state.arm(Side::Left).pos[0] - (DEFAULT_HOME_LEFT[0] + 0.00625)).abs() < 1e-12);
    assert_eq!(teleop.take_status().as_deref(), Some("speed scale 1.25"));

    // The key is still down, so OS key-repeat cannot scale a second time.
    event(&teleop, KeyAction::Press, "=");
    teleop.step(0.1);
    assert!((teleop.state.speed_scale - 1.25).abs() < f64::EPSILON);
    assert!((teleop.state.arm(Side::Left).pos[0] - (DEFAULT_HOME_LEFT[0] + 0.0125)).abs() < 1e-12);
    assert_eq!(teleop.take_status(), None);

    event(&teleop, KeyAction::Release, "w");
    event(&teleop, KeyAction::Release, "=");
    teleop.step(0.1);
    let stopped = teleop.state.arm(Side::Left).pos[0];
    event(&teleop, KeyAction::Press, "=");
    teleop.step(0.0);
    assert!((teleop.state.speed_scale - 1.5625).abs() < f64::EPSILON);
    assert!((teleop.state.arm(Side::Left).pos[0] - stopped).abs() < 1e-12);
}

#[test]
fn reset_is_edge_triggered_and_does_not_change_speed_scale() {
    let mut teleop = KeyboardTeleop::new(TeleopState::default());
    event(&teleop, KeyAction::Press, "w");
    event(&teleop, KeyAction::Press, "=");
    teleop.step(0.1);
    event(&teleop, KeyAction::Release, "w");
    event(&teleop, KeyAction::Release, "=");
    event(&teleop, KeyAction::Press, "backspace");
    event(&teleop, KeyAction::Press, "backspace");
    teleop.step(0.1);

    for (actual, expected) in teleop
        .state
        .arm(Side::Left)
        .pos
        .iter()
        .zip(DEFAULT_HOME_LEFT)
    {
        assert!((actual - expected).abs() < 1e-12);
    }
    assert!((teleop.state.speed_scale - 1.25).abs() < f64::EPSILON);
    assert_eq!(teleop.take_status().as_deref(), Some("reset to home"));
}

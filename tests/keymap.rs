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

//! The key bindings must match upstream `keymap.py` entry for entry.

use dora_openarm_keyboard_rust::keymap::{
    HELP_TEXT, KEYMAP, Kind, PITCH, RESET_KEY, ROLL, SPEED_DOWN_KEYS, SPEED_UP_KEYS, Side, X, Y,
    YAW, Z, binding, is_control_key,
};

fn assert_bound(key: &str, side: Side, kind: Kind, axis: usize, sign: f64) {
    let bound = binding(key).unwrap_or_else(|| panic!("{key} must be bound"));
    assert_eq!(bound.side, side, "side of {key}");
    assert_eq!(bound.kind, kind, "kind of {key}");
    assert_eq!(bound.axis, axis, "axis of {key}");
    assert!((bound.sign - sign).abs() < f64::EPSILON, "sign of {key}");
}

#[test]
fn left_arm_bindings_match_upstream() {
    assert_bound("w", Side::Left, Kind::Linear, X, 1.0);
    assert_bound("s", Side::Left, Kind::Linear, X, -1.0);
    assert_bound("a", Side::Left, Kind::Linear, Y, 1.0);
    assert_bound("d", Side::Left, Kind::Linear, Y, -1.0);
    assert_bound("r", Side::Left, Kind::Linear, Z, 1.0);
    assert_bound("f", Side::Left, Kind::Linear, Z, -1.0);
    assert_bound("e", Side::Left, Kind::Angular, PITCH, 1.0);
    assert_bound("c", Side::Left, Kind::Angular, PITCH, -1.0);
    assert_bound("q", Side::Left, Kind::Angular, YAW, 1.0);
    assert_bound("z", Side::Left, Kind::Angular, YAW, -1.0);
    assert_bound("t", Side::Left, Kind::Angular, ROLL, 1.0);
    assert_bound("b", Side::Left, Kind::Angular, ROLL, -1.0);
    assert_bound("g", Side::Left, Kind::Grip, 0, 1.0);
    assert_bound("v", Side::Left, Kind::Grip, 0, -1.0);
}

#[test]
fn right_arm_bindings_match_upstream() {
    assert_bound("u", Side::Right, Kind::Linear, X, 1.0);
    assert_bound("j", Side::Right, Kind::Linear, X, -1.0);
    assert_bound("h", Side::Right, Kind::Linear, Y, 1.0);
    assert_bound("k", Side::Right, Kind::Linear, Y, -1.0);
    assert_bound("o", Side::Right, Kind::Linear, Z, 1.0);
    assert_bound("l", Side::Right, Kind::Linear, Z, -1.0);
    assert_bound("i", Side::Right, Kind::Angular, PITCH, 1.0);
    assert_bound(",", Side::Right, Kind::Angular, PITCH, -1.0);
    assert_bound("y", Side::Right, Kind::Angular, YAW, 1.0);
    assert_bound("n", Side::Right, Kind::Angular, YAW, -1.0);
    assert_bound("p", Side::Right, Kind::Angular, ROLL, 1.0);
    assert_bound("/", Side::Right, Kind::Angular, ROLL, -1.0);
    assert_bound(";", Side::Right, Kind::Grip, 0, 1.0);
    assert_bound(".", Side::Right, Kind::Grip, 0, -1.0);
}

#[test]
fn keymap_has_exactly_the_upstream_28_keys() {
    assert_eq!(KEYMAP.len(), 28);
    let mut keys: Vec<&str> = KEYMAP.iter().map(|(key, _)| *key).collect();
    keys.sort_unstable();
    keys.dedup();
    assert_eq!(keys.len(), 28, "no duplicate keys");
}

#[test]
fn axis_aliases_match_upstream() {
    assert_eq!(X, ROLL);
    assert_eq!(Y, PITCH);
    assert_eq!(Z, YAW);
    assert_eq!((X, Y, Z), (0, 1, 2));
}

#[test]
fn control_keys_match_upstream() {
    assert_eq!(RESET_KEY, "backspace");
    assert_eq!(SPEED_UP_KEYS, ["+", "="]);
    assert_eq!(SPEED_DOWN_KEYS, ["-", "_"]);
    for name in ["backspace", "+", "=", "-", "_"] {
        assert!(is_control_key(name), "{name} is a control key");
    }
    for name in ["w", ";", ".", "/", "5", ""] {
        assert!(!is_control_key(name), "{name} is not a control key");
    }
}

#[test]
fn control_keys_are_not_motion_bound() {
    for name in ["backspace", "+", "=", "-", "_"] {
        assert!(binding(name).is_none(), "{name} must not be in the keymap");
    }
}

#[test]
fn help_text_matches_upstream_exactly() {
    // repr() of upstream keymap.HELP_TEXT, joined back together.
    let expected = concat!(
        "              LEFT ARM (left hand)   RIGHT ARM (right hand)\n",
        "  +X / -X          W / S                    U / J\n",
        "  +Y / -Y          A / D                    H / K\n",
        "  +Z / -Z          R / F                    O / L\n",
        "  +Pitch / -Pitch  E / C                    I / ,\n",
        "  +Yaw   / -Yaw    Q / Z                    Y / N\n",
        "  +Roll  / -Roll   T / B                    P / /\n",
        "  gripper close    G                        ;\n",
        "  gripper open     V                        .\n",
        "\n",
        "  + / -      speed scale up / down\n",
        "  Backspace  reset both arms to their home pose",
    );
    assert_eq!(HELP_TEXT, expected);
}

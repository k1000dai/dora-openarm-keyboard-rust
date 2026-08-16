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

//! Key bindings for keyboard teleoperation, ported from upstream
//! `keymap.py`.
//!
//! The left half of the keyboard drives the left arm and the right half
//! drives the right arm.  Both halves use the same geometric shape, shifted
//! five columns across, so each pair straddles its home-row anchor
//! identically:
//!
//! ```text
//!               LEFT ARM (left hand)        RIGHT ARM (right hand)
//!   +X / -X          W / S                        U / J
//!   +Y / -Y          A / D                        H / K
//!   +Z / -Z          R / F                        O / L
//!   +Pitch / -Pitch  E / C                        I / ,
//!   +Yaw   / -Yaw    Q / Z                        Y / N
//!   +Roll  / -Roll   T / B                        P / /
//!   gripper close    G                            ;
//!   gripper open     V                            .
//! ```

/// Which arm a key drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Side {
    /// The right arm (upstream `RIGHT = "right"`).
    Right,
    /// The left arm (upstream `LEFT = "left"`).
    Left,
}

impl Side {
    /// The upstream string name of this side, as used in `describe()`.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Side::Right => "right",
            Side::Left => "left",
        }
    }
}

/// What a motion key moves (upstream `LINEAR` / `ANGULAR` / `GRIP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Translation along one workspace axis.
    Linear,
    /// Rotation about one tool-frame axis.
    Angular,
    /// The gripper close fraction.
    Grip,
}

/// Axis index for X, shared with ROLL (upstream `X = ROLL = 0`).
pub const X: usize = 0;
/// Axis index for Y, shared with PITCH (upstream `Y = PITCH = 1`).
pub const Y: usize = 1;
/// Axis index for Z, shared with YAW (upstream `Z = YAW = 2`).
pub const Z: usize = 2;
/// Axis index for roll (upstream `X = ROLL = 0`).
pub const ROLL: usize = 0;
/// Axis index for pitch (upstream `Y = PITCH = 1`).
pub const PITCH: usize = 1;
/// Axis index for yaw (upstream `Z = YAW = 2`).
pub const YAW: usize = 2;

/// One entry of the upstream `KEYMAP`: `(arm, kind, axis, sign)`.
/// For [`Kind::Grip`], a positive sign closes and a negative sign opens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Binding {
    /// Which arm the key drives.
    pub side: Side,
    /// Whether the key translates, rotates, or moves the gripper.
    pub kind: Kind,
    /// Axis index (`0..3` for linear/angular, always `0` for grip).
    pub axis: usize,
    /// Direction: `+1.0` or `-1.0`.
    pub sign: f64,
}

const fn bind(side: Side, kind: Kind, axis: usize, sign: f64) -> Binding {
    Binding {
        side,
        kind,
        axis,
        sign,
    }
}

/// Every `key -> binding` pair of the upstream `KEYMAP`, in source order.
pub const KEYMAP: [(&str, Binding); 28] = [
    // ── left arm ─────────────────────────────────────────────────────────
    ("w", bind(Side::Left, Kind::Linear, X, 1.0)),
    ("s", bind(Side::Left, Kind::Linear, X, -1.0)),
    ("a", bind(Side::Left, Kind::Linear, Y, 1.0)),
    ("d", bind(Side::Left, Kind::Linear, Y, -1.0)),
    ("r", bind(Side::Left, Kind::Linear, Z, 1.0)),
    ("f", bind(Side::Left, Kind::Linear, Z, -1.0)),
    ("e", bind(Side::Left, Kind::Angular, PITCH, 1.0)),
    ("c", bind(Side::Left, Kind::Angular, PITCH, -1.0)),
    ("q", bind(Side::Left, Kind::Angular, YAW, 1.0)),
    ("z", bind(Side::Left, Kind::Angular, YAW, -1.0)),
    ("t", bind(Side::Left, Kind::Angular, ROLL, 1.0)),
    ("b", bind(Side::Left, Kind::Angular, ROLL, -1.0)),
    ("g", bind(Side::Left, Kind::Grip, 0, 1.0)),
    ("v", bind(Side::Left, Kind::Grip, 0, -1.0)),
    // ── right arm ────────────────────────────────────────────────────────
    ("u", bind(Side::Right, Kind::Linear, X, 1.0)),
    ("j", bind(Side::Right, Kind::Linear, X, -1.0)),
    ("h", bind(Side::Right, Kind::Linear, Y, 1.0)),
    ("k", bind(Side::Right, Kind::Linear, Y, -1.0)),
    ("o", bind(Side::Right, Kind::Linear, Z, 1.0)),
    ("l", bind(Side::Right, Kind::Linear, Z, -1.0)),
    ("i", bind(Side::Right, Kind::Angular, PITCH, 1.0)),
    (",", bind(Side::Right, Kind::Angular, PITCH, -1.0)),
    ("y", bind(Side::Right, Kind::Angular, YAW, 1.0)),
    ("n", bind(Side::Right, Kind::Angular, YAW, -1.0)),
    ("p", bind(Side::Right, Kind::Angular, ROLL, 1.0)),
    ("/", bind(Side::Right, Kind::Angular, ROLL, -1.0)),
    (";", bind(Side::Right, Kind::Grip, 0, 1.0)),
    (".", bind(Side::Right, Kind::Grip, 0, -1.0)),
];

/// Looks up the binding for a normalized key name, like `KEYMAP.get(key)`.
#[must_use]
pub fn binding(key: &str) -> Option<Binding> {
    KEYMAP
        .iter()
        .find(|(name, _)| *name == key)
        .map(|(_, binding)| *binding)
}

/// Edge-triggered reset key, handled on key-down rather than while held.
pub const RESET_KEY: &str = "backspace";
/// Edge-triggered speed-up keys (`+` needs Shift on most layouts, so bare
/// `=` works too).
pub const SPEED_UP_KEYS: [&str; 2] = ["+", "="];
/// Edge-triggered speed-down keys.
pub const SPEED_DOWN_KEYS: [&str; 2] = ["-", "_"];

/// Whether a normalized key name is one of the edge-triggered control keys
/// (upstream `_CONTROL_KEYS`).
#[must_use]
pub fn is_control_key(name: &str) -> bool {
    name == RESET_KEY || SPEED_UP_KEYS.contains(&name) || SPEED_DOWN_KEYS.contains(&name)
}

/// The startup help banner, byte-identical to upstream `HELP_TEXT`.
pub const HELP_TEXT: &str = "              LEFT ARM (left hand)   RIGHT ARM (right hand)
  +X / -X          W / S                    U / J
  +Y / -Y          A / D                    H / K
  +Z / -Z          R / F                    O / L
  +Pitch / -Pitch  E / C                    I / ,
  +Yaw   / -Yaw    Q / Z                    Y / N
  +Roll  / -Roll   T / B                    P / /
  gripper close    G                        ;
  gripper open     V                        .

  + / -      speed scale up / down
  Backspace  reset both arms to their home pose";

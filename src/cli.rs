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

//! Command-line option parsing, matching upstream `build_parser()`'s
//! `argparse` setup: the same eight `--` flags, the same defaults, and the
//! same three-value shape for the vector arguments.  Like `argparse`'s
//! `nargs=3`, a repeated vector flag replaces the previous occurrence
//! rather than appending to it.

use clap::{ArgAction, Parser};

use crate::rotation::Rotation;
use crate::teleop::{
    DEFAULT_ANGULAR_SPEED, DEFAULT_GRIP_SPEED, DEFAULT_HOME_LEFT, DEFAULT_HOME_RIGHT,
    DEFAULT_HOME_RPY, DEFAULT_LINEAR_SPEED, DEFAULT_POS_MAX, DEFAULT_POS_MIN, TeleopConfig,
    TeleopState,
};

/// Resolved command-line options for the keyboard teleoperation node.
#[derive(Parser, Debug, Clone, PartialEq)]
#[command(
    name = "dora-openarm-keyboard",
    about = "Keyboard teleoperation for OpenArm (dora node)"
)]
pub struct Args {
    /// Translation speed in m/s.
    #[arg(
        long,
        default_value_t = DEFAULT_LINEAR_SPEED,
        help = "translation speed in m/s (default: 0.05)"
    )]
    pub linear_speed: f64,
    /// Rotation speed in rad/s.
    #[arg(
        long,
        default_value_t = DEFAULT_ANGULAR_SPEED,
        help = "rotation speed in rad/s (default: 0.5)"
    )]
    pub angular_speed: f64,
    /// Gripper speed in fraction/s.
    #[arg(
        long,
        default_value_t = DEFAULT_GRIP_SPEED,
        help = "gripper speed in fraction/s (default: 2.0)"
    )]
    pub grip_speed: f64,
    /// Right arm home position in the `arm_origin` frame.
    #[arg(
        long,
        num_args = 3,
        value_names = ["X", "Y", "Z"],
        allow_negative_numbers = true,
        action = ArgAction::Set,
        default_values_t = DEFAULT_HOME_RIGHT,
        help = "right arm home position in the arm_origin frame"
    )]
    pub home_right: Vec<f64>,
    /// Left arm home position in the `arm_origin` frame.
    #[arg(
        long,
        num_args = 3,
        value_names = ["X", "Y", "Z"],
        allow_negative_numbers = true,
        action = ArgAction::Set,
        default_values_t = DEFAULT_HOME_LEFT,
        help = "left arm home position in the arm_origin frame"
    )]
    pub home_left: Vec<f64>,
    /// Home orientation in degrees, shared by both arms.
    #[arg(
        long,
        num_args = 3,
        value_names = ["ROLL", "PITCH", "YAW"],
        allow_negative_numbers = true,
        action = ArgAction::Set,
        default_values_t = DEFAULT_HOME_RPY,
        help = "home orientation in degrees, shared by both arms"
    )]
    pub home_rpy: Vec<f64>,
    /// Lower workspace bound.
    #[arg(
        long,
        num_args = 3,
        value_names = ["X", "Y", "Z"],
        allow_negative_numbers = true,
        action = ArgAction::Set,
        default_values_t = DEFAULT_POS_MIN,
        help = "lower workspace bound"
    )]
    pub pos_min: Vec<f64>,
    /// Upper workspace bound.
    #[arg(
        long,
        num_args = 3,
        value_names = ["X", "Y", "Z"],
        allow_negative_numbers = true,
        action = ArgAction::Set,
        default_values_t = DEFAULT_POS_MAX,
        help = "upper workspace bound"
    )]
    pub pos_max: Vec<f64>,
}

impl Args {
    /// Builds the teleoperation state exactly as upstream `_run` does from
    /// its parsed arguments.
    #[must_use]
    pub fn to_state(&self) -> TeleopState {
        TeleopState::new(TeleopConfig {
            home_right: three(&self.home_right),
            home_left: three(&self.home_left),
            home_rotation: {
                let [roll, pitch, yaw] = three(&self.home_rpy);
                Rotation::from_euler_xyz_degrees(roll, pitch, yaw)
            },
            linear_speed: self.linear_speed,
            angular_speed: self.angular_speed,
            grip_speed: self.grip_speed,
            pos_min: three(&self.pos_min),
            pos_max: three(&self.pos_max),
        })
    }
}

/// Converts a clap-validated three-value vector into an array.  clap's
/// `num_args = 3` guarantees the length, so running out of values here
/// would be a bug, not user error.
fn three(values: &[f64]) -> [f64; 3] {
    let mut result = [0.0; 3];
    for (slot, value) in result.iter_mut().zip(values) {
        *slot = *value;
    }
    result
}

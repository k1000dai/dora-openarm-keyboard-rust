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

//! The subset of `scipy.spatial.transform.Rotation` that upstream uses.
//!
//! Upstream calls exactly four things: `Rotation.from_euler("xyz", ...,
//! degrees=True)`, `Rotation.from_rotvec(...)`, composition (`r1 * r2`,
//! apply `r2` first), and `as_quat()` / `as_euler("xyz", degrees=True)`.
//! This module reimplements those in `f64` with scipy's conventions:
//!
//! - Quaternions are Hamilton products; `compose` renormalizes like
//!   scipy's `__mul__`.
//! - `from_rotvec` uses scipy's small-angle Taylor branch below `1e-3`
//!   radians, so tiny per-tick rotation vectors integrate identically.
//! - `as_quat` returns scalar-last `[x, y, z, w]` without canonicalizing
//!   the sign, exactly as scipy stores it, so published quaternions match
//!   upstream's wire values sign and all.
//! - `as_euler_xyz_degrees` follows scipy's gimbal-lock convention of
//!   setting the third angle to zero (verified against scipy 1.18.0).
//!
//! All values verified against scipy 1.18.0 / numpy 2.5.2 golden outputs
//! in `tests/rotation.rs`.

/// Threshold below which `from_rotvec` switches to scipy's Taylor
/// expansion of `sin(angle / 2) / angle`.
const SMALL_ANGLE: f64 = 1e-3;

/// How close `|sin(pitch)|` must be to 1 before Euler extraction is
/// treated as gimbal-locked.  Only `describe()` logging depends on this.
const GIMBAL_EPS: f64 = 1e-9;

/// A 3D rotation stored as a unit quaternion, mirroring scipy's
/// `Rotation`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotation {
    w: f64,
    x: f64,
    y: f64,
    z: f64,
}

impl Rotation {
    /// The identity rotation.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }

    fn about_x(half: f64) -> Self {
        Self {
            w: half.cos(),
            x: half.sin(),
            y: 0.0,
            z: 0.0,
        }
    }

    fn about_y(half: f64) -> Self {
        Self {
            w: half.cos(),
            x: 0.0,
            y: half.sin(),
            z: 0.0,
        }
    }

    fn about_z(half: f64) -> Self {
        Self {
            w: half.cos(),
            x: 0.0,
            y: 0.0,
            z: half.sin(),
        }
    }

    /// `Rotation.from_euler("xyz", [roll, pitch, yaw], degrees=True)`:
    /// extrinsic rotations about the fixed x, then y, then z axes.
    #[must_use]
    pub fn from_euler_xyz_degrees(roll: f64, pitch: f64, yaw: f64) -> Self {
        let qx = Self::about_x(roll.to_radians() / 2.0);
        let qy = Self::about_y(pitch.to_radians() / 2.0);
        let qz = Self::about_z(yaw.to_radians() / 2.0);
        qz.compose(qy).compose(qx)
    }

    /// `Rotation.from_rotvec(rotvec)`: axis scaled by angle in radians.
    #[must_use]
    pub fn from_rotvec(rotvec: [f64; 3]) -> Self {
        let [x, y, z] = rotvec;
        let angle = (x * x + y * y + z * z).sqrt();
        let scale = if angle <= SMALL_ANGLE {
            // scipy's Taylor expansion of sin(angle / 2) / angle.
            let angle2 = angle * angle;
            0.5 - angle2 / 48.0 + angle2 * angle2 / 3840.0
        } else {
            (angle / 2.0).sin() / angle
        };
        Self {
            w: (angle / 2.0).cos(),
            x: x * scale,
            y: y * scale,
            z: z * scale,
        }
    }

    /// `self * other` in scipy's sense: apply `other` first, then `self`.
    /// The result is renormalized like scipy's `__mul__`.
    #[must_use]
    pub fn compose(self, other: Self) -> Self {
        let p = self;
        let q = other;
        Self {
            w: p.w * q.w - p.x * q.x - p.y * q.y - p.z * q.z,
            x: p.w * q.x + p.x * q.w + p.y * q.z - p.z * q.y,
            y: p.w * q.y - p.x * q.z + p.y * q.w + p.z * q.x,
            z: p.w * q.z + p.x * q.y - p.y * q.x + p.z * q.w,
        }
        .normalized()
    }

    fn normalized(self) -> Self {
        let norm = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        Self {
            w: self.w / norm,
            x: self.x / norm,
            y: self.y / norm,
            z: self.z / norm,
        }
    }

    /// `as_quat()`: scalar-last `[x, y, z, w]`, exactly as stored (no sign
    /// canonicalization), matching scipy's default.
    #[must_use]
    pub const fn as_quat_xyzw(self) -> [f64; 4] {
        [self.x, self.y, self.z, self.w]
    }

    /// The 3x3 rotation matrix of this quaternion, row-major.
    fn matrix(self) -> [[f64; 3]; 3] {
        let Self { w, x, y, z } = self.normalized();
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ]
    }

    /// `as_euler("xyz", degrees=True)`: extrinsic x-y-z angles in degrees.
    ///
    /// At gimbal lock (`pitch = +/-90` degrees) scipy sets the third angle
    /// (yaw) to zero and folds everything else into roll; this does the
    /// same.  Negative zeros are normalized to `+0.0` so `describe()`
    /// prints `+0` where upstream does.
    #[must_use]
    pub fn as_euler_xyz_degrees(self) -> [f64; 3] {
        let m = self.matrix();
        // With R = Rz(yaw) @ Ry(pitch) @ Rx(roll): R[2][0] = -sin(pitch).
        let sin_pitch = (-m[2][0]).clamp(-1.0, 1.0);
        let (roll, pitch, yaw) = if 1.0 - sin_pitch.abs() < GIMBAL_EPS {
            // Gimbal lock: yaw := 0, roll absorbs the locked sum.
            (
                f64::atan2(-m[1][2], m[1][1]),
                std::f64::consts::FRAC_PI_2.copysign(sin_pitch),
                0.0,
            )
        } else {
            (
                f64::atan2(m[2][1], m[2][2]),
                sin_pitch.asin(),
                f64::atan2(m[1][0], m[0][0]),
            )
        };
        [
            positive_zero(roll.to_degrees()),
            positive_zero(pitch.to_degrees()),
            positive_zero(yaw.to_degrees()),
        ]
    }
}

/// Turns `-0.0` into `+0.0` so formatted angles print `+0`, matching the
/// signs scipy produces for upstream's home pose.
fn positive_zero(value: f64) -> f64 {
    if value == 0.0 { 0.0 } else { value }
}

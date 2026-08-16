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

//! Pure logic of the keyboard -> `OpenArm` teleoperation node, a
//! behavior-compatible Rust port of `enactic/dora-openarm-keyboard`.
//!
//! This library holds everything that can be exercised without a dataflow
//! or a keyboard: the key bindings (`keymap`), the pose integrator
//! (`teleop`, with its scipy-compatible `rotation` math), the key-event
//! queue and edge-triggered controls (`keyboard`), the Arrow payload
//! builders (`output`), the CLI (`cli`), and the physical-key mapping for
//! the global listener (`listener`).  The dora event loop and the `rdev`
//! listener thread that feed it live in the upstream-compatible
//! `dora-openarm-keyboard` binary (`src/main.rs`).

pub mod cli;
pub mod keyboard;
pub mod keymap;
pub mod listener;
pub mod output;
pub mod rotation;
pub mod teleop;

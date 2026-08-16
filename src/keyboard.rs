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

//! Key-event plumbing, ported from upstream `main.py`'s `normalize_key`
//! and `KeyboardTeleop`.
//!
//! Key events are queued by the listener thread and drained on the dora
//! thread, so the teleoperation state is only ever mutated from one
//! thread.  Motion keys are hold-to-move; the control keys (reset and
//! speed scale) are edge-triggered on key-down, with the operating
//! system's key repeat filtered out until the key is released.

use std::collections::HashSet;
use std::sync::mpsc::{Receiver, Sender, channel};

use crate::keymap::{RESET_KEY, SPEED_DOWN_KEYS, SPEED_UP_KEYS, is_control_key};
use crate::teleop::TeleopState;

/// Speed-scale multiplier per `+` press (`1 / SPEED_STEP` per `-` press).
pub const SPEED_STEP: f64 = 1.25;

/// A stalled dataflow must not teleport the target on the next tick.
pub const MAX_DT: f64 = 0.1;

/// How long to wait before pointing out that the listener looks dead.
pub const SILENT_LISTENER_SECONDS: f64 = 10.0;

/// Upstream's `_SILENT_LISTENER_PREFIX`, reworded from "pynput" to the
/// Rust listener.
pub const SILENT_LISTENER_PREFIX: &str =
    "the keyboard listener is not delivering keystrokes to this process.";

/// Upstream's `_ACCESSIBILITY_HINT`, with the trailing "not to python
/// itself" reworded for a native binary.
pub const ACCESSIBILITY_HINT: &str = "Grant Accessibility permission to the program that launched \
     dora — your terminal, or your IDE if you started it from there — under System Settings -> \
     Privacy & Security -> Accessibility, then restart the dataflow. The permission belongs to \
     that program, not to this node's binary itself.";

/// A key as reported by the OS listener, shaped like what pynput hands to
/// upstream's `normalize_key`: either a key that produces a character, the
/// special backspace key, or some other special key.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RawKey {
    /// A key with a `char` attribute (pynput `KeyCode`).
    Character(String),
    /// The backspace key (pynput `Key.backspace`).
    Backspace,
    /// Any other special key (pynput `Key.*`), which upstream ignores.
    Special,
}

/// Maps a raw key to its keymap name, or `None` if it is not usable,
/// mirroring upstream `normalize_key`: backspace is special-cased, any
/// character is lowercased, and everything else (including an empty
/// character) is dropped.
#[must_use]
pub fn normalize_key(key: &RawKey) -> Option<String> {
    match key {
        RawKey::Backspace => Some(RESET_KEY.to_owned()),
        RawKey::Character(char) if !char.is_empty() => Some(char.to_lowercase()),
        RawKey::Character(_) | RawKey::Special => None,
    }
}

/// Whether a queued event is a key-down or key-up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyAction {
    /// The key went down.
    Press,
    /// The key came back up.
    Release,
}

/// One normalized key event, as queued by the listener thread.
pub type KeyEvent = (KeyAction, String);

/// Drains queued key events and turns held keys into pose targets.
#[derive(Debug)]
pub struct KeyboardTeleop {
    /// The wrapped teleoperation state.
    pub state: TeleopState,
    held: HashSet<String>,
    events_tx: Sender<KeyEvent>,
    events_rx: Receiver<KeyEvent>,
    control_down: HashSet<String>,
    status: Option<String>,
    events_seen: u64,
}

impl KeyboardTeleop {
    /// Wraps a teleoperation state with the key event plumbing.
    #[must_use]
    pub fn new(state: TeleopState) -> Self {
        let (events_tx, events_rx) = channel();
        Self {
            state,
            held: HashSet::new(),
            events_tx,
            events_rx,
            control_down: HashSet::new(),
            status: None,
            events_seen: 0,
        }
    }

    /// A handle the listener thread queues normalized events into,
    /// upstream's `self.events` queue.
    #[must_use]
    pub fn sender(&self) -> Sender<KeyEvent> {
        self.events_tx.clone()
    }

    /// How many key events have been drained so far, upstream's
    /// `events_seen`.
    #[must_use]
    pub fn events_seen(&self) -> u64 {
        self.events_seen
    }

    /// The motion keys currently held, for tests.
    #[must_use]
    pub fn held(&self) -> &HashSet<String> {
        &self.held
    }

    /// Applies every queued key event in the order it arrived.
    pub fn drain(&mut self) {
        while let Ok((action, name)) = self.events_rx.try_recv() {
            self.events_seen += 1;
            if self.events_seen == 1 {
                println!("[teleop] keyboard listener is delivering events (first: '{name}')");
            }
            if !is_control_key(&name) {
                match action {
                    KeyAction::Press => self.held.insert(name),
                    KeyAction::Release => self.held.remove(&name),
                };
                continue;
            }

            match action {
                KeyAction::Release => {
                    self.control_down.remove(&name);
                }
                KeyAction::Press if !self.control_down.contains(&name) => {
                    // Edge-triggered: ignore the operating system's key
                    // repeat.
                    self.control_down.insert(name.clone());
                    self.handle_control(&name);
                }
                KeyAction::Press => {}
            }
        }
    }

    fn handle_control(&mut self, name: &str) {
        if name == RESET_KEY {
            self.state.reset();
            self.note("reset to home".to_owned());
        } else if SPEED_UP_KEYS.contains(&name) {
            let scale = self.state.scale_speed(SPEED_STEP);
            self.note(format!("speed scale {scale:.2}"));
        } else if SPEED_DOWN_KEYS.contains(&name) {
            let scale = self.state.scale_speed(1.0 / SPEED_STEP);
            self.note(format!("speed scale {scale:.2}"));
        }
    }

    fn note(&mut self, status: String) {
        println!("[teleop] {status} | {}", self.state.describe());
        self.status = Some(status);
    }

    /// Returns and clears the status set since the last call.
    pub fn take_status(&mut self) -> Option<String> {
        self.status.take()
    }

    /// Applies queued key events, then integrates one timestep.
    pub fn step(&mut self, dt: f64) {
        self.drain();
        self.state.step(dt, &self.held);
    }
}

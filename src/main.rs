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

//! Keyboard teleoperation node, the dora adapter around the library.
//!
//! Publishes end-effector pose targets driven by the keyboard, using the
//! same output contract as dora-openarm-vr so either can feed
//! dora-openarm-ik:
//!
//! - `pose_right` / `pose_left`: `[{"pose": float32[8]}]` as
//!   `[px, py, pz, qw, qx, qy, qz, gripper_angle]` in the scene's
//!   `arm_origin` frame.
//! - `status`: `string[1]`.
//!
//! Keys are captured globally with `rdev` (upstream uses pynput), which
//! needs Accessibility permission on macOS (System Settings -> Privacy &
//! Security -> Accessibility).  Because capture is global, the motion keys
//! drive the robot from whatever window has focus; they only ever move the
//! target while they are held.
//!
//! Key events are queued by the listener thread and drained on the dora
//! thread, so the teleoperation state is only ever mutated from one
//! thread.  Mirroring upstream's `try: listener.start()` handling, a
//! listener that fails to start is reported and the node keeps running
//! (publishing its home pose).  `rdev`'s listen loop has no stop API, so
//! on exit the callback is disarmed and the OS tears the detached thread
//! down with the process — upstream's `listener.stop()` equivalent for
//! this backend.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use dora_node_api::dora_core::config::DataId;
use dora_node_api::{DoraNode, Event, MetadataParameters};
use dora_openarm_keyboard_rust::cli::Args;
use dora_openarm_keyboard_rust::keyboard::{
    ACCESSIBILITY_HINT, KeyAction, KeyEvent, KeyboardTeleop, MAX_DT, SILENT_LISTENER_PREFIX,
    SILENT_LISTENER_SECONDS, normalize_key,
};
use dora_openarm_keyboard_rust::keymap::{HELP_TEXT, Side};
use dora_openarm_keyboard_rust::listener::map_rdev_key;
use dora_openarm_keyboard_rust::output::{
    build_pose_output, build_status_output, timestamp_metadata,
};

/// How long to give `rdev::listen` to report a startup failure before the
/// listener is assumed to be running, standing in for pynput's
/// `listener.wait()`.
const LISTENER_STARTUP_WAIT: Duration = Duration::from_millis(300);

/// Starts the global keyboard listener thread.  Normalized key events flow
/// into `sender`; a startup failure is reported on the returned channel.
/// Once `running` is cleared the callback drops all further events.
fn start_listener(sender: Sender<KeyEvent>, running: Arc<AtomicBool>) -> Receiver<String> {
    let (error_tx, error_rx) = channel();
    let spawned = std::thread::Builder::new()
        .name("keyboard-listener".to_owned())
        .spawn(move || {
            let result = rdev::listen(move |event| {
                if !running.load(Ordering::SeqCst) {
                    return;
                }
                let (action, key) = match event.event_type {
                    rdev::EventType::KeyPress(key) => (KeyAction::Press, key),
                    rdev::EventType::KeyRelease(key) => (KeyAction::Release, key),
                    _ => return,
                };
                if let Some(name) = normalize_key(&map_rdev_key(key)) {
                    let _ = sender.send((action, name));
                }
            });
            if let Err(error) = result {
                let _ = error_tx.send(format!("{error:?}"));
            }
        });
    if let Err(error) = spawned {
        // The channel's sender half was moved into the failed spawn
        // attempt only on success; report through a fresh pair.
        let (tx, rx) = channel();
        let _ = tx.send(format!("{error}"));
        return rx;
    }
    error_rx
}

/// Python's `bool` formatting, so the startup diagnostics stay
/// grep-compatible with upstream's log lines.
const fn python_bool(value: bool) -> &'static str {
    if value { "True" } else { "False" }
}

/// `time.time_ns()`: nanoseconds since the Unix epoch.
fn now_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |duration| {
            i64::try_from(duration.as_nanos()).unwrap_or(i64::MAX)
        })
}

fn main() -> eyre::Result<()> {
    let args = Args::parse();
    let mut teleop = KeyboardTeleop::new(args.to_state());

    println!("{HELP_TEXT}");
    println!(
        "[teleop] keys are captured globally — they drive the robot from whatever window has \
         focus."
    );

    #[cfg(target_os = "macos")]
    {
        // Only ever context: this reports False on setups whose events
        // arrive anyway, so the silent-listener check below is the real
        // verdict.
        let trusted = macos_accessibility_client::accessibility::application_is_trusted();
        println!(
            "[teleop] macOS accessibility trusted: {}",
            python_bool(trusted)
        );
    }

    let running = Arc::new(AtomicBool::new(true));
    let listener_error = start_listener(teleop.sender(), Arc::clone(&running));
    // The node stays useful either way: without a listener it keeps
    // publishing the pose it already holds, exactly like upstream.
    match listener_error.recv_timeout(LISTENER_STARTUP_WAIT) {
        Ok(error) => println!("[teleop] keyboard listener did not start: {error}"),
        Err(_) => println!("[teleop] keyboard listener running: {}", python_bool(true)),
    }

    let (mut node, mut events) = DoraNode::init_from_env()?;
    node.send_output(
        DataId::from("status".to_owned()),
        MetadataParameters::new(),
        build_status_output("ready"),
    )?;

    let mut last = Instant::now();
    let started = last;
    let mut warned_silent = false;

    while let Some(event) = events.recv() {
        let Event::Input { id, .. } = event else {
            continue;
        };
        if id.as_str() != "tick" {
            continue;
        }

        let now = Instant::now();
        let dt = now.duration_since(last).as_secs_f64().min(MAX_DT);
        last = now;

        if !warned_silent
            && teleop.events_seen() == 0
            && now.duration_since(started).as_secs_f64() > SILENT_LISTENER_SECONDS
        {
            warned_silent = true;
            println!(
                "[teleop] WARNING: no key event in {SILENT_LISTENER_SECONDS:.0}s. \
                 {SILENT_LISTENER_PREFIX} {ACCESSIBILITY_HINT}"
            );
        }

        teleop.step(dt);

        let metadata = timestamp_metadata(now_ns());
        node.send_output(
            DataId::from("pose_right".to_owned()),
            metadata.clone(),
            build_pose_output(teleop.state.pose(Side::Right)),
        )?;
        node.send_output(
            DataId::from("pose_left".to_owned()),
            metadata.clone(),
            build_pose_output(teleop.state.pose(Side::Left)),
        )?;

        if let Some(status) = teleop.take_status() {
            node.send_output(
                DataId::from("status".to_owned()),
                metadata,
                build_status_output(&status),
            )?;
        }
    }

    // Upstream's `finally: listener.stop()`: disarm the callback; the
    // detached rdev thread ends with the process.
    running.store(false, Ordering::SeqCst);
    Ok(())
}

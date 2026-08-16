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

//! `normalize_key` must mirror upstream: backspace special-cased,
//! characters lowercased, everything else (special keys, empty characters)
//! dropped.  The rdev physical-key map must feed it pynput-shaped values.

use dora_openarm_keyboard_rust::keyboard::{RawKey, normalize_key};
use dora_openarm_keyboard_rust::listener::map_rdev_key;
use rdev::Key;

fn character(text: &str) -> RawKey {
    RawKey::Character(text.to_owned())
}

#[test]
fn characters_are_lowercased() {
    assert_eq!(normalize_key(&character("w")).as_deref(), Some("w"));
    assert_eq!(normalize_key(&character("W")).as_deref(), Some("w"));
    assert_eq!(normalize_key(&character("A")).as_deref(), Some("a"));
}

#[test]
fn punctuation_passes_through() {
    for name in [";", ",", ".", "/", "+", "=", "-", "_"] {
        assert_eq!(normalize_key(&character(name)).as_deref(), Some(name));
    }
}

#[test]
fn backspace_maps_to_its_keymap_name() {
    assert_eq!(
        normalize_key(&RawKey::Backspace).as_deref(),
        Some("backspace")
    );
}

#[test]
fn special_keys_are_dropped() {
    assert_eq!(normalize_key(&RawKey::Special), None);
}

#[test]
fn empty_characters_are_dropped_like_pynput_falsy_chars() {
    assert_eq!(normalize_key(&character("")), None);
}

#[test]
fn rdev_letters_map_to_their_lowercase_characters() {
    assert_eq!(map_rdev_key(Key::KeyW), character("w"));
    assert_eq!(map_rdev_key(Key::KeyU), character("u"));
    assert_eq!(map_rdev_key(Key::KeyV), character("v"));
    assert_eq!(map_rdev_key(Key::KeyZ), character("z"));
}

#[test]
fn rdev_bound_punctuation_maps_to_upstream_names() {
    assert_eq!(map_rdev_key(Key::SemiColon), character(";"));
    assert_eq!(map_rdev_key(Key::Comma), character(","));
    assert_eq!(map_rdev_key(Key::Dot), character("."));
    assert_eq!(map_rdev_key(Key::Slash), character("/"));
    assert_eq!(map_rdev_key(Key::Equal), character("="));
    assert_eq!(map_rdev_key(Key::Minus), character("-"));
}

#[test]
fn rdev_keypad_keys_map_to_the_characters_pynput_reports() {
    assert_eq!(map_rdev_key(Key::KpPlus), character("+"));
    assert_eq!(map_rdev_key(Key::KpMinus), character("-"));
    assert_eq!(map_rdev_key(Key::KpDivide), character("/"));
    assert_eq!(map_rdev_key(Key::Kp7), character("7"));
}

#[test]
fn rdev_backspace_is_the_special_reset_key() {
    assert_eq!(map_rdev_key(Key::Backspace), RawKey::Backspace);
    assert_eq!(
        normalize_key(&map_rdev_key(Key::Backspace)).as_deref(),
        Some("backspace")
    );
}

#[test]
fn rdev_non_character_keys_are_special_and_dropped() {
    for key in [
        Key::Space,
        Key::Return,
        Key::Tab,
        Key::ShiftLeft,
        Key::ControlRight,
        Key::Alt,
        Key::LeftArrow,
        Key::F5,
        Key::Escape,
        Key::Delete,
        Key::Unknown(1234),
    ] {
        assert_eq!(map_rdev_key(key), RawKey::Special, "{key:?}");
        assert_eq!(normalize_key(&map_rdev_key(key)), None, "{key:?}");
    }
}

#[test]
fn every_bound_key_is_reachable_from_a_physical_key() {
    use dora_openarm_keyboard_rust::keymap::KEYMAP;
    let physical = [
        Key::KeyW,
        Key::KeyS,
        Key::KeyA,
        Key::KeyD,
        Key::KeyR,
        Key::KeyF,
        Key::KeyE,
        Key::KeyC,
        Key::KeyQ,
        Key::KeyZ,
        Key::KeyT,
        Key::KeyB,
        Key::KeyG,
        Key::KeyV,
        Key::KeyU,
        Key::KeyJ,
        Key::KeyH,
        Key::KeyK,
        Key::KeyO,
        Key::KeyL,
        Key::KeyI,
        Key::Comma,
        Key::KeyY,
        Key::KeyN,
        Key::KeyP,
        Key::Slash,
        Key::SemiColon,
        Key::Dot,
    ];
    let reachable: Vec<String> = physical
        .iter()
        .filter_map(|key| normalize_key(&map_rdev_key(*key)))
        .collect();
    for (bound, _) in KEYMAP {
        assert!(
            reachable.iter().any(|name| name == bound),
            "{bound} must be reachable from a physical key"
        );
    }
}

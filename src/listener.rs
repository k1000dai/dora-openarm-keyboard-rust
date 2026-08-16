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

//! Mapping from `rdev`'s physical-key events to the pynput-shaped
//! [`RawKey`] values upstream's `normalize_key` expects.
//!
//! pynput reports the *character* a keypress produced; `rdev` reports the
//! *physical key*.  This map assigns each character-producing key its
//! unshifted US-layout character, which matches pynput for every bound key
//! (the bindings are all unshifted characters, and both `+`/`=` and
//! `-`/`_` — the shifted/unshifted pairs — are bound to the same action).
//! The differences this leaves are documented in the README: modifier
//! state is ignored, so e.g. Shift+`.` still reads as `.` here where
//! pynput would report an unbound `>`.
//!
//! Keys that produce no character (arrows, modifiers, space, enter, ...)
//! map to [`RawKey::Special`] and are dropped by `normalize_key`, exactly
//! like pynput `Key.*` values without a `char` attribute.  Backspace is
//! the one special key upstream keeps.

use rdev::Key;

use crate::keyboard::RawKey;

/// Maps an `rdev` physical key to the pynput-shaped raw key upstream's
/// `normalize_key` was written against.
#[must_use]
pub fn map_rdev_key(key: Key) -> RawKey {
    let character = match key {
        Key::Backspace => return RawKey::Backspace,
        Key::KeyA => "a",
        Key::KeyB => "b",
        Key::KeyC => "c",
        Key::KeyD => "d",
        Key::KeyE => "e",
        Key::KeyF => "f",
        Key::KeyG => "g",
        Key::KeyH => "h",
        Key::KeyI => "i",
        Key::KeyJ => "j",
        Key::KeyK => "k",
        Key::KeyL => "l",
        Key::KeyM => "m",
        Key::KeyN => "n",
        Key::KeyO => "o",
        Key::KeyP => "p",
        Key::KeyQ => "q",
        Key::KeyR => "r",
        Key::KeyS => "s",
        Key::KeyT => "t",
        Key::KeyU => "u",
        Key::KeyV => "v",
        Key::KeyW => "w",
        Key::KeyX => "x",
        Key::KeyY => "y",
        Key::KeyZ => "z",
        Key::Num0 | Key::Kp0 => "0",
        Key::Num1 | Key::Kp1 => "1",
        Key::Num2 | Key::Kp2 => "2",
        Key::Num3 | Key::Kp3 => "3",
        Key::Num4 | Key::Kp4 => "4",
        Key::Num5 | Key::Kp5 => "5",
        Key::Num6 | Key::Kp6 => "6",
        Key::Num7 | Key::Kp7 => "7",
        Key::Num8 | Key::Kp8 => "8",
        Key::Num9 | Key::Kp9 => "9",
        Key::Minus | Key::KpMinus => "-",
        Key::Equal => "=",
        Key::KpPlus => "+",
        Key::KpMultiply => "*",
        Key::Slash | Key::KpDivide => "/",
        Key::Dot | Key::KpDelete => ".",
        Key::Comma => ",",
        Key::SemiColon => ";",
        Key::Quote => "'",
        Key::BackQuote => "`",
        Key::LeftBracket => "[",
        Key::RightBracket => "]",
        Key::BackSlash | Key::IntlBackslash => "\\",
        _ => return RawKey::Special,
    };
    RawKey::Character(character.to_owned())
}

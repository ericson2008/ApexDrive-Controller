use std::collections::HashSet;
use std::mem::size_of;
use windows_sys::Win32::UI::Input::KeyboardAndMouse::{
    MapVirtualKeyW, SendInput, INPUT, INPUT_0, INPUT_KEYBOARD, INPUT_MOUSE, KEYBDINPUT,
    KEYEVENTF_EXTENDEDKEY, KEYEVENTF_KEYUP, KEYEVENTF_SCANCODE, MAPVK_VK_TO_VSC,
    MOUSEEVENTF_MOVE, MOUSEINPUT, VK_SPACE,
};

fn key_name_to_vk(name: &str) -> Option<(u16, bool)> {
    match name {
        "a" | "A" => Some((0x41, false)),
        "c" | "C" => Some((0x43, false)),
        "d" | "D" => Some((0x44, false)),
        "e" | "E" => Some((0x45, false)),
        "f" | "F" => Some((0x46, false)),
        "h" | "H" => Some((0x48, false)),
        "i" | "I" => Some((0x49, false)),
        "k" | "K" => Some((0x4B, false)),
        "l" | "L" => Some((0x4C, false)),
        "m" | "M" => Some((0x4D, false)),
        "p" | "P" => Some((0x50, false)),
        "q" | "Q" => Some((0x51, false)),
        "r" | "R" => Some((0x52, false)),
        "t" | "T" => Some((0x54, false)),
        "w" | "W" => Some((0x57, false)),
        "x" | "X" => Some((0x58, false)),
        "y" | "Y" => Some((0x59, false)),
        "z" | "Z" => Some((0x5A, false)),
        "0" => Some((0x30, false)),
        "1" => Some((0x31, false)),
        "2" => Some((0x32, false)),
        "3" => Some((0x33, false)),
        "4" => Some((0x34, false)),
        "space" => Some((VK_SPACE, false)),
        "pgup" => Some((0x21, true)),
        "pgdn" => Some((0x22, true)),
        "comma" => Some((0xBC, false)),
        "period" => Some((0xBE, false)),
        "semicolon" => Some((0xBA, false)),
        "f3" => Some((0x72, false)),
        "f4" => Some((0x73, false)),
        "f7" => Some((0x76, false)),
        "f8" => Some((0x77, false)),
        "f9" => Some((0x78, false)),
        "f10" => Some((0x79, false)),
        "f11" => Some((0x7A, false)),
        "num4" => Some((0x64, false)),
        "num7" => Some((0x67, false)),
        _ => None,
    }
}

pub fn send_key(vk: u16, extended: bool, down: bool) {
    unsafe {
        let scan = MapVirtualKeyW(vk as u32, MAPVK_VK_TO_VSC) as u16;
        let mut flags = KEYEVENTF_SCANCODE;
        if extended {
            flags |= KEYEVENTF_EXTENDEDKEY;
        }
        if !down {
            flags |= KEYEVENTF_KEYUP;
        }
        let input = INPUT {
            r#type: INPUT_KEYBOARD,
            Anonymous: INPUT_0 {
                ki: KEYBDINPUT {
                    wVk: 0,
                    wScan: scan,
                    dwFlags: flags,
                    time: 0,
                    dwExtraInfo: 0,
                },
            },
        };
        SendInput(1, &input, size_of::<INPUT>() as i32);
    }
}

pub fn move_mouse_rel(dx: i32, dy: i32) {
    if dx == 0 && dy == 0 {
        return;
    }
    unsafe {
        let input = INPUT {
            r#type: INPUT_MOUSE,
            Anonymous: INPUT_0 {
                mi: MOUSEINPUT {
                    dx,
                    dy,
                    mouseData: 0,
                    dwFlags: MOUSEEVENTF_MOVE,
                    time: 0,
                    dwExtraInfo: 0,
                },
            },
        };
        SendInput(1, &input, size_of::<INPUT>() as i32);
    }
}

pub struct HeldKeys {
    pressed: HashSet<String>,
}

impl HeldKeys {
    pub fn new() -> Self {
        Self {
            pressed: HashSet::new(),
        }
    }

    pub fn set_state(&mut self, key: &str, should_press: bool) {
        let Some((vk, ext)) = key_name_to_vk(key) else {
            return;
        };
        if should_press && !self.pressed.contains(key) {
            send_key(vk, ext, true);
            self.pressed.insert(key.to_string());
        } else if !should_press && self.pressed.contains(key) {
            send_key(vk, ext, false);
            self.pressed.remove(key);
        }
    }

    pub fn release_all(&mut self) {
        for key in self.pressed.drain() {
            if let Some((vk, ext)) = key_name_to_vk(&key) {
                send_key(vk, ext, false);
            }
        }
    }
}

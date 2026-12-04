use std::collections::HashSet;
use std::mem::size_of;
use windows_sys::Win32::UI::Input::KeyboardAndMouse::{
    MapVirtualKeyW, SendInput, INPUT, INPUT_0, INPUT_KEYBOARD, INPUT_MOUSE, KEYBDINPUT,
    KEYEVENTF_KEYUP, KEYEVENTF_SCANCODE, MAPVK_VK_TO_VSC, MOUSEEVENTF_MOVE, MOUSEINPUT,
    VK_SPACE,
};

fn key_name_to_vk(name: &str) -> Option<u16> {
    match name {
        "a" | "A" => Some(0x41),
        "d" | "D" => Some(0x44),
        "e" | "E" => Some(0x45),
        "l" | "L" => Some(0x4C),
        "p" | "P" => Some(0x50),
        "q" | "Q" => Some(0x51),
        "r" | "R" => Some(0x52),
        "w" | "W" => Some(0x57),
        "1" => Some(0x31),
        "2" => Some(0x32),
        "space" => Some(VK_SPACE),
        _ => None,
    }
}

pub fn send_key(vk: u16, down: bool) {
    unsafe {
        let scan = MapVirtualKeyW(vk as u32, MAPVK_VK_TO_VSC) as u16;
        let flags = KEYEVENTF_SCANCODE | if down { 0 } else { KEYEVENTF_KEYUP };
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
        let Some(vk) = key_name_to_vk(key) else {
            return;
        };
        if should_press && !self.pressed.contains(key) {
            send_key(vk, true);
            self.pressed.insert(key.to_string());
        } else if !should_press && self.pressed.contains(key) {
            send_key(vk, false);
            self.pressed.remove(key);
        }
    }

    pub fn release_all(&mut self) {
        for key in self.pressed.drain() {
            if let Some(vk) = key_name_to_vk(&key) {
                send_key(vk, false);
            }
        }
    }
}

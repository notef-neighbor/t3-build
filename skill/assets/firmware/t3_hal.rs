//! t3_hal.rs - Zero-dependency Rust hardware abstraction layer for T3 Build Firmware HIL.
//!
//! Speaks the exact same line-delimited JSON tick protocol as `t3_hal.h`, including real OS-level
//! process replacement (`CommandExt::exec`) on MCU reset or `ngspice` 3.3 V brownout (< 3.0 V).

#![allow(dead_code)]

use std::env;
use std::io::{self, Read, Write};
use std::process::Command;

pub const T3_TFT_W: i32 = 240;
pub const T3_TFT_H: i32 = 160;
pub const T3_BROWNOUT_V: f64 = 3.0;

pub const PIN_BTN_A: usize = 4;
pub const PIN_BTN_B: usize = 5;
pub const PIN_BTN_ACT: usize = 6;
pub const PIN_BACKLIGHT: usize = 10;
pub const PIN_MOTOR_PWM: usize = 18;
pub const PIN_SPEAKER: usize = 19;
pub const PIN_WIFI_TX: usize = 20;
pub const PIN_LED_R: usize = 21;
pub const PIN_LED_G: usize = 22;
pub const PIN_LED_B: usize = 23;
pub const T3_PIN_COUNT: usize = 40;

pub const HIGH: i32 = 1;
pub const LOW: i32 = 0;
pub const INPUT: u8 = 0;
pub const OUTPUT: u8 = 1;
pub const INPUT_PULLUP: u8 = 2;

const T3_SERIAL_LIMIT: usize = 32;
const T3_SPLASH_MS: f64 = 1500.0;

pub fn constrain_i32(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo { lo } else if v > hi { hi } else { v }
}

pub fn constrain_f64(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo { lo } else if v > hi { hi } else { v }
}

pub fn map_range(v: i64, a0: i64, a1: i64, b0: i64, b1: i64) -> i64 {
    if a1 == a0 {
        b0
    } else {
        (v - a0) * (b1 - b0) / (a1 - a0) + b0
    }
}

pub fn t3_rgb565(rgb: u32) -> u16 {
    (((rgb >> 8) & 0xF800) | ((rgb >> 5) & 0x07E0) | ((rgb >> 3) & 0x001F)) as u16
}

/// 5 x 7 ASCII font (chars 32..=126), one byte per column, bit 0 at top.
const FONT: [[u8; 5]; 95] = [
    [0x00,0x00,0x00,0x00,0x00],[0x00,0x00,0x5F,0x00,0x00],[0x00,0x07,0x00,0x07,0x00],[0x14,0x7F,0x14,0x7F,0x14],
    [0x24,0x2A,0x7F,0x2A,0x12],[0x23,0x13,0x08,0x64,0x62],[0x36,0x49,0x55,0x22,0x50],[0x00,0x05,0x03,0x00,0x00],
    [0x00,0x1C,0x22,0x41,0x00],[0x00,0x41,0x22,0x1C,0x00],[0x14,0x08,0x3E,0x08,0x14],[0x08,0x08,0x3E,0x08,0x08],
    [0x00,0x50,0x30,0x00,0x00],[0x08,0x08,0x08,0x08,0x08],[0x00,0x60,0x60,0x00,0x00],[0x20,0x10,0x08,0x04,0x02],
    [0x3E,0x51,0x49,0x45,0x3E],[0x00,0x42,0x7F,0x40,0x00],[0x42,0x61,0x51,0x49,0x46],[0x21,0x41,0x45,0x4B,0x31],
    [0x18,0x14,0x12,0x7F,0x10],[0x27,0x45,0x45,0x45,0x39],[0x3C,0x4A,0x49,0x49,0x30],[0x01,0x71,0x09,0x05,0x03],
    [0x36,0x49,0x49,0x49,0x36],[0x06,0x49,0x49,0x29,0x1E],[0x00,0x36,0x36,0x00,0x00],[0x00,0x56,0x36,0x00,0x00],
    [0x08,0x14,0x22,0x41,0x00],[0x14,0x14,0x14,0x14,0x14],[0x00,0x41,0x22,0x14,0x08],[0x02,0x01,0x51,0x09,0x06],
    [0x32,0x49,0x79,0x41,0x3E],[0x7E,0x11,0x11,0x11,0x7E],[0x7F,0x49,0x49,0x49,0x36],[0x3E,0x41,0x41,0x41,0x22],
    [0x7F,0x41,0x41,0x22,0x1C],[0x7F,0x49,0x49,0x49,0x41],[0x7F,0x09,0x09,0x09,0x01],[0x3E,0x41,0x49,0x49,0x7A],
    [0x7F,0x08,0x08,0x08,0x7F],[0x00,0x41,0x7F,0x41,0x00],[0x20,0x40,0x41,0x3F,0x01],[0x7F,0x08,0x14,0x22,0x41],
    [0x7F,0x40,0x40,0x40,0x40],[0x7F,0x02,0x0C,0x02,0x7F],[0x7F,0x04,0x08,0x10,0x7F],[0x3E,0x41,0x41,0x41,0x3E],
    [0x7F,0x09,0x09,0x09,0x06],[0x3E,0x41,0x51,0x21,0x5E],[0x7F,0x09,0x19,0x29,0x46],[0x46,0x49,0x49,0x49,0x31],
    [0x01,0x01,0x7F,0x01,0x01],[0x3F,0x40,0x40,0x40,0x3F],[0x1F,0x20,0x40,0x20,0x1F],[0x3F,0x40,0x38,0x40,0x3F],
    [0x63,0x14,0x08,0x14,0x63],[0x07,0x08,0x70,0x08,0x07],[0x61,0x51,0x49,0x45,0x43],[0x00,0x7F,0x41,0x41,0x00],
    [0x02,0x04,0x08,0x10,0x20],[0x00,0x41,0x41,0x7F,0x00],[0x04,0x02,0x01,0x02,0x04],[0x40,0x40,0x40,0x40,0x40],
    [0x00,0x01,0x02,0x04,0x00],[0x20,0x54,0x54,0x54,0x78],[0x7F,0x48,0x44,0x44,0x38],[0x38,0x44,0x44,0x44,0x20],
    [0x38,0x44,0x44,0x48,0x7F],[0x38,0x54,0x54,0x54,0x18],[0x08,0x7E,0x09,0x01,0x02],[0x0C,0x52,0x52,0x52,0x3E],
    [0x7F,0x08,0x04,0x04,0x78],[0x00,0x44,0x7D,0x40,0x00],[0x20,0x40,0x44,0x3D,0x00],[0x7F,0x10,0x28,0x44,0x00],
    [0x00,0x41,0x7F,0x40,0x00],[0x7C,0x04,0x18,0x04,0x78],[0x7C,0x08,0x04,0x04,0x78],[0x38,0x44,0x44,0x44,0x38],
    [0x7C,0x14,0x14,0x14,0x08],[0x08,0x14,0x14,0x18,0x7C],[0x7C,0x08,0x04,0x04,0x08],[0x48,0x54,0x54,0x54,0x20],
    [0x04,0x3F,0x44,0x40,0x20],[0x3C,0x40,0x40,0x20,0x7C],[0x1C,0x20,0x40,0x20,0x1C],[0x3C,0x40,0x30,0x40,0x3C],
    [0x44,0x28,0x10,0x28,0x44],[0x0C,0x50,0x50,0x50,0x3C],[0x44,0x64,0x54,0x4C,0x44],[0x00,0x08,0x36,0x41,0x00],
    [0x00,0x00,0x7F,0x00,0x00],[0x00,0x41,0x36,0x08,0x00],[0x10,0x08,0x08,0x10,0x08],
];

pub struct Hal {
    fb: Vec<u8>,
    duty: [u8; T3_PIN_COUNT],
    mode: [u8; T3_PIN_COUNT],
    button: [bool; 3],
    touch_x: i32,
    touch_y: i32,
    touch_down: bool,
    encoder: i32,
    brownout: bool,
    tone_hz: i32,
    millis: f64,
    rail_v: f64,
    rail_ma: f64,
    boot_count: i32,
    in_setup: bool,
    reason: String,
    serial: Vec<String>,
    serial_partial: String,
    serial_lost: bool,
}

impl Hal {
    fn new(boot_count: i32, reason: String) -> Self {
        Self {
            fb: vec![0u8; (T3_TFT_W * T3_TFT_H * 3) as usize],
            duty: [0; T3_PIN_COUNT],
            mode: [0; T3_PIN_COUNT],
            button: [false; 3],
            touch_x: 0,
            touch_y: 0,
            touch_down: false,
            encoder: 0,
            brownout: false,
            tone_hz: 0,
            millis: 0.0,
            rail_v: 3.28,
            rail_ma: 95.0,
            boot_count,
            in_setup: false,
            reason,
            serial: Vec::new(),
            serial_partial: String::new(),
            serial_lost: false,
        }
    }

    fn button_index(pin: usize) -> Option<usize> {
        match pin {
            PIN_BTN_A => Some(0),
            PIN_BTN_B => Some(1),
            PIN_BTN_ACT => Some(2),
            _ => None,
        }
    }

    pub fn pin_mode(&mut self, pin: usize, mode: u8) {
        if pin < T3_PIN_COUNT {
            self.mode[pin] = mode;
        }
    }

    pub fn digital_read(&self, pin: usize) -> i32 {
        if let Some(b) = Self::button_index(pin) {
            return if self.button[b] { LOW } else { HIGH };
        }
        if pin < T3_PIN_COUNT && self.duty[pin] != 0 { HIGH } else { LOW }
    }

    pub fn analog_write(&mut self, pin: usize, duty255: i32) {
        if pin < T3_PIN_COUNT && Self::button_index(pin).is_none() {
            self.duty[pin] = constrain_i32(duty255, 0, 255) as u8;
        }
    }

    pub fn digital_write(&mut self, pin: usize, val: i32) {
        self.analog_write(pin, if val != 0 { 255 } else { 0 });
    }

    pub fn millis(&self) -> u32 {
        self.millis as u32
    }

    pub fn delay(&mut self, ms: u32) {
        self.millis += ms as f64;
    }

    pub fn touch_read(&self) -> (i32, i32, bool) {
        (self.touch_x, self.touch_y, self.touch_down)
    }

    pub fn encoder_delta(&mut self) -> i32 {
        let d = self.encoder;
        self.encoder = 0;
        d
    }

    pub fn brownout_flag(&self) -> bool {
        self.brownout || (self.in_setup && self.reason == "brownout")
    }

    pub fn boot_count(&self) -> i32 {
        self.boot_count
    }

    pub fn rail_volts(&self) -> f64 {
        self.rail_v
    }

    pub fn rail_ma(&self) -> f64 {
        self.rail_ma
    }

    pub fn buzzer_tone(&mut self, freq_hz: i32, vol_pct: i32) {
        let vol = if freq_hz > 0 { constrain_i32(vol_pct, 0, 100) } else { 0 };
        self.tone_hz = if vol > 0 { constrain_i32(freq_hz, 20, 20000) } else { 0 };
        self.analog_write(PIN_SPEAKER, (vol * 255 + 50) / 100);
    }

    pub fn serial_write(&mut self, s: &str) {
        for ch in s.chars() {
            if self.serial.len() >= T3_SERIAL_LIMIT {
                self.serial_lost = true;
                return;
            }
            if ch == '\n' {
                let line = std::mem::take(&mut self.serial_partial);
                self.serial.push(line);
            } else if ch != '\r' {
                self.serial_partial.push(ch);
                if self.serial_partial.len() >= 159 {
                    let line = std::mem::take(&mut self.serial_partial);
                    self.serial.push(line);
                }
            }
        }
    }

    pub fn serial_print(&mut self, msg: &str) {
        self.serial_write(msg);
        self.serial_write("\n");
    }

    pub fn serial_println(&mut self, msg: &str) {
        self.serial_print(msg);
    }

    /* ---- 240 x 160 RGB24 Display ---- */

    pub fn tft_pixel(&mut self, x: i32, y: i32, rgb: u32) {
        if x < 0 || y < 0 || x >= T3_TFT_W || y >= T3_TFT_H {
            return;
        }
        let idx = ((y * T3_TFT_W + x) * 3) as usize;
        self.fb[idx] = ((rgb >> 16) & 0xFF) as u8;
        self.fb[idx + 1] = ((rgb >> 8) & 0xFF) as u8;
        self.fb[idx + 2] = (rgb & 0xFF) as u8;
    }

    pub fn tft_rect(&mut self, x: i32, y: i32, w: i32, h: i32, rgb: u32) {
        let x0 = x.max(0);
        let y0 = y.max(0);
        let x1 = (x + w).min(T3_TFT_W);
        let y1 = (y + h).min(T3_TFT_H);
        let r = ((rgb >> 16) & 0xFF) as u8;
        let g = ((rgb >> 8) & 0xFF) as u8;
        let b = (rgb & 0xFF) as u8;
        for j in y0..y1 {
            let row = (j * T3_TFT_W) as usize;
            for i in x0..x1 {
                let idx = (row + i as usize) * 3;
                self.fb[idx] = r;
                self.fb[idx + 1] = g;
                self.fb[idx + 2] = b;
            }
        }
    }

    pub fn tft_clear(&mut self, rgb: u32) {
        self.tft_rect(0, 0, T3_TFT_W, T3_TFT_H, rgb);
    }

    pub fn tft_rect_outline(&mut self, x: i32, y: i32, w: i32, h: i32, rgb: u32) {
        self.tft_rect(x, y, w, 1, rgb);
        self.tft_rect(x, y + h - 1, w, 1, rgb);
        self.tft_rect(x, y, 1, h, rgb);
        self.tft_rect(x + w - 1, y, 1, h, rgb);
    }

    pub fn tft_circle(&mut self, cx: i32, cy: i32, r: i32, rgb: u32) {
        let lim = r * r + r / 2;
        for j in -r..=r {
            for i in -r..=r {
                if i * i + j * j <= lim {
                    self.tft_pixel(cx + i, cy + j, rgb);
                }
            }
        }
    }

    pub fn tft_round_rect(&mut self, x: i32, y: i32, w: i32, h: i32, mut r: i32, rgb: u32) {
        if 2 * r > w { r = w / 2; }
        if 2 * r > h { r = h / 2; }
        for j in 0..h {
            let dy = if j < r { r - j } else if j >= h - r { j - (h - r - 1) } else { 0 };
            let mut cut = 0;
            while dy != 0 && cut < r && (r - cut) * (r - cut) + dy * dy > r * r + r / 2 {
                cut += 1;
            }
            self.tft_rect(x + cut, y + j, w - 2 * cut, 1, rgb);
        }
    }

    pub fn tft_line(&mut self, mut x0: i32, mut y0: i32, x1: i32, y1: i32, rgb: u32) {
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        if dx > 4096 || dy < -4096 {
            return;
        }
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        loop {
            self.tft_pixel(x0, y0, rgb);
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy { err += dy; x0 += sx; }
            if e2 <= dx { err += dx; y0 += sy; }
        }
    }

    pub fn tft_text(&mut self, mut x: i32, mut y: i32, s: &str, rgb: u32, scale: i32) {
        let sc = scale.max(1);
        let left = x;
        for b in s.bytes() {
            if b == b'\n' {
                x = left;
                y += 9 * sc;
                continue;
            }
            let c = if (32..=126).contains(&b) { b } else { b'?' };
            let glyph = FONT[(c - 32) as usize];
            for i in 0..5 {
                let col = glyph[i];
                for j in 0..7 {
                    if (col >> j) & 1 != 0 {
                        self.tft_rect(x + (i as i32) * sc, y + (j as i32) * sc, sc, sc, rgb);
                    }
                }
            }
            x += 6 * sc;
        }
    }

    pub fn tft_text_width(&self, s: &str, scale: i32) -> i32 {
        let n = s.len() as i32;
        if n == 0 { 0 } else { (6 * n - 1) * scale.max(1) }
    }

    fn pct(&self, pin: usize) -> i32 {
        (self.duty[pin] as i32 * 100 + 127) / 255
    }

    fn draw_brownout_splash(&mut self) {
        self.tft_clear(0xC81E1E);
        let mut x = -T3_TFT_H;
        while x < T3_TFT_W {
            for k in 0..8 {
                self.tft_line(x + k, 11, x + k + 11, 0, 0x2A0606);
                self.tft_line(x + k, 159, x + k + 11, 148, 0x2A0606);
            }
            x += 16;
        }
        let t1 = "BROWNOUT RESET";
        self.tft_text((T3_TFT_W - self.tft_text_width(t1, 2)) / 2, 34, t1, 0xFFFFFF, 2);
        let t2 = "(V<3.0V)!";
        self.tft_text((T3_TFT_W - self.tft_text_width(t2, 2)) / 2, 56, t2, 0xFFD9A0, 2);
        let s1 = format!("RAIL {:.2} V   {:.0} mA", self.rail_v, self.rail_ma);
        self.tft_text((T3_TFT_W - self.tft_text_width(&s1, 1)) / 2, 88, &s1, 0xFFFFFF, 1);
        let s2 = format!("BOOT #{}  LOADS SHED", self.boot_count);
        self.tft_text((T3_TFT_W - self.tft_text_width(&s2, 1)) / 2, 102, &s2, 0xFFC9C9, 1);
        let done = constrain_f64(self.millis / T3_SPLASH_MS * 160.0, 0.0, 160.0) as i32;
        self.tft_rect(40, 124, 160, 6, 0x6E1010);
        self.tft_rect(40, 124, done, 6, 0xFFFFFF);
    }

    fn emit(&mut self, out: &mut io::StdoutLock<'_>, held: bool) -> io::Result<()> {
        let b64 = encode_base64(&self.fb);
        let speaker_hz = if self.duty[PIN_SPEAKER] != 0 {
            if self.tone_hz != 0 { self.tone_hz } else { 1000 }
        } else {
            0
        };
        let mut s = String::with_capacity(b64.len() + 512);
        s.push_str(&format!(
            "{{\"ok\":true,\"uptimeMs\":{:.0},\"bootCount\":{},\"resetReason\":\"{}\",\"brownoutReset\":{},\"gpio\":{{\"btn_a\":{},\"btn_b\":{},\"btn_action\":{},\"led\":[{},{},{}],\"backlightPct\":{},\"motorPwmPct\":{},\"speakerPct\":{},\"speakerHz\":{},\"wifiTx\":{}}},\"serial\":[",
            self.millis,
            self.boot_count,
            self.reason,
            if held { "true" } else { "false" },
            self.digital_read(PIN_BTN_A),
            self.digital_read(PIN_BTN_B),
            self.digital_read(PIN_BTN_ACT),
            self.duty[PIN_LED_R],
            self.duty[PIN_LED_G],
            self.duty[PIN_LED_B],
            self.pct(PIN_BACKLIGHT),
            self.pct(PIN_MOTOR_PWM),
            self.pct(PIN_SPEAKER),
            speaker_hz,
            if self.duty[PIN_WIFI_TX] != 0 { "true" } else { "false" }
        ));
        for (i, line) in self.serial.iter().enumerate() {
            if i > 0 { s.push(','); }
            s.push('"');
            for ch in line.chars() {
                match ch {
                    '"' => s.push_str("\\\""),
                    '\\' => s.push_str("\\\\"),
                    c if (c as u32) < 32 => s.push_str(&format!("\\u{:04x}", c as u32)),
                    c => s.push(c),
                }
            }
            s.push('"');
        }
        if self.serial_lost {
            if !self.serial.is_empty() { s.push(','); }
            s.push_str("\"[serial buffer full, output lost]\"");
        }
        s.push_str(&format!(
            "],\"screenW\":{},\"screenH\":{},\"screenB64\":\"{}\"}}\n",
            T3_TFT_W, T3_TFT_H, b64
        ));
        out.write_all(s.as_bytes())?;
        out.flush()?;
        self.serial.clear();
        self.serial_lost = false;
        Ok(())
    }
}

pub trait Firmware {
    fn setup(&mut self, hal: &mut Hal);
    fn tick(&mut self, hal: &mut Hal);
}

struct FnFirmware {
    setup_fn: fn(&mut Hal),
    loop_fn: fn(&mut Hal),
}

impl Firmware for FnFirmware {
    fn setup(&mut self, hal: &mut Hal) { (self.setup_fn)(hal); }
    fn tick(&mut self, hal: &mut Hal) { (self.loop_fn)(hal); }
}

pub fn run_fns(setup_fn: fn(&mut Hal), loop_fn: fn(&mut Hal)) {
    run(FnFirmware { setup_fn, loop_fn });
}

fn encode_base64(bytes: &[u8]) -> String {
    const LUT: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = Vec::with_capacity((bytes.len() + 2) / 3 * 4);
    let mut i = 0;
    while i + 2 < bytes.len() {
        let v = ((bytes[i] as u32) << 16) | ((bytes[i + 1] as u32) << 8) | (bytes[i + 2] as u32);
        out.push(LUT[((v >> 18) & 63) as usize]);
        out.push(LUT[((v >> 12) & 63) as usize]);
        out.push(LUT[((v >> 6) & 63) as usize]);
        out.push(LUT[(v & 63) as usize]);
        i += 3;
    }
    if i < bytes.len() {
        let b0 = bytes[i] as u32;
        let b1 = if i + 1 < bytes.len() { bytes[i + 1] as u32 } else { 0 };
        let v = (b0 << 16) | (b1 << 8);
        out.push(LUT[((v >> 18) & 63) as usize]);
        out.push(LUT[((v >> 12) & 63) as usize]);
        out.push(if i + 1 < bytes.len() { LUT[((v >> 6) & 63) as usize] } else { b'=' });
        out.push(b'=');
    }
    String::from_utf8(out).unwrap_or_default()
}

fn json_num(line: &str, key: &str, fallback: f64) -> f64 {
    let needle = format!("\"{}\":", key);
    let Some(pos) = line.find(&needle) else { return fallback; };
    let rest = line[pos + needle.len()..].trim_start();
    if rest.starts_with("true") { return 1.0; }
    if rest.starts_with("false") { return 0.0; }
    let end = rest
        .find(|c: char| !matches!(c, '0'..='9' | '-' | '+' | '.' | 'e' | 'E'))
        .unwrap_or(rest.len());
    rest[..end].parse::<f64>().ok().filter(|v| v.is_finite()).unwrap_or(fallback)
}

/// Unbuffered line reader so a process-replacing `exec()` never loses bytes read ahead.
fn read_line_unbuffered(stdin: &mut io::StdinLock<'_>) -> io::Result<Option<String>> {
    let mut buf = Vec::with_capacity(256);
    let mut byte = [0u8; 1];
    loop {
        match stdin.read(&mut byte) {
            Ok(0) => {
                if buf.is_empty() { return Ok(None); }
                break;
            }
            Ok(_) => {
                if byte[0] == b'\n' { break; }
                if byte[0] != b'\r' { buf.push(byte[0]); }
                if buf.len() > 16384 { break; }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(Some(String::from_utf8_lossy(&buf).into_owned()))
}

fn exec_restart(boot_count: i32, reason: &str, tick_line: &str) -> ! {
    let exe = env::current_exe().unwrap_or_else(|_| env::args_os().next().unwrap().into());
    let mut cmd = Command::new(exe);
    cmd.env("T3_HAL_BOOTS", boot_count.to_string())
        .env("T3_HAL_REASON", reason)
        .env("T3_HAL_TICK", tick_line);
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        let _ = cmd.exec();
    }
    std::process::exit(3);
}

pub fn run<F: Firmware>(mut app: F) {
    let boot_count = env::var("T3_HAL_BOOTS").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
    let reason = env::var("T3_HAL_REASON").unwrap_or_else(|_| "poweron".to_string());
    let first_tick = env::var("T3_HAL_TICK").ok();

    let mut hal = Hal::new(boot_count, reason.clone());
    hal.serial_println(&format!("[boot] #{} reset reason: {} (rustc)", boot_count, reason));

    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut in_lock = stdin.lock();
    let mut out_lock = stdout.lock();

    let mut held = reason == "brownout";
    let mut ready = false;
    let mut fresh = first_tick.is_some();

    loop {
        let line = if fresh {
            first_tick.clone().unwrap_or_default()
        } else {
            match read_line_unbuffered(&mut in_lock) {
                Ok(Some(l)) => l,
                _ => return,
            }
        };
        let line = line.trim();
        if line.is_empty() {
            fresh = false;
            continue;
        }

        let brownout = json_num(line, "brownout", 0.0) != 0.0;
        if !fresh && (json_num(line, "reset", 0.0) != 0.0 || (brownout && !held)) {
            exec_restart(hal.boot_count + 1, if brownout { "brownout" } else { "reset" }, line);
        }
        fresh = false;

        hal.button[0] = json_num(line, "btn_a", 0.0) != 0.0;
        hal.button[1] = json_num(line, "btn_b", 0.0) != 0.0;
        hal.button[2] = json_num(line, "btn_action", 0.0) != 0.0;
        hal.touch_x = constrain_i32(json_num(line, "x", hal.touch_x as f64) as i32, 0, T3_TFT_W - 1);
        hal.touch_y = constrain_i32(json_num(line, "y", hal.touch_y as f64) as i32, 0, T3_TFT_H - 1);
        hal.touch_down = json_num(line, "down", 0.0) != 0.0;
        hal.encoder = constrain_i32(hal.encoder + json_num(line, "encoderDelta", 0.0) as i32, -1000, 1000);
        hal.brownout = brownout;
        hal.rail_v = json_num(line, "v3v3", 3.28);
        hal.rail_ma = json_num(line, "totalMa", 95.0);
        hal.millis += constrain_f64(json_num(line, "dtMs", 50.0), 0.0, 1000.0);

        if held && (brownout || hal.millis < T3_SPLASH_MS) {
            hal.encoder = 0;
            hal.draw_brownout_splash();
            hal.analog_write(PIN_BACKLIGHT, 102);
            if hal.emit(&mut out_lock, true).is_err() { return; }
            continue;
        }
        if held {
            hal.analog_write(PIN_BACKLIGHT, 0);
        }
        held = false;
        if !ready {
            ready = true;
            hal.in_setup = true;
            app.setup(&mut hal);
            hal.in_setup = false;
        }
        app.tick(&mut hal);
        if hal.emit(&mut out_lock, false).is_err() { return; }
    }
}

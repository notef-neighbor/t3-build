// T3 Pocket Controller - starter Rust firmware (zero-crate, compiled natively by rustc).
//
// Three pages on the 240 x 160 touchscreen: CONTROL, IO TEST, and POWER.
// Tap tabs directly on the 3D screen or press physical keys (A = prev, B = next, ACT = action).

const BG: u32 = 0x101214;
const PANEL: u32 = 0x1C2024;
const LINE: u32 = 0x343A40;
const SAND: u32 = 0xECE9E0;
const MUTED: u32 = 0x8E959C;
const TERRACOTTA: u32 = 0xD97757;
const TEAL: u32 = 0x3FBFAD;
const AMBER: u32 = 0xF2A93B;
const RED: u32 = 0xE5484D;
const RUST_ORANGE: u32 = 0xEA6A3A;

const HISTORY: usize = 72;
const FLASH_MS: u32 = 720;
const NOTICE_MS: u32 = 4000;

#[derive(Clone, Copy)]
struct RectBox { x: i32, y: i32, w: i32, h: i32 }

const SLIDERS: [RectBox; 2] = [
    RectBox { x: 12, y: 38, w: 216, h: 18 },
    RectBox { x: 12, y: 72, w: 216, h: 18 },
];
const LED_BTN: RectBox = RectBox { x: 12, y: 97, w: 104, h: 24 };
const BEEP_BTN: RectBox = RectBox { x: 124, y: 97, w: 104, h: 24 };
const PAD: RectBox = RectBox { x: 8, y: 66, w: 224, h: 88 };
const LOAD_BTN: [RectBox; 4] = [
    RectBox { x: 8, y: 28, w: 109, h: 24 },
    RectBox { x: 123, y: 28, w: 109, h: 24 },
    RectBox { x: 8, y: 56, w: 109, h: 24 },
    RectBox { x: 123, y: 56, w: 109, h: 24 },
];
const LOAD_NAME: [&str; 4] = ["Wi-Fi TX Burst", "Speaker 100%", "Backlight 100%", "Motor 80%"];
const KEY_PINS: [usize; 3] = [PIN_BTN_A, PIN_BTN_B, PIN_BTN_ACT];

struct PocketApp {
    page: usize,
    backlight: i32,
    motor: i32,
    led_on: bool,
    load_on: [bool; 4],
    key_down: [bool; 3],
    key_count: [i32; 3],
    dial: i32,
    touch_x: i32,
    touch_y: i32,
    touch_down: bool,
    touched: bool,
    drag: i32,
    focus: usize,
    beep_until: u32,
    flash_until: u32,
    notice_until: u32,
    sampled_at: u32,
    history: [f64; HISTORY],
    samples: usize,
}

impl Default for PocketApp {
    fn default() -> Self {
        Self {
            page: 0,
            backlight: 80,
            motor: 0,
            led_on: true,
            load_on: [false; 4],
            key_down: [false; 3],
            key_count: [0; 3],
            dial: 0,
            touch_x: 0,
            touch_y: 0,
            touch_down: false,
            touched: false,
            drag: -1,
            focus: 1,
            beep_until: 0,
            flash_until: 0,
            notice_until: 0,
            sampled_at: 0,
            history: [3.28; HISTORY],
            samples: 0,
        }
    }
}

impl PocketApp {
    fn inside(&self, b: RectBox, margin: i32) -> bool {
        self.touch_x >= b.x - margin
            && self.touch_x < b.x + b.w + margin
            && self.touch_y >= b.y - margin
            && self.touch_y < b.y + b.h + margin
    }

    fn center_text(hal: &mut Hal, b: RectBox, s: &str, rgb: u32, scale: i32) {
        let x = b.x + (b.w - hal.tft_text_width(s, scale) + 1) / 2;
        let y = b.y + (b.h - 7 * scale + 1) / 2;
        hal.tft_text(x, y, s, rgb, scale);
    }

    fn go_to(&mut self, hal: &mut Hal, next: i32) {
        self.page = ((next + 3) % 3) as usize;
        self.drag = -1;
        hal.serial_println(&format!("[rust] page {}", self.page));
    }

    fn set_slider(&mut self, which: usize, percent: i32) {
        if which == 0 {
            self.backlight = constrain_i32(percent, 10, 100);
        } else {
            self.motor = constrain_i32(percent, 0, 100);
        }
        self.focus = which;
    }

    fn drag_slider(&mut self) {
        let w = self.drag as usize;
        let b = SLIDERS[w];
        let low = if w == 0 { 10 } else { 0 };
        let along = constrain_i32(self.touch_x - b.x, 0, b.w - 1);
        let pct = low + (along * (100 - low) + (b.w - 1) / 2) / (b.w - 1);
        self.set_slider(w, pct);
    }

    fn read_keys(&mut self, hal: &mut Hal) {
        for i in 0..3 {
            let down = hal.digital_read(KEY_PINS[i]) == LOW;
            let pressed = down && !self.key_down[i];
            self.key_down[i] = down;
            if !pressed { continue; }
            self.key_count[i] += 1;
            if i == 0 {
                self.go_to(hal, self.page as i32 - 1);
            } else if i == 1 {
                self.go_to(hal, self.page as i32 + 1);
            } else if self.page == 0 {
                self.led_on = !self.led_on;
                hal.serial_println(&format!("[rust] led {}", if self.led_on { "on" } else { "off" }));
            } else if self.page == 2 {
                self.load_on[0] = !self.load_on[0];
                hal.serial_println(&format!("[rust] {} {}", LOAD_NAME[0], if self.load_on[0] { "on" } else { "off" }));
            } else {
                self.flash_until = hal.millis() + FLASH_MS;
                hal.serial_println("[rust] ACT chirp");
            }
        }
    }

    fn read_dial(&mut self, hal: &mut Hal) {
        let turned = hal.encoder_delta();
        if turned == 0 { return; }
        self.dial += turned;
        if self.page == 0 {
            let cur = if self.focus == 1 { self.motor } else { self.backlight };
            self.set_slider(self.focus, cur + 5 * turned);
        }
        hal.serial_println(&format!("[rust] dial {:+} = {}", turned, self.dial));
    }

    fn read_touch(&mut self, hal: &mut Hal) {
        let was = self.touch_down;
        let (x, y, down) = hal.touch_read();
        self.touch_x = x;
        self.touch_y = y;
        self.touch_down = down;
        if !down { self.drag = -1; return; }
        self.touched = true;
        if self.drag >= 0 { self.drag_slider(); return; }
        if was { return; }
        if y < 24 { self.go_to(hal, x / 80); return; }
        if self.page == 0 {
            for i in 0..2 {
                if self.inside(SLIDERS[i], 4) {
                    self.drag = i as i32;
                    self.drag_slider();
                    return;
                }
            }
            if self.inside(LED_BTN, 1) {
                self.led_on = !self.led_on;
                hal.serial_println(&format!("[rust] led {}", if self.led_on { "on" } else { "off" }));
            } else if self.inside(BEEP_BTN, 1) {
                self.beep_until = hal.millis() + 180;
                hal.serial_println("[rust] beep");
            }
        } else if self.page == 2 {
            for i in 0..4 {
                if self.inside(LOAD_BTN[i], 1) {
                    self.load_on[i] = !self.load_on[i];
                    hal.serial_println(&format!(
                        "[rust] {} {}, rail {:.2} V",
                        LOAD_NAME[i],
                        if self.load_on[i] { "on" } else { "off" },
                        hal.rail_volts()
                    ));
                }
            }
        }
    }

    fn drive_outputs(&self, hal: &mut Hal) {
        let now = hal.millis();
        let mut rgb: u32 = if self.led_on { TEAL } else { 0 };
        let mut hz = 0;
        let mut vol = 0;
        if self.load_on[1] { hz = 440; vol = 100; }
        if now < self.beep_until { hz = 1320; vol = 60; }
        if now < self.flash_until {
            let left = self.flash_until - now;
            rgb = if (left / 120) % 2 != 0 { 0x00D8FF } else { 0xFFA000 };
            hz = if left > FLASH_MS / 2 { 1760 } else { 2640 };
            vol = if left > FLASH_MS / 4 { 60 } else { 0 };
        }
        hal.analog_write(PIN_LED_R, ((rgb >> 16) & 255) as i32);
        hal.analog_write(PIN_LED_G, ((rgb >> 8) & 255) as i32);
        hal.analog_write(PIN_LED_B, (rgb & 255) as i32);
        hal.buzzer_tone(hz, vol);
        let bl = if self.load_on[2] { 100 } else { self.backlight };
        let mt = if self.load_on[3] { 80 } else { self.motor };
        hal.analog_write(PIN_BACKLIGHT, (bl * 255 + 50) / 100);
        hal.analog_write(PIN_MOTOR_PWM, (mt * 255 + 50) / 100);
        hal.digital_write(PIN_WIFI_TX, if self.load_on[0] { 1 } else { 0 });
    }

    fn rail_color(v: f64) -> u32 {
        if v < T3_BROWNOUT_V { RED } else if v < 3.15 { AMBER } else { TEAL }
    }

    fn draw_tabs(&self, hal: &mut Hal) {
        const NAMES: [&str; 3] = ["CONTROL", "IO TEST", "POWER"];
        hal.tft_rect(0, 0, T3_TFT_W, 22, PANEL);
        for i in 0..3 {
            let tab = RectBox { x: (i as i32) * 80, y: 0, w: 80, h: 20 };
            if i == self.page {
                hal.tft_round_rect(tab.x + 4, 3, 72, 16, 5, TERRACOTTA);
            }
            Self::center_text(hal, tab, NAMES[i], if i == self.page { 0xFFFFFF } else { MUTED }, 1);
        }
    }

    fn draw_button(hal: &mut Hal, b: RectBox, name: &str, on: bool, rgb: u32) {
        hal.tft_round_rect(b.x, b.y, b.w, b.h, 6, if on { rgb } else { LINE });
        if !on {
            hal.tft_round_rect(b.x + 1, b.y + 1, b.w - 2, b.h - 2, 5, PANEL);
        }
        Self::center_text(hal, b, name, if on { BG } else { SAND }, 1);
    }

    fn draw_slider(&self, hal: &mut Hal, which: usize, name: &str, percent: i32, rgb: u32) {
        let b = SLIDERS[which];
        let low = if which == 0 { 10 } else { 0 };
        let knob = b.x + 8 + (b.w - 16) * (percent - low) / (100 - low);
        let val = format!("{}%", percent);
        hal.tft_text(b.x, b.y - 10, name, if self.focus == which { SAND } else { MUTED }, 1);
        hal.tft_text(b.x + b.w - hal.tft_text_width(&val, 1), b.y - 10, &val, rgb, 1);
        hal.tft_round_rect(b.x, b.y, b.w, b.h, 6, PANEL);
        hal.tft_round_rect(b.x, b.y, knob + 8 - b.x, b.h, 6, rgb);
        hal.tft_circle(knob, b.y + b.h / 2, 7, 0xFFFFFF);
    }

    fn draw_control(&self, hal: &mut Hal) {
        self.draw_slider(hal, 0, "BACKLIGHT", self.backlight, AMBER);
        self.draw_slider(hal, 1, "MOTOR PWM", self.motor, TERRACOTTA);
        Self::draw_button(hal, LED_BTN, "[ LED TOGGLE ]", self.led_on, TEAL);
        Self::draw_button(hal, BEEP_BTN, "[ BEEP ]", hal.millis() < self.beep_until, AMBER);

        hal.tft_text(12, 130, "3.3V RAIL", MUTED, 1);
        let rv = format!("{:.2} V", hal.rail_volts());
        hal.tft_text(12, 141, &rv, Self::rail_color(hal.rail_volts()), 2);

        hal.tft_text(124, 130, "CURRENT", MUTED, 1);
        hal.tft_round_rect(182, 128, 46, 11, 3, RUST_ORANGE);
        hal.tft_text(192, 130, "RUST", 0xFFFFFF, 1);
        let ma = format!("{:.0} mA", hal.rail_ma());
        hal.tft_text(124, 141, &ma, SAND, 2);
    }

    fn draw_io(&self, hal: &mut Hal) {
        const NAMES: [&str; 3] = ["BTN_A", "BTN_B", "BTN_ACT"];
        for i in 0..4 {
            let b = RectBox { x: 8 + (i as i32) * 57, y: 28, w: 53, h: 32 };
            let on = i < 3 && self.key_down[i];
            hal.tft_round_rect(b.x, b.y, b.w, b.h, 5, if on { TERRACOTTA } else { PANEL });
            let top = RectBox { x: b.x, y: b.y + 3, w: b.w, h: 9 };
            let low = RectBox { x: b.x, y: b.y + 13, w: b.w, h: 17 };
            Self::center_text(hal, top, if i < 3 { NAMES[i] } else { "DIAL" }, if on { 0xFFFFFF } else { MUTED }, 1);
            let txt = if i < 3 { format!("{}", self.key_count[i] % 1000) } else { format!("{:+}", constrain_i32(self.dial, -99, 99)) };
            Self::center_text(hal, low, &txt, SAND, 2);
        }
        hal.tft_rect(PAD.x, PAD.y, PAD.w, PAD.h, PANEL);
        let mut gx = PAD.x + 16;
        while gx < PAD.x + PAD.w { hal.tft_rect(gx, PAD.y, 1, PAD.h, 0x262B30); gx += 16; }
        let mut gy = PAD.y + 16;
        while gy < PAD.y + PAD.h { hal.tft_rect(PAD.x, gy, PAD.w, 1, 0x262B30); gy += 16; }
        hal.tft_rect_outline(PAD.x, PAD.y, PAD.w, PAD.h, LINE);
        if !self.touched {
            Self::center_text(hal, PAD, "TOUCH THE GLASS (RUST)", MUTED, 1);
            return;
        }
        let rgb = if self.touch_down { AMBER } else { MUTED };
        hal.tft_line(0, self.touch_y, T3_TFT_W - 1, self.touch_y, rgb);
        hal.tft_line(self.touch_x, 22, self.touch_x, T3_TFT_H - 1, rgb);
        hal.tft_circle(self.touch_x, self.touch_y, 5, rgb);
        hal.tft_circle(self.touch_x, self.touch_y, 2, BG);
        let lbl = format!("X {:3}  Y {:3}", self.touch_x, self.touch_y);
        let lx = if self.touch_x < 120 { 150 } else { 14 };
        let ly = if self.touch_y < 110 { 138 } else { 70 };
        hal.tft_rect(lx - 3, ly - 3, hal.tft_text_width(&lbl, 1) + 6, 13, BG);
        hal.tft_text(lx, ly, &lbl, SAND, 1);
    }

    fn volts_y(v: f64) -> i32 {
        150 - (constrain_f64((v - 2.6) / 0.8, 0.0, 1.0) * 40.0) as i32
    }

    fn draw_power(&self, hal: &mut Hal) {
        for i in 0..4 {
            Self::draw_button(hal, LOAD_BTN[i], LOAD_NAME[i], self.load_on[i], AMBER);
        }
        hal.tft_rect(8, 86, 224, 68, PANEL);
        let v_txt = format!("V_3V3 {:.2} V", hal.rail_volts());
        hal.tft_text(14, 92, &v_txt, Self::rail_color(hal.rail_volts()), 1);
        let b_txt = format!("{:.0} mA  BOOT #{}", hal.rail_ma(), hal.boot_count());
        hal.tft_text(226 - hal.tft_text_width(&b_txt, 1), 92, &b_txt, SAND, 1);

        let y30 = Self::volts_y(3.0);
        let mut x = 14;
        while x < 224 { hal.tft_rect(x, y30, 4, 1, RED); x += 8; }
        hal.tft_text(14, y30 - 9, "3.0V BOD", RED, 1);

        if self.samples > 1 {
            let step_x = 208.0 / (HISTORY as f64 - 1.0);
            for i in 1..self.samples {
                let x0 = 14 + ((i - 1) as f64 * step_x) as i32;
                let x1 = 14 + (i as f64 * step_x) as i32;
                hal.tft_line(x0, Self::volts_y(self.history[i - 1]), x1, Self::volts_y(self.history[i]), Self::rail_color(self.history[i]));
            }
        }
        if hal.millis() < self.notice_until {
            let msg = format!("RECOVERED FROM BROWNOUT (BOOT #{})", hal.boot_count());
            hal.tft_rect(8, 138, 224, 16, RED);
            Self::center_text(hal, RectBox { x: 8, y: 138, w: 224, h: 16 }, &msg, 0xFFFFFF, 1);
        }
    }
}

impl Firmware for PocketApp {
    fn setup(&mut self, hal: &mut Hal) {
        for &p in &KEY_PINS { hal.pin_mode(p, INPUT_PULLUP); }
        for p in [PIN_BACKLIGHT, PIN_MOTOR_PWM, PIN_SPEAKER, PIN_WIFI_TX, PIN_LED_R, PIN_LED_G, PIN_LED_B] {
            hal.pin_mode(p, OUTPUT);
        }
        if hal.brownout_flag() {
            self.notice_until = hal.millis() + NOTICE_MS;
            self.page = 2;
            hal.serial_println("[rust] recovered from 3.3V brownout reset");
        }
        hal.serial_println("T3 Pocket Controller Rust HIL ready");
    }

    fn tick(&mut self, hal: &mut Hal) {
        self.read_keys(hal);
        self.read_dial(hal);
        self.read_touch(hal);
        self.drive_outputs(hal);

        if self.samples == 0 || hal.millis().saturating_sub(self.sampled_at) >= 120 {
            self.sampled_at = hal.millis();
            if self.samples < HISTORY {
                self.history[self.samples] = hal.rail_volts();
                self.samples += 1;
            } else {
                self.history.copy_within(1.., 0);
                self.history[HISTORY - 1] = hal.rail_volts();
            }
        }

        hal.tft_clear(BG);
        self.draw_tabs(hal);
        match self.page {
            0 => self.draw_control(hal),
            1 => self.draw_io(hal),
            _ => self.draw_power(hal),
        }
    }
}

fn main() {
    t3_hal::run(PocketApp::default());
}

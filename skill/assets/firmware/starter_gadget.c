/* T3 Pocket Controller - starter firmware.
 *
 * Three pages on the 240 x 160 touchscreen. Tap a tab, or use the keys: A = previous, B = next,
 * ACT = the main action of the page. The dial moves the slider that was touched last.
 */
#include "t3_hal.h"

enum { PAGE_CONTROL, PAGE_IO, PAGE_POWER, PAGES };
enum { LOAD_WIFI, LOAD_SPEAKER, LOAD_BACKLIGHT, LOAD_MOTOR, LOADS };
enum { SLIDER_BACKLIGHT, SLIDER_MOTOR };
enum { KEY_A, KEY_B, KEY_ACT, KEYS };

#define BG 0x101214
#define PANEL 0x1C2024
#define LINE 0x343A40
#define SAND 0xECE9E0
#define MUTED 0x8E959C
#define TERRACOTTA 0xD97757
#define TEAL 0x3FBFAD
#define AMBER 0xF2A93B
#define RED 0xE5484D

#define HISTORY 72
#define FLASH_MS 720
#define NOTICE_MS 4000

typedef struct { int x, y, w, h; } Box;

static const Box SLIDERS[2] = {{12, 38, 216, 18}, {12, 72, 216, 18}};
static const Box LED_BTN = {12, 97, 104, 24}, BEEP_BTN = {124, 97, 104, 24};
static const Box PAD = {8, 66, 224, 88};
static const Box LOAD_BTN[LOADS] = {{8, 28, 109, 24}, {123, 28, 109, 24}, {8, 56, 109, 24}, {123, 56, 109, 24}};
static const char *const LOAD_NAME[LOADS] = {"Wi-Fi TX Burst", "Speaker 100%", "Backlight 100%", "Motor 80%"};
static const int KEY_PIN[KEYS] = {PIN_BTN_A, PIN_BTN_B, PIN_BTN_ACT};

static int page = PAGE_CONTROL;
static int backlight = 80, motor = 0, led_on = 1; /* percent, percent, on/off */
static int load_on[LOADS];
static int key_down[KEYS], key_count[KEYS], dial;
static int touch_x, touch_y, touch_down, touched;
static int drag = -1, focus = SLIDER_MOTOR;
static uint32_t beep_until, flash_until, notice_until, sampled_at;
static float history[HISTORY];
static int samples;

static int inside(Box b, int margin) {
    return touch_x >= b.x - margin && touch_x < b.x + b.w + margin && touch_y >= b.y - margin &&
           touch_y < b.y + b.h + margin;
}

static void center_text(Box b, const char *s, uint32_t rgb, int scale) {
    t3_tft_text(b.x + (b.w - t3_tft_text_width(s, scale) + 1) / 2, b.y + (b.h - 7 * scale + 1) / 2, s, rgb, scale);
}

static void go_to(int next) {
    page = (next + PAGES) % PAGES;
    drag = -1;
    t3_serial_printf("[ui] page %d\n", page);
}

static void beep(void) {
    beep_until = t3_millis() + 180;
    t3_serial_print("[io] beep");
}

static void toggle_led(void) {
    led_on = !led_on;
    t3_serial_printf("[io] led %s\n", led_on ? "on" : "off");
}

static void toggle_load(int i) {
    load_on[i] = !load_on[i];
    t3_serial_printf("[power] %s %s, rail %.2f V\n", LOAD_NAME[i], load_on[i] ? "on" : "off", t3_rail_volts());
}

/* The backlight never goes below 10 %, or the way back would be invisible. */
static void set_slider(int which, int percent) {
    if (which == SLIDER_BACKLIGHT) backlight = constrain(percent, 10, 100);
    else motor = constrain(percent, 0, 100);
    focus = which;
}

static void drag_slider(void) {
    Box b = SLIDERS[drag];
    int low = drag == SLIDER_BACKLIGHT ? 10 : 0;
    int along = constrain(touch_x - b.x, 0, b.w - 1);
    set_slider(drag, low + (along * (100 - low) + (b.w - 1) / 2) / (b.w - 1));
}

/* ---- Input ------------------------------------------------------------------------------------ */

static void read_keys(void) {
    for (int i = 0; i < KEYS; i++) {
        int down = digitalRead(KEY_PIN[i]) == LOW, pressed = down && !key_down[i];
        key_down[i] = down;
        if (!pressed) continue;
        key_count[i]++;
        if (i == KEY_A) go_to(page - 1);
        else if (i == KEY_B) go_to(page + 1);
        else if (page == PAGE_CONTROL) toggle_led();
        else if (page == PAGE_POWER) toggle_load(LOAD_WIFI);
        else {
            flash_until = t3_millis() + FLASH_MS;
            t3_serial_print("[io] ACT chirp");
        }
    }
}

static void read_dial(void) {
    int turned = t3_encoder_delta();
    if (!turned) return;
    dial += turned;
    if (page == PAGE_CONTROL) set_slider(focus, (focus == SLIDER_MOTOR ? motor : backlight) + 5 * turned);
    t3_serial_printf("[io] dial %+d = %d\n", turned, dial);
}

static void read_touch(void) {
    int was = touch_down;
    t3_touch_read(&touch_x, &touch_y, &touch_down);
    if (!touch_down) { drag = -1; return; }
    touched = 1;
    if (drag >= 0) { drag_slider(); return; }
    if (was) return;
    if (touch_y < 24) { go_to(touch_x / 80); return; }
    if (page == PAGE_CONTROL) {
        for (int i = 0; i < 2; i++)
            if (inside(SLIDERS[i], 4)) { drag = i; drag_slider(); return; }
        if (inside(LED_BTN, 1)) toggle_led();
        else if (inside(BEEP_BTN, 1)) beep();
    } else if (page == PAGE_POWER) {
        for (int i = 0; i < LOADS; i++)
            if (inside(LOAD_BTN[i], 1)) toggle_load(i);
    }
}

/* ---- Outputs ---------------------------------------------------------------------------------- */

static void drive_outputs(void) {
    uint32_t now = t3_millis(), rgb = led_on ? TEAL : 0;
    int hz = 0, volume = 0;
    if (load_on[LOAD_SPEAKER]) { hz = 440; volume = 100; }
    if (now < beep_until) { hz = 1320; volume = 60; }
    if (now < flash_until) {
        uint32_t left = flash_until - now;
        rgb = left / 120 % 2 ? 0x00D8FF : 0xFFA000;
        hz = left > FLASH_MS / 2 ? 1760 : 2640;
        volume = left > FLASH_MS / 4 ? 60 : 0;
    }
    analogWrite(PIN_LED_R, rgb >> 16 & 255);
    analogWrite(PIN_LED_G, rgb >> 8 & 255);
    analogWrite(PIN_LED_B, rgb & 255);
    t3_buzzer_tone(hz, volume);
    analogWrite(PIN_BACKLIGHT, ((load_on[LOAD_BACKLIGHT] ? 100 : backlight) * 255 + 50) / 100);
    analogWrite(PIN_MOTOR_PWM, ((load_on[LOAD_MOTOR] ? 80 : motor) * 255 + 50) / 100);
    digitalWrite(PIN_WIFI_TX, load_on[LOAD_WIFI]);
}

/* ---- Pages ------------------------------------------------------------------------------------ */

static uint32_t rail_color(double volts) {
    return volts < T3_BROWNOUT_V ? RED : volts < 3.15 ? AMBER : TEAL;
}

static void draw_tabs(void) {
    static const char *const NAME[PAGES] = {"CONTROL", "IO TEST", "POWER"};
    t3_tft_rect(0, 0, T3_TFT_W, 22, PANEL);
    for (int i = 0; i < PAGES; i++) {
        Box tab = {i * 80, 0, 80, 20};
        if (i == page) t3_tft_round_rect(tab.x + 4, 3, 72, 16, 5, TERRACOTTA);
        center_text(tab, NAME[i], i == page ? 0xFFFFFF : MUTED, 1);
    }
}

static void draw_slider(int which, const char *name, int percent, uint32_t rgb) {
    Box b = SLIDERS[which];
    char value[8];
    int low = which == SLIDER_BACKLIGHT ? 10 : 0;
    int knob = b.x + 8 + (b.w - 16) * (percent - low) / (100 - low);
    snprintf(value, sizeof value, "%d%%", percent);
    t3_tft_text(b.x, b.y - 10, name, focus == which ? SAND : MUTED, 1);
    t3_tft_text(b.x + b.w - t3_tft_text_width(value, 1), b.y - 10, value, rgb, 1);
    t3_tft_round_rect(b.x, b.y, b.w, b.h, 6, PANEL);
    t3_tft_round_rect(b.x, b.y, knob + 8 - b.x, b.h, 6, rgb);
    t3_tft_circle(knob, b.y + b.h / 2, 7, 0xFFFFFF);
}

static void draw_button(Box b, const char *name, int on, uint32_t rgb) {
    t3_tft_round_rect(b.x, b.y, b.w, b.h, 6, on ? rgb : LINE);
    if (!on) t3_tft_round_rect(b.x + 1, b.y + 1, b.w - 2, b.h - 2, 5, PANEL);
    center_text(b, name, on ? BG : SAND, 1);
}

static void draw_control(void) {
    char buf[24];
    draw_slider(SLIDER_BACKLIGHT, "BACKLIGHT", backlight, AMBER);
    draw_slider(SLIDER_MOTOR, "MOTOR PWM", motor, TERRACOTTA);
    draw_button(LED_BTN, "[ LED TOGGLE ]", led_on, TEAL);
    draw_button(BEEP_BTN, "[ BEEP ]", t3_millis() < beep_until, AMBER);

    t3_tft_text(12, 130, "3.3V RAIL", MUTED, 1);
    snprintf(buf, sizeof buf, "%.2f V", t3_rail_volts());
    t3_tft_text(12, 141, buf, rail_color(t3_rail_volts()), 2);
    t3_tft_text(124, 130, "CURRENT DRAW", MUTED, 1);
    snprintf(buf, sizeof buf, "%.0f mA", t3_rail_ma());
    t3_tft_text(124, 141, buf, SAND, 2);
}

static void draw_io(void) {
    static const char *const NAME[KEYS] = {"BTN_A", "BTN_B", "BTN_ACT"};
    char buf[24];
    for (int i = 0; i < 4; i++) {
        Box b = {8 + i * 57, 28, 53, 32};
        int on = i < KEYS && key_down[i];
        t3_tft_round_rect(b.x, b.y, b.w, b.h, 5, on ? TERRACOTTA : PANEL);
        Box top = {b.x, b.y + 3, b.w, 9}, low = {b.x, b.y + 13, b.w, 17};
        center_text(top, i < KEYS ? NAME[i] : "DIAL", on ? 0xFFFFFF : MUTED, 1);
        snprintf(buf, sizeof buf, i < KEYS ? "%d" : "%+d", i < KEYS ? key_count[i] % 1000 : constrain(dial, -99, 99));
        center_text(low, buf, SAND, 2);
    }
    t3_tft_rect(PAD.x, PAD.y, PAD.w, PAD.h, PANEL);
    for (int x = PAD.x + 16; x < PAD.x + PAD.w; x += 16) t3_tft_rect(x, PAD.y, 1, PAD.h, 0x262B30);
    for (int y = PAD.y + 16; y < PAD.y + PAD.h; y += 16) t3_tft_rect(PAD.x, y, PAD.w, 1, 0x262B30);
    t3_tft_rect_outline(PAD.x, PAD.y, PAD.w, PAD.h, LINE);
    if (!touched) {
        center_text(PAD, "TOUCH THE GLASS", MUTED, 1);
        return;
    }
    uint32_t rgb = touch_down ? AMBER : MUTED;
    t3_tft_line(0, touch_y, T3_TFT_W - 1, touch_y, rgb);
    t3_tft_line(touch_x, 22, touch_x, T3_TFT_H - 1, rgb);
    t3_tft_circle(touch_x, touch_y, 5, rgb);
    t3_tft_circle(touch_x, touch_y, 2, BG);
    snprintf(buf, sizeof buf, "X %3d  Y %3d", touch_x, touch_y);
    /* The label sits in the corner away from the finger. */
    int x = touch_x < 120 ? 150 : 14, y = touch_y < 110 ? 138 : 70;
    t3_tft_rect(x - 3, y - 3, t3_tft_text_width(buf, 1) + 6, 13, BG);
    t3_tft_text(x, y, buf, SAND, 1);
}

static int volts_y(double volts) { return 150 - (int)(constrain((volts - 2.6) / 0.8, 0, 1) * 40); }

static void draw_power(void) {
    char buf[40];
    for (int i = 0; i < LOADS; i++) draw_button(LOAD_BTN[i], LOAD_NAME[i], load_on[i], AMBER);

    t3_tft_rect(8, 86, 224, 68, PANEL);
    snprintf(buf, sizeof buf, "V_3V3 %.2f V", t3_rail_volts());
    t3_tft_text(14, 92, buf, rail_color(t3_rail_volts()), 1);
    snprintf(buf, sizeof buf, "%.0f mA  BOOT #%d", t3_rail_ma(), t3_boot_count());
    t3_tft_text(226 - t3_tft_text_width(buf, 1), 92, buf, SAND, 1);
    for (int i = 0; i < samples; i++) {
        int y = volts_y(history[i]);
        t3_tft_rect(12 + (HISTORY - samples + i) * 3, y, 2, 151 - y, rail_color(history[i]));
    }
    for (int x = 12; x < 226; x += 6) t3_tft_rect(x, volts_y(T3_BROWNOUT_V), 3, 1, RED);

    if (t3_millis() < notice_until) {
        Box b = {8, 86, 224, 16};
        t3_tft_rect(b.x, b.y, b.w, b.h, RED);
        snprintf(buf, sizeof buf, "RECOVERED FROM BROWNOUT  BOOT #%d", t3_boot_count());
        center_text(b, buf, 0xFFFFFF, 1);
    }
}

static void sample_rail(void) {
    uint32_t now = t3_millis();
    if (samples && now - sampled_at < 50) return;
    sampled_at = now;
    if (samples == HISTORY) memmove(history, history + 1, sizeof history[0] * (HISTORY - 1));
    else samples++;
    history[samples - 1] = (float)t3_rail_volts();
}

/* ---- Arduino entry points ----------------------------------------------------------------------- */

void setup(void) {
    for (int i = 0; i < KEYS; i++) pinMode(KEY_PIN[i], INPUT_PULLUP);
    const int outputs[] = {PIN_BACKLIGHT, PIN_MOTOR_PWM, PIN_SPEAKER, PIN_WIFI_TX, PIN_LED_R, PIN_LED_G, PIN_LED_B};
    for (size_t i = 0; i < sizeof outputs / sizeof *outputs; i++) pinMode(outputs[i], OUTPUT);
    /* A key held through a reset is not a new press. */
    for (int i = 0; i < KEYS; i++) key_down[i] = t3_boot_count() > 1 && digitalRead(KEY_PIN[i]) == LOW;
    /* The same for a finger, otherwise it would switch on again the load that caused the reset. */
    if (t3_boot_count() > 1) t3_touch_read(&touch_x, &touch_y, &touch_down);
    if (t3_brownout_flag()) {
        page = PAGE_POWER;
        notice_until = t3_millis() + NOTICE_MS;
        t3_serial_printf("[power] brownout below %.1f V, all loads off\n", T3_BROWNOUT_V);
    }
    t3_serial_print("[fw] T3 Pocket Controller ready");
}

void loop(void) {
    read_keys();
    read_dial();
    read_touch();
    sample_rail();
    drive_outputs();

    t3_tft_clear(BG);
    draw_tabs();
    if (page == PAGE_CONTROL) draw_control();
    else if (page == PAGE_IO) draw_io();
    else draw_power();
}

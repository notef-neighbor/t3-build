/* t3_hal.h - Arduino-style hardware layer for the T3 Pocket Controller.
 *
 * Single header, C11 or C++17. The same setup()/loop() source that would run on the board is compiled
 * by the host compiler. With T3_HAL_MAIN (firmware.py sets it) the header also contains main(): it reads
 * one JSON line per tick from stdin and answers with one JSON line, so time, buttons, touch and the
 * supply voltage are all driven from outside and every run is repeatable.
 */
#ifndef T3_HAL_H
#define T3_HAL_H

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define T3_TFT_W 240
#define T3_TFT_H 160
#define T3_BROWNOUT_V 3.0

#define PIN_BTN_A 4     /* active low */
#define PIN_BTN_B 5     /* active low */
#define PIN_BTN_ACT 6   /* active low */
#define PIN_BACKLIGHT 10
#define PIN_MOTOR_PWM 18
#define PIN_SPEAKER 19  /* duty = volume, t3_buzzer_tone() also sets the pitch */
#define PIN_WIFI_TX 20
#define PIN_LED_R 21
#define PIN_LED_G 22
#define PIN_LED_B 23
#define T3_PIN_COUNT 40

#ifndef HIGH
#define HIGH 1
#define LOW 0
#endif
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2

#ifndef __cplusplus
#include <stdbool.h>
#endif
typedef uint8_t byte;
typedef bool boolean;

#ifdef __cplusplus
extern "C" {
#endif
void setup(void);
void loop(void);
#ifdef __cplusplus
}
#endif

#define T3_API static inline __attribute__((unused))
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))

/* ---- State ------------------------------------------------------------------------------------ */

enum { T3_SERIAL_LINES = 32, T3_SERIAL_CHARS = 160 };

static struct {
    uint8_t fb[T3_TFT_W * T3_TFT_H * 3];
    uint8_t duty[T3_PIN_COUNT], mode[T3_PIN_COUNT];
    int button[3]; /* A, B, ACT: 1 = pressed */
    int touch_x, touch_y, touch_down;
    int encoder, brownout, tone_hz;
    double millis, rail_v, rail_ma;
    int boot_count, in_setup;
    char reason[12]; /* poweron, reset or brownout */
    char serial[T3_SERIAL_LINES][T3_SERIAL_CHARS];
    int serial_lines, serial_col, serial_lost;
} t3 __attribute__((unused));

/* ---- Pins and sensors --------------------------------------------------------------------------- */

T3_API int t3__button_index(int pin) {
    return pin == PIN_BTN_A ? 0 : pin == PIN_BTN_B ? 1 : pin == PIN_BTN_ACT ? 2 : -1;
}
T3_API void pinMode(int pin, int mode) {
    if (pin >= 0 && pin < T3_PIN_COUNT) t3.mode[pin] = (uint8_t)mode;
}
T3_API int digitalRead(int pin) {
    int b = t3__button_index(pin);
    if (b >= 0) return t3.button[b] ? LOW : HIGH;
    return pin >= 0 && pin < T3_PIN_COUNT && t3.duty[pin] ? HIGH : LOW;
}
T3_API void analogWrite(int pin, int duty255) {
    if (pin < 0 || pin >= T3_PIN_COUNT || t3__button_index(pin) >= 0) return;
    t3.duty[pin] = (uint8_t)constrain(duty255, 0, 255);
}
T3_API void digitalWrite(int pin, int val) { analogWrite(pin, val ? 255 : 0); }

T3_API uint32_t t3_millis(void) { return (uint32_t)t3.millis; }
T3_API uint32_t millis(void) { return t3_millis(); }
/* Simulated time only: it advances the clock and never blocks the tick. */
T3_API void delay(uint32_t ms) { t3.millis += ms; }

T3_API long map(long v, long a0, long a1, long b0, long b1) {
    return a1 == a0 ? b0 : (v - a0) * (b1 - b0) / (a1 - a0) + b0;
}

/* Returns 1 while touched. The coordinates stay at the last position after release. */
T3_API int t3_touch_read(int *x, int *y, int *down) {
    if (x) *x = t3.touch_x;
    if (y) *y = t3.touch_y;
    if (down) *down = t3.touch_down;
    return t3.touch_down;
}
/* Detents since the last call. */
T3_API int t3_encoder_delta(void) {
    int d = t3.encoder;
    t3.encoder = 0;
    return d;
}
/* 1 while the supply monitor reports 3.3 V < 3.0 V, and during the setup() that follows such a reset. */
T3_API int t3_brownout_flag(void) {
    return t3.brownout || (t3.in_setup && !strcmp(t3.reason, "brownout"));
}
T3_API int t3_boot_count(void) { return t3.boot_count; }
T3_API double t3_rail_volts(void) { return t3.rail_v; }
T3_API double t3_rail_ma(void) { return t3.rail_ma; }

T3_API void t3_buzzer_tone(int freq_hz, int vol_pct) {
    int vol = freq_hz > 0 ? constrain(vol_pct, 0, 100) : 0;
    t3.tone_hz = vol ? constrain(freq_hz, 20, 20000) : 0;
    analogWrite(PIN_SPEAKER, (vol * 255 + 50) / 100);
}

/* ---- Serial ------------------------------------------------------------------------------------- */

T3_API void t3_serial_write(const char *s) {
    for (; s && *s; s++) {
        if (t3.serial_lines >= T3_SERIAL_LINES) { t3.serial_lost = 1; return; }
        char *line = t3.serial[t3.serial_lines];
        if (*s != '\n' && *s != '\r') {
            line[t3.serial_col++] = *s;
            line[t3.serial_col] = 0;
        }
        if (*s == '\n' || t3.serial_col == T3_SERIAL_CHARS - 1) {
            line[t3.serial_col] = 0;
            t3.serial_lines++;
            t3.serial_col = 0;
        }
    }
}
/* One line. */
T3_API void t3_serial_print(const char *msg) {
    t3_serial_write(msg);
    t3_serial_write("\n");
}
__attribute__((unused, format(printf, 1, 2))) static int t3_serial_printf(const char *fmt, ...) {
    char buf[512];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, args);
    va_end(args);
    t3_serial_write(buf);
    return n;
}
/* stdout carries the tick protocol, so firmware output goes to the serial monitor. */
#define printf(...) t3_serial_printf(__VA_ARGS__)
#define puts(s) t3_serial_print(s)

#ifdef __cplusplus
struct T3Serial {
    void begin(long) {}
    void print(const char *s) { t3_serial_write(s); }
    void print(long v) { t3_serial_printf("%ld", v); }
    void print(int v) { t3_serial_printf("%d", v); }
    void print(unsigned long v) { t3_serial_printf("%lu", v); }
    void print(unsigned v) { t3_serial_printf("%u", v); }
    void print(double v, int digits = 2) { t3_serial_printf("%.*f", digits, v); }
    template <class T> void println(T v) { print(v); t3_serial_write("\n"); }
    void println() { t3_serial_write("\n"); }
};
static T3Serial Serial __attribute__((unused));
#endif

/* ---- Display: 240 x 160, colours are 0xRRGGBB ----------------------------------------------------- */

/* The value an SPI panel such as the ILI9341 or ST7789 takes, for porting to the real driver. */
T3_API uint16_t t3_rgb565(uint32_t rgb) {
    return (uint16_t)(((rgb >> 8) & 0xF800) | ((rgb >> 5) & 0x07E0) | ((rgb >> 3) & 0x001F));
}
T3_API void t3_tft_pixel(int x, int y, uint32_t rgb) {
    if (x < 0 || y < 0 || x >= T3_TFT_W || y >= T3_TFT_H) return;
    uint8_t *p = t3.fb + (y * T3_TFT_W + x) * 3;
    p[0] = (uint8_t)(rgb >> 16);
    p[1] = (uint8_t)(rgb >> 8);
    p[2] = (uint8_t)rgb;
}
T3_API void t3_tft_rect(int x, int y, int w, int h, uint32_t rgb) {
    int x1 = x + w < T3_TFT_W ? x + w : T3_TFT_W, y1 = y + h < T3_TFT_H ? y + h : T3_TFT_H;
    for (int j = y < 0 ? 0 : y; j < y1; j++)
        for (int i = x < 0 ? 0 : x; i < x1; i++) t3_tft_pixel(i, j, rgb);
}
T3_API void t3_tft_clear(uint32_t rgb) { t3_tft_rect(0, 0, T3_TFT_W, T3_TFT_H, rgb); }
T3_API void t3_tft_rect_outline(int x, int y, int w, int h, uint32_t rgb) {
    t3_tft_rect(x, y, w, 1, rgb);
    t3_tft_rect(x, y + h - 1, w, 1, rgb);
    t3_tft_rect(x, y, 1, h, rgb);
    t3_tft_rect(x + w - 1, y, 1, h, rgb);
}
T3_API void t3_tft_circle(int cx, int cy, int r, uint32_t rgb) {
    for (int j = -r; j <= r; j++)
        for (int i = -r; i <= r; i++)
            if (i * i + j * j <= r * r + r / 2) t3_tft_pixel(cx + i, cy + j, rgb);
}
/* Filled, with rounded corners. */
T3_API void t3_tft_round_rect(int x, int y, int w, int h, int r, uint32_t rgb) {
    if (2 * r > w) r = w / 2;
    if (2 * r > h) r = h / 2;
    for (int j = 0; j < h; j++) {
        int dy = j < r ? r - j : j >= h - r ? j - (h - r - 1) : 0, cut = 0;
        while (dy && cut < r && (r - cut) * (r - cut) + dy * dy > r * r + r / 2) cut++;
        t3_tft_rect(x + cut, y + j, w - 2 * cut, 1, rgb);
    }
}
T3_API void t3_tft_line(int x0, int y0, int x1, int y1, uint32_t rgb) {
    int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    /* Far outside coordinates would only cost time, nothing of them is visible. */
    if (dx > 4096 || dy < -4096) return;
    for (int err = dx + dy;;) {
        t3_tft_pixel(x0, y0, rgb);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* 5 x 7 glyphs for ASCII 32 to 126, one byte per column, bit 0 on top. */
static const uint8_t t3_font[95][5] __attribute__((unused)) = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08},
};
/* Glyphs are 6 pixels apart. x, y is the top left corner. */
T3_API void t3_tft_text(int x, int y, const char *str, uint32_t rgb, int scale) {
    if (scale < 1) scale = 1;
    for (int left = x; str && *str; str++) {
        if (*str == '\n') { x = left; y += 9 * scale; continue; }
        int c = (unsigned char)*str;
        if (c < 32 || c > 126) c = '?';
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 7; j++)
                if (t3_font[c - 32][i] >> j & 1) t3_tft_rect(x + i * scale, y + j * scale, scale, scale, rgb);
        x += 6 * scale;
    }
}
T3_API int t3_tft_text_width(const char *str, int scale) {
    int n = (int)strlen(str);
    return n ? (6 * n - 1) * scale : 0;
}

/* ---- Host runner ---------------------------------------------------------------------------------- */
#ifdef T3_HAL_MAIN
#include <unistd.h>

#define T3_SPLASH_MS 1500

static double t3__num(const char *line, const char *key, double fallback) {
    char quoted[32];
    snprintf(quoted, sizeof quoted, "\"%s\":", key);
    const char *at = strstr(line, quoted);
    if (!at) return fallback;
    at += strlen(quoted);
    while (*at == ' ') at++;
    if (!strncmp(at, "true", 4)) return 1;
    char *end;
    double v = strtod(at, &end);
    return end == at || !isfinite(v) ? fallback : v;
}

static void t3__splash(void) {
    t3_tft_clear(0xC81E1E);
    for (int x = -T3_TFT_H; x < T3_TFT_W; x += 16)
        for (int k = 0; k < 8; k++) {
            t3_tft_line(x + k, 11, x + k + 11, 0, 0x2A0606);
            t3_tft_line(x + k, 159, x + k + 11, 148, 0x2A0606);
        }
    char buf[64];
    t3_tft_text((T3_TFT_W - t3_tft_text_width("BROWNOUT RESET", 2)) / 2, 34, "BROWNOUT RESET", 0xFFFFFF, 2);
    t3_tft_text((T3_TFT_W - t3_tft_text_width("(V<3.0V)!", 2)) / 2, 56, "(V<3.0V)!", 0xFFD9A0, 2);
    snprintf(buf, sizeof buf, "RAIL %.2f V   %.0f mA", t3.rail_v, t3.rail_ma);
    t3_tft_text((T3_TFT_W - t3_tft_text_width(buf, 1)) / 2, 88, buf, 0xFFFFFF, 1);
    snprintf(buf, sizeof buf, "BOOT #%d  LOADS SHED", t3.boot_count);
    t3_tft_text((T3_TFT_W - t3_tft_text_width(buf, 1)) / 2, 102, buf, 0xFFC9C9, 1);
    int done = (int)constrain(t3.millis / T3_SPLASH_MS * 160, 0, 160);
    t3_tft_rect(40, 124, 160, 6, 0x6E1010);
    t3_tft_rect(40, 124, done, 6, 0xFFFFFF);
}

static int t3__pct(int pin) { return (t3.duty[pin] * 100 + 127) / 255; }

static void t3__emit(FILE *out, int held) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static char b64[sizeof t3.fb / 3 * 4 + 1];
    char *w = b64;
    for (size_t i = 0; i < sizeof t3.fb; i += 3) {
        uint32_t v = (uint32_t)t3.fb[i] << 16 | (uint32_t)t3.fb[i + 1] << 8 | t3.fb[i + 2];
        *w++ = digits[v >> 18];
        *w++ = digits[v >> 12 & 63];
        *w++ = digits[v >> 6 & 63];
        *w++ = digits[v & 63];
    }
    *w = 0;
    fprintf(out,
            "{\"ok\":true,\"uptimeMs\":%.0f,\"bootCount\":%d,\"resetReason\":\"%s\",\"brownoutReset\":%s,"
            "\"gpio\":{\"btn_a\":%d,\"btn_b\":%d,\"btn_action\":%d,\"led\":[%d,%d,%d],\"backlightPct\":%d,"
            "\"motorPwmPct\":%d,\"speakerPct\":%d,\"speakerHz\":%d,\"wifiTx\":%s},\"serial\":[",
            t3.millis, t3.boot_count, t3.reason, held ? "true" : "false", digitalRead(PIN_BTN_A),
            digitalRead(PIN_BTN_B), digitalRead(PIN_BTN_ACT), t3.duty[PIN_LED_R], t3.duty[PIN_LED_G],
            t3.duty[PIN_LED_B], t3__pct(PIN_BACKLIGHT), t3__pct(PIN_MOTOR_PWM), t3__pct(PIN_SPEAKER),
            t3.duty[PIN_SPEAKER] ? (t3.tone_hz ? t3.tone_hz : 1000) : 0,
            t3.duty[PIN_WIFI_TX] ? "true" : "false");
    for (int i = 0; i < t3.serial_lines; i++) {
        fputs(i ? ",\"" : "\"", out);
        for (const char *s = t3.serial[i]; *s; s++) {
            if (*s == '"' || *s == '\\') fputc('\\', out);
            if ((unsigned char)*s < 32) fprintf(out, "\\u%04x", *s);
            else fputc(*s, out);
        }
        fputc('"', out);
    }
    if (t3.serial_lost) fputs(",\"[serial buffer full, output lost]\"", out);
    fprintf(out, "],\"screenW\":%d,\"screenH\":%d,\"screenB64\":\"", T3_TFT_W, T3_TFT_H);
    fputs(b64, out);
    fputs("\"}\n", out);
    fflush(out);
    /* An unfinished line stays for the next tick. */
    if (t3.serial_lines && t3.serial_lines < T3_SERIAL_LINES)
        memmove(t3.serial[0], t3.serial[t3.serial_lines], T3_SERIAL_CHARS);
    t3.serial_lines = t3.serial_lost = 0;
}

int main(int argc, char **argv) {
    static char line[4096];
    (void)argc;
    /* The protocol gets a private copy of stdout. Whatever the firmware prints ends up on stderr. */
    const char *kept = getenv("T3_HAL_FD");
    int fd = kept ? atoi(kept) : dup(STDOUT_FILENO);
    FILE *out = fdopen(fd, "w");
    if (!out) return 2;
    dup2(STDERR_FILENO, STDOUT_FILENO);
    /* Unbuffered, because a reset replaces this process and would lose lines read ahead. */
    setvbuf(stdin, NULL, _IONBF, 0);

    const char *boots = getenv("T3_HAL_BOOTS"), *reason = getenv("T3_HAL_REASON"), *first = getenv("T3_HAL_TICK");
    t3.boot_count = boots ? atoi(boots) : 1;
    snprintf(t3.reason, sizeof t3.reason, "%s", reason ? reason : "poweron");
    t3_serial_printf("[boot] #%d reset reason: %s\n", t3.boot_count, t3.reason);

    int held = !strcmp(t3.reason, "brownout"), ready = 0, fresh = first != NULL;
    for (;;) {
        if (fresh) snprintf(line, sizeof line, "%s", first);
        else if (!fgets(line, sizeof line, stdin)) return 0;
        line[strcspn(line, "\r\n")] = 0;
        if (!*line) continue;

        int brownout = t3__num(line, "brownout", 0) != 0;
        if (!fresh && (t3__num(line, "reset", 0) != 0 || (brownout && !held))) {
            /* A new process image resets every global of the firmware, like the real chip. */
            char num[16];
            snprintf(num, sizeof num, "%d", t3.boot_count + 1);
            setenv("T3_HAL_BOOTS", num, 1);
            setenv("T3_HAL_REASON", brownout ? "brownout" : "reset", 1);
            setenv("T3_HAL_TICK", line, 1);
            snprintf(num, sizeof num, "%d", fd);
            setenv("T3_HAL_FD", num, 1);
            execv(argv[0], argv);
            return 3;
        }
        fresh = 0;

        t3.button[0] = t3__num(line, "btn_a", 0) != 0;
        t3.button[1] = t3__num(line, "btn_b", 0) != 0;
        t3.button[2] = t3__num(line, "btn_action", 0) != 0;
        t3.touch_x = (int)constrain(t3__num(line, "x", t3.touch_x), 0, T3_TFT_W - 1);
        t3.touch_y = (int)constrain(t3__num(line, "y", t3.touch_y), 0, T3_TFT_H - 1);
        t3.touch_down = t3__num(line, "down", 0) != 0;
        t3.encoder = (int)constrain(t3.encoder + t3__num(line, "encoderDelta", 0), -1000, 1000);
        t3.brownout = brownout;
        t3.rail_v = t3__num(line, "v3v3", 3.28);
        t3.rail_ma = t3__num(line, "totalMa", 95);
        t3.millis += constrain(t3__num(line, "dtMs", 50), 0, 1000);

        if (held && (brownout || t3.millis < T3_SPLASH_MS)) {
            /* The chip stays in reset: no firmware code runs and every load is off. */
            t3.encoder = 0;
            t3__splash();
            analogWrite(PIN_BACKLIGHT, 102);
            t3__emit(out, 1);
            continue;
        }
        if (held) analogWrite(PIN_BACKLIGHT, 0);
        held = 0;
        if (!ready) {
            ready = t3.in_setup = 1;
            setup();
            t3.in_setup = 0;
        }
        loop();
        t3__emit(out, 0);
    }
}
#endif /* T3_HAL_MAIN */
#endif /* T3_HAL_H */

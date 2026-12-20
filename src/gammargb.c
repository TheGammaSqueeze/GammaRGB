// gammargb.c
// TrimUI Brick Pro U (TG4070): Property-driven 24-LED RGB driver via the controller MCU
//
// Hardware:
// - 24 addressable LEDs driven by the controller MCU on /dev/ttyMCU1
//   (115200 8N1, raw). The same port carries the pad reports the other way;
//   the input daemon only reads it and this daemon only writes it.
// - One frame per update, 106 bytes:
//     FE EF EF FE | 60 00 (u16 LE payload length, 24 * 4) |
//     24 x (FF c1 c2 c3) | 5A A5 A5 5A
//   The MCU counts payload bytes, so a short frame shifts the ones after it;
//   it falls back into step after a few good frames, which is why static
//   colours are re-sent once a second.
// - Power rails (/sys/class/led_switch/ledswitch): MCU_POWER_GPIO and
//   IO_CTRL_EN for the MCU, LED_POWER_GPIO for LEDs 1-18, SUB_FAN_EN for the
//   shoulder strip (LEDs 19-24; the name is TrimUI's, it is not a fan).
// - TrimUI's own stack capped the RGB values at 14 (strip) and 40 (rest),
//   with 110 as its "extreme" limit; persist.gammaos.rgb.hw_max scales the
//   output to that ceiling (default 110) so 24 LEDs at full white do not
//   draw over an amp.
//
// Chain layout (0-based index, front view):
//   0..7    top edge strip, index 0 at the right end, 7 at the left end (RGB)
//   8..11   left stick ring, from top-left counter-clockwise (RGB)
//   12      F1 (RGB)
//   13      F2 (RGB)
//   14..17  right stick ring, from top-left counter-clockwise (RGB)
//   18..23  shoulder strip, one wire R1 -> L1 (GRB chips):
//           18 R1, 19 R2, 20 decorative (right), 21 decorative (left),
//           22 L2, 23 L1
//
// Effects: rainbow and chase run along the top strip and the shoulder strip
// (left to right) and around each stick ring; fade, twinkle and breath light
// every LED.
//
// Properties:
// - persist.gammaos.primary.rgb_hex            (main color, sampler-scaled)
// - persist.gammaos.primary.rgb_hex_custom     (user-chosen unscaled main color)
// - persist.gammaos.primary.rgb_hex_follow     (follow/secondary color for effects)
// - persist.gammaos.rgb.effect                 ("none", "follow", "1".."5")
// - persist.gammaos.rgb.color_split            ("1" enables split in static only)
// - persist.gammaos.rgb.left_hex               (sampler-scaled left color)
// - persist.gammaos.rgb.right_hex              (sampler-scaled right color)
// - persist.gammaos.rgb.left_hex_custom        (user-chosen unscaled left color)
// - persist.gammaos.rgb.right_hex_custom       (user-chosen unscaled right color)
// - sys.screen.state                           ("on"/"off")
// - persist.gammaos.rgb.effect_speed           (0..255, default 20)
// - persist.gammaos.rgb.led_brightness         (0..255, default 255)
// - persist.gammaos.rgb.min_led_brightness     (0..255, default 14)
// - persist.gammaos.rgb.scale_with_brightness  ("1" follows screen brightness)
// - debug.tracing.screen_brightness            (0.0..1.0)
//
// Effect mapping (user-space animations at 60 FPS):
//   1 = rainbow  (scrolling HSV rainbow across the 14 LED chain)
//   2 = fade     (all LEDs same color, vivid RGB-edge cycle)
//   3 = twinkle  (per-LED vivid colors with smooth easing)
//   4 = breath   (all LEDs breathe using main color)
//   5 = chase    (dim base main + moving highlight of follow color)
//
// CLI:
//   gammargb [prop] [fps] [flags...]
//   gammargb --off  one-shot: write an all-zero frame to the chain and exit
// Flags:
//   --off           blank all LEDs and exit (used by the init led_off service)
//   --rt            SCHED_FIFO + CPU pinning
//   --maxb=N        clamp per-channel maximum (0..255)
//   --enable-each   accepted for compatibility, ignored
//   Calibration: --gain-r/g/b=F --hue-r/g/b=F --c-green/blue=F
//                --m-red/blue=F --y-red/green=F

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/system_properties.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>
#include <time.h>
#include <unistd.h>

/* ---------------- Hardware constants ---------------- */

#define MCU_TTY           "/dev/ttyMCU1"
#define LEDSWITCH_DIR     "/sys/class/led_switch/ledswitch"
#define NUM_LEDS          24
#define FRAME_BYTES       (4 + 2 + NUM_LEDS * 4 + 4)

/* Zones (0-based chain indices) */
#define STRIP_START   0      /* 8 LEDs, index 0 = right end */
#define STRIP_COUNT   8
#define LRING_START   8      /* 4 LEDs, top-left counter-clockwise */
#define F1_IDX        12
#define F2_IDX        13
#define RRING_START   14
#define RING_COUNT    4
#define SHOULDER_START 18    /* 6 LEDs, index 18 = R1 ... 23 = L1, GRB chips */
#define SHOULDER_COUNT 6

/* Static split: which side each LED belongs to (1 = left, 0 = right) */
static const uint8_t g_left_side[NUM_LEDS] = {
    0, 0, 0, 0, 1, 1, 1, 1,      /* strip: right half, left half */
    1, 1, 1, 1,                  /* left ring */
    1, 0,                        /* F1 left, F2 right */
    0, 0, 0, 0,                  /* right ring */
    0, 0, 0, 1, 1, 1,            /* R1 R2 deco-right | deco-left L2 L1 */
};

static int g_tty_fd = -1;
static int g_maxb = 255;
static int g_hw_max = 110;
static const char *g_hw_max_prop = "persist.gammaos.rgb.hw_max";
static long long g_last_send_ns = 0;

/* ---------------- Properties ---------------- */

static const char *g_prop             = "persist.gammaos.primary.rgb_hex";
static const char *g_prop_custom      = "persist.gammaos.primary.rgb_hex_custom";
static const char *g_prop_follow      = "persist.gammaos.primary.rgb_hex_follow";
static const char *g_effect_prop      = "persist.gammaos.rgb.effect";
static const char *g_split_prop       = "persist.gammaos.rgb.color_split";
static const char *g_left_hex_prop    = "persist.gammaos.rgb.left_hex";
static const char *g_right_hex_prop   = "persist.gammaos.rgb.right_hex";
static const char *g_left_hex_custom  = "persist.gammaos.rgb.left_hex_custom";
static const char *g_right_hex_custom = "persist.gammaos.rgb.right_hex_custom";
static const char *g_screen_prop      = "sys.screen.state";

static const char *g_led_bri_prop     = "persist.gammaos.rgb.led_brightness";
static const char *g_min_led_bri_prop = "persist.gammaos.rgb.min_led_brightness";
static const char *g_scale_prop       = "persist.gammaos.rgb.scale_with_brightness";
static const char *g_speed_prop       = "persist.gammaos.rgb.effect_speed";
static const char *g_bright_prop      = "debug.tracing.screen_brightness";

/* ---------------- Poll FPS ---------------- */

static int g_fps = 30;
static bool g_enable_each = false;

/* ---------------- Calibration ---------------- */

static float g_gain_r = 1.0f, g_gain_g = 1.0f, g_gain_b = 1.0f;
static float g_hue_r  = 0.0f, g_hue_g  = 0.0f, g_hue_b  = 0.0f;
static float g_c_wg   = 1.0f, g_c_wb   = 1.0f;
static float g_m_wr   = 1.0f, g_m_wb   = 1.0f;
static float g_y_wr   = 1.0f, g_y_wg   = 1.0f;

/* ---------------- Caches ---------------- */

static int last_unified_valid = 0;
static uint8_t last_unified_frame[NUM_LEDS * 3];

static int last_split_valid = 0;
static uint8_t last_split_frame[NUM_LEDS * 3];

typedef enum {
    MODE_UNIFIED = 0,
    MODE_SPLIT   = 1,
    MODE_EFFECT  = 2,
} run_mode_t;

static run_mode_t last_mode = (run_mode_t)-1;
static int last_effect_value = 0;
static bool last_follow_mode = false;

/* ---------------- Utilities ---------------- */

static inline int clampi(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int clamp255(int v) {
    return clampi(v, 0, 255);
}

static inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float parse_float(const char *s, float def) {
    if (!s || !*s) return def;
    char *end = NULL;
    float v = strtof(s, &end);
    if (!end || end == s) return def;
    return v;
}

static inline long long mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/* ---------------- Calibration (gain, hue, CMY blend) ---------------- */

static void apply_calibration(int *R, int *G, int *B) {
    if (!R || !G || !B) return;

    int r_in = *R, g_in = *G, b_in = *B;
    if (r_in < 0) r_in = 0; if (r_in > 255) r_in = 255;
    if (g_in < 0) g_in = 0; if (g_in > 255) g_in = 255;
    if (b_in < 0) b_in = 0; if (b_in > 255) b_in = 255;

    float r = (float)r_in / 255.0f;
    float g = (float)g_in / 255.0f;
    float b = (float)b_in / 255.0f;

    r *= g_gain_r; g *= g_gain_g; b *= g_gain_b;
    if (r < 0.0f) r = 0.0f;
    if (g < 0.0f) g = 0.0f;
    if (b < 0.0f) b = 0.0f;

    {
        float y = (r < g) ? r : g;
        if (y > 0.0f) {
            float r_only = r - y, g_only = g - y;
            r = r_only + y * g_y_wr;
            g = g_only + y * g_y_wg;
        }
    }
    {
        float c = (g < b) ? g : b;
        if (c > 0.0f) {
            float g_only = g - c, b_only = b - c;
            g = g_only + c * g_c_wg;
            b = b_only + c * g_c_wb;
        }
    }
    {
        float m = (r < b) ? r : b;
        if (m > 0.0f) {
            float r_only = r - m, b_only = b - m;
            r = r_only + m * g_m_wr;
            b = b_only + m * g_m_wb;
        }
    }
    {
        float hr = clampf(g_hue_r, -1.0f, 1.0f);
        float hg = clampf(g_hue_g, -1.0f, 1.0f);
        float hb = clampf(g_hue_b, -1.0f, 1.0f);

        if (hr != 0.0f && r > 0.0f) {
            float amount = r * ((hr > 0.0f) ? hr : -hr);
            if (amount > r) amount = r;
            r -= amount;
            if (hr > 0.0f) g += amount; else b += amount;
        }
        if (hg != 0.0f && g > 0.0f) {
            float amount = g * ((hg > 0.0f) ? hg : -hg);
            if (amount > g) amount = g;
            g -= amount;
            if (hg > 0.0f) b += amount; else r += amount;
        }
        if (hb != 0.0f && b > 0.0f) {
            float amount = b * ((hb > 0.0f) ? hb : -hb);
            if (amount > b) amount = b;
            b -= amount;
            if (hb > 0.0f) r += amount; else g += amount;
        }
    }

    r = clampf(r, 0.0f, 1.0f);
    g = clampf(g, 0.0f, 1.0f);
    b = clampf(b, 0.0f, 1.0f);
    *R = (int)(r * 255.0f + 0.5f);
    *G = (int)(g * 255.0f + 0.5f);
    *B = (int)(b * 255.0f + 0.5f);
}

/* ---------------- Hex parsing ---------------- */

static inline int nibble(char c) {
    if (c >= '0' && c <= '9') return (int)(c - '0');
    if (c >= 'a' && c <= 'f') return (int)(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return (int)(c - 'A' + 10);
    return -1;
}

static inline int hexpair_to_u8(char hi, char lo) {
    int h = nibble(hi), l = nibble(lo);
    if (h < 0 || l < 0) return -1;
    return ((h << 4) | l);
}

static bool parse_hex_rgb(const char *in, int *r, int *g, int *b) {
    const char *p = in;
    if (!p || !*p) return false;
    if (*p == '#') p++;
    size_t n = strnlen(p, 16);
    if (n != 6 && n != 8) return false;
    const char *rgb = p;
    if (n == 8) rgb = p + 2;
    int R = hexpair_to_u8(rgb[0], rgb[1]);
    int G = hexpair_to_u8(rgb[2], rgb[3]);
    int B = hexpair_to_u8(rgb[4], rgb[5]);
    if (R < 0 || G < 0 || B < 0) return false;
    *r = R; *g = G; *b = B;
    return true;
}

static int read_prop_hex_rgb(const char *prop, int *r, int *g, int *b, const char *fallback) {
    char val[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(prop, val);
    if (n > 0 && parse_hex_rgb(val, r, g, b)) return 1;
    if (fallback && parse_hex_rgb(fallback, r, g, b)) return 1;
    return 0;
}

/* ---------------- String helpers ---------------- */

static inline char tolower_ascii(char c) {
    if (c >= 'A' && c <= 'Z') return (char)(c - 'A' + 'a');
    return c;
}

static bool streq_case(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (tolower_ascii(*a) != tolower_ascii(*b)) return false;
        a++; b++;
    }
    return (*a == '\0' && *b == '\0');
}

/* ---------------- Screen + effect prop parsing ---------------- */

static inline bool is_screen_on(void) {
    char st[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(g_screen_prop, st);
    if (n <= 0) return true;
    return (tolower_ascii(st[0]) == 'o') && (tolower_ascii(st[1]) == 'n') && st[2] == '\0';
}

typedef struct {
    bool effect_is_none;
    bool effect_is_follow;
    int  effect_value;
} effect_sel_t;

static effect_sel_t read_effect_sel(void) {
    effect_sel_t out;
    out.effect_is_none = true;
    out.effect_is_follow = false;
    out.effect_value = 0;

    char ef[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(g_effect_prop, ef);
    if (n <= 0 || ef[0] == '\0') {
        out.effect_is_none = true;
        return out;
    }
    if (streq_case(ef, "none")) {
        out.effect_is_none = true;
        return out;
    }
    if (streq_case(ef, "follow")) {
        out.effect_is_none = false;
        out.effect_is_follow = true;
        return out;
    }
    char *end = NULL;
    errno = 0;
    long v = strtol(ef, &end, 10);
    if (errno == 0 && end != ef && *end == '\0' && v >= 1 && v <= 5) {
        out.effect_is_none = false;
        out.effect_value = (int)v;
        return out;
    }
    out.effect_is_none = false;
    return out;
}

static bool read_split_enabled(void) {
    char sp[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(g_split_prop, sp);
    return (n > 0 && sp[0] == '1');
}

/* ---------------- Brightness props ---------------- */

static int get_led_brightness_prop(void) {
    char val[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_led_bri_prop, val) > 0) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        if (end != val && *end == '\0')
            return clampi((int)v, 0, 255);
    }
    return 255;
}

static int get_min_led_brightness_prop(void) {
    char val[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_min_led_bri_prop, val) > 0) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        if (end != val && *end == '\0')
            return clampi((int)v, 0, 255);
    }
    return 14;
}

static bool follow_screen_brightness_enabled(void) {
    char scl[PROP_VALUE_MAX] = {0};
    return (__system_property_get(g_scale_prop, scl) > 0 && scl[0] == '1');
}

static void apply_static_rgb_brightness(int *r, int *g, int *b) {
    if (!r || !g || !b) return;
    const bool input_is_black = (*r == 0 && *g == 0 && *b == 0);

    float f = 1.0f;
    if (follow_screen_brightness_enabled()) {
        char bval[PROP_VALUE_MAX] = {0};
        if (__system_property_get(g_bright_prop, bval) > 0) {
            char *end = NULL;
            float v = strtof(bval, &end);
            if (end != bval) f = v;
        }
    } else {
        f = (float)get_led_brightness_prop() / 255.0f;
    }
    if (f < 0.0f) f = 0.0f;
    if (f > 1.0f) f = 1.0f;

    if (!input_is_black) {
        float min_f = (float)get_min_led_brightness_prop() / 255.0f;
        if (min_f > 1.0f) min_f = 1.0f;
        if (f < min_f) f = min_f;
    }

    *r = clamp255((int)((*r) * f + 0.5f));
    *g = clamp255((int)((*g) * f + 0.5f));
    *b = clamp255((int)((*b) * f + 0.5f));
}

static void read_unified_static_color(int *r, int *g, int *b) {
    if (follow_screen_brightness_enabled()) {
        (void)read_prop_hex_rgb(g_prop, r, g, b, "#000000");
        return;
    }
    if (!read_prop_hex_rgb(g_prop_custom, r, g, b, NULL))
        (void)read_prop_hex_rgb(g_prop, r, g, b, "#000000");
    apply_static_rgb_brightness(r, g, b);
}

static void read_split_static_colors(int *Lr, int *Lg, int *Lb,
                                     int *Rr, int *Rg, int *Rb) {
    if (follow_screen_brightness_enabled()) {
        (void)read_prop_hex_rgb(g_left_hex_prop,  Lr, Lg, Lb, "#000000");
        (void)read_prop_hex_rgb(g_right_hex_prop, Rr, Rg, Rb, "#000000");
        return;
    }
    if (!read_prop_hex_rgb(g_left_hex_custom, Lr, Lg, Lb, NULL))
        (void)read_prop_hex_rgb(g_left_hex_prop, Lr, Lg, Lb, "#000000");
    if (!read_prop_hex_rgb(g_right_hex_custom, Rr, Rg, Rb, NULL))
        (void)read_prop_hex_rgb(g_right_hex_prop, Rr, Rg, Rb, "#000000");
    apply_static_rgb_brightness(Lr, Lg, Lb);
    apply_static_rgb_brightness(Rr, Rg, Rb);
}

/* ---------------- Effect tuning props ---------------- */

static int get_effect_led_level(void) {
    if (follow_screen_brightness_enabled()) {
        char bval[PROP_VALUE_MAX] = {0};
        if (__system_property_get(g_bright_prop, bval) > 0) {
            char *end = NULL;
            float f = strtof(bval, &end);
            if (end != bval) {
                if (f < 0.0f) f = 0.0f;
                if (f > 1.0f) f = 1.0f;
                return clampi((int)(f * 100.0f + 0.5f), 1, 100);
            }
        }
        return 100;
    }
    int bri = get_led_brightness_prop();
    int lvl = (bri * 100 + 127) / 255;
    return clampi(lvl, 1, 100);
}

static int get_effect_speed(void) {
    char sv[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_speed_prop, sv) > 0) {
        char *end = NULL;
        errno = 0;
        long v = strtol(sv, &end, 10);
        if (errno == 0 && end != sv && *end == '\0' && v >= 0 && v <= 255)
            return (int)v;
    }
    return 20;
}

/* ---------------- MCU hardware helpers ---------------- */

static void ledswitch_set(const char *name, int on) {
    char path[128];
    snprintf(path, sizeof(path), "%s/%s", LEDSWITCH_DIR, name);
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return;
    (void)!write(fd, on ? "1" : "0", 1);
    close(fd);
}

/* MCU and LED rails. Writing 1 to a rail already on is harmless; the input
 * daemon keeps the MCU rails up too. */
static void power_rails(int leds_on) {
    ledswitch_set("IO_CTRL_EN", 1);
    ledswitch_set("MCU_POWER_GPIO", 1);
    ledswitch_set("LED_POWER_GPIO", leds_on);
    ledswitch_set("SUB_FAN_EN", leds_on);
}

static int send_frame(const uint8_t pixels[NUM_LEDS * 3]);

/* Screen off: the LEDs must go dark even if the MCU is out of step (one lost
 * off frame used to leave them lit for the whole sleep), so send the off frame
 * for about half a second and then cut the LED rails, which also saves their
 * idle current. Screen on: rails back up, a moment for the chips to power,
 * then the normal frames follow. */
static void leds_sleep(void) {
    for (int i = 0; i < 8; i++) {
        uint8_t z[NUM_LEDS * 3];
        memset(z, 0, sizeof(z));
        (void)send_frame(z);
        usleep(60 * 1000);
    }
    ledswitch_set("LED_POWER_GPIO", 0);
    ledswitch_set("SUB_FAN_EN", 0);
}

static void leds_wake(void) {
    power_rails(1);
    usleep(50 * 1000);
}

static int tty_configure(int fd) {
    struct termios t;
    if (tcgetattr(fd, &t) != 0) return -1;
    cfmakeraw(&t);
    t.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    cfsetispeed(&t, B115200);
    cfsetospeed(&t, B115200);
    return tcsetattr(fd, TCSANOW, &t);
}

static void refresh_hw_max(void) {
    char v[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_hw_max_prop, v) > 0) {
        int m = atoi(v);
        if (m >= 1 && m <= 255) { g_hw_max = m; return; }
    }
    g_hw_max = 110;
}

/* Hardware ceiling, scaled (not clipped) so colours keep their hue, then
 * the optional --maxb clip. */
static inline uint8_t hw_level(uint8_t v) {
    int x = ((int)v * g_hw_max + 127) / 255;
    return (uint8_t)clampi(x, 0, clamp255(g_maxb));
}

static int send_frame(const uint8_t pixels[NUM_LEDS * 3]) {
    if (g_tty_fd < 0) return -1;

    uint8_t f[FRAME_BYTES];
    size_t o = 0;
    f[o++] = 0xFE; f[o++] = 0xEF; f[o++] = 0xEF; f[o++] = 0xFE;
    f[o++] = (uint8_t)((NUM_LEDS * 4) & 0xFF);
    f[o++] = (uint8_t)((NUM_LEDS * 4) >> 8);
    for (int i = 0; i < NUM_LEDS; i++) {
        uint8_t r = hw_level(pixels[i * 3 + 0]);
        uint8_t g = hw_level(pixels[i * 3 + 1]);
        uint8_t b = hw_level(pixels[i * 3 + 2]);
        f[o++] = 0xFF;
        if (i >= SHOULDER_START) {          /* GRB chips */
            f[o++] = g; f[o++] = r; f[o++] = b;
        } else {
            f[o++] = r; f[o++] = g; f[o++] = b;
        }
    }
    f[o++] = 0x5A; f[o++] = 0xA5; f[o++] = 0xA5; f[o++] = 0x5A;

    /* One write() per frame: the tty layer keeps a single write together,
     * so the frame reaches the MCU unbroken. */
    size_t done = 0;
    while (done < o) {
        ssize_t n = write(g_tty_fd, f + done, o - done);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN) { usleep(1000); continue; }
            return -1;
        }
        done += (size_t)n;
    }
    g_last_send_ns = mono_ns();
    return 0;
}

static int ledc_init(void) {
    power_rails(1);
    refresh_hw_max();

    g_tty_fd = open(MCU_TTY, O_WRONLY | O_NOCTTY | O_CLOEXEC);
    if (g_tty_fd < 0) {
        fprintf(stderr, "open(%s): %s\n", MCU_TTY, strerror(errno));
        return -1;
    }
    if (tty_configure(g_tty_fd) != 0)
        fprintf(stderr, "tty setup %s: %s\n", MCU_TTY, strerror(errno));
    return 0;
}

static void ledc_close(void) {
    if (g_tty_fd >= 0) { close(g_tty_fd); g_tty_fd = -1; }
}

/* ---------------- Frame encoding helpers ---------------- */

static void set_pixel(uint8_t frame[NUM_LEDS * 3], int idx, int r, int g, int b) {
    if (idx < 0 || idx >= NUM_LEDS) return;
    int base = idx * 3;
    frame[base + 0] = (uint8_t)clamp255(r);
    frame[base + 1] = (uint8_t)clamp255(g);
    frame[base + 2] = (uint8_t)clamp255(b);
}

static void fill_all_solid(uint8_t frame[NUM_LEDS * 3], int r, int g, int b) {
    for (int i = 0; i < NUM_LEDS; i++)
        set_pixel(frame, i, r, g, b);
}

static inline void scale_level(int *r, int *g, int *b, int level_1_100) {
    int lvl = clampi(level_1_100, 1, 100);
    *r = clamp255(((*r) * lvl + 50) / 100);
    *g = clamp255(((*g) * lvl + 50) / 100);
    *b = clamp255(((*b) * lvl + 50) / 100);
}

/* ---------------- Static push helpers ---------------- */

static int push_off(void) {
    uint8_t z[NUM_LEDS * 3];
    memset(z, 0, sizeof(z));
    return send_frame(z);
}

static int push_solid_both(int r, int g, int b) {
    apply_calibration(&r, &g, &b);
    uint8_t frame[NUM_LEDS * 3];
    fill_all_solid(frame, r, g, b);
    return send_frame(frame);
}

static int push_solid_split(int lr, int lg, int lb, int rr, int rg, int rb) {
    apply_calibration(&lr, &lg, &lb);
    apply_calibration(&rr, &rg, &rb);
    uint8_t frame[NUM_LEDS * 3];
    for (int i = 0; i < NUM_LEDS; i++) {
        if (g_left_side[i]) set_pixel(frame, i, lr, lg, lb);
        else                set_pixel(frame, i, rr, rg, rb);
    }
    return send_frame(frame);
}

/* ---------------- Effect math ---------------- */

static float rnd_f01(void) {
    return (float)rand() / (float)RAND_MAX;
}

static float wrap01(float t) {
    while (t < 0.0f) t += 1.0f;
    while (t >= 1.0f) t -= 1.0f;
    return t;
}

static float approach_circular(float cur, float target, float ease) {
    cur = wrap01(cur);
    target = wrap01(target);
    float delta = target - cur;
    if (delta > 0.5f)  delta -= 1.0f;
    if (delta < -0.5f) delta += 1.0f;
    cur = cur + delta * ease;
    return wrap01(cur);
}

static float breathe_wave(float phase01) {
    phase01 = wrap01(phase01);
    const float PI = 3.14159265358979323846f;
    return 0.5f * (1.0f + cosf(2.0f * PI * phase01));
}

static void hue_to_rgb_full(float h01, int *out_r, int *out_g, int *out_b) {
    h01 = wrap01(h01);
    float hh = h01 * 6.0f;
    float x = 1.0f - fabsf(fmodf(hh, 2.0f) - 1.0f);
    float r = 0.0f, g = 0.0f, b = 0.0f;
    if      (hh < 1.0f) { r = 1.0f; g = x;    b = 0.0f; }
    else if (hh < 2.0f) { r = x;    g = 1.0f; b = 0.0f; }
    else if (hh < 3.0f) { r = 0.0f; g = 1.0f; b = x;    }
    else if (hh < 4.0f) { r = 0.0f; g = x;    b = 1.0f; }
    else if (hh < 5.0f) { r = x;    g = 0.0f; b = 1.0f; }
    else                { r = 1.0f; g = 0.0f; b = x;    }
    *out_r = clamp255((int)(r * 255.0f + 0.5f));
    *out_g = clamp255((int)(g * 255.0f + 0.5f));
    *out_b = clamp255((int)(b * 255.0f + 0.5f));
}

static void bright_rgb_edge_cycle(float t01, int *out_r, int *out_g, int *out_b) {
    t01 = wrap01(t01);
    float scaled = t01 * 6.0f;
    int seg = (int)floorf(scaled);
    float u = scaled - (float)seg;
    int up = (int)(u * 255.0f + 0.5f);
    int dn = 255 - up;
    int r = 0, g = 0, b = 0;
    switch (seg) {
        case 0: r = 255; g = up;  b = 0;   break;
        case 1: r = dn;  g = 255; b = 0;   break;
        case 2: r = 0;   g = 255; b = up;  break;
        case 3: r = 0;   g = dn;  b = 255; break;
        case 4: r = up;  g = 0;   b = 255; break;
        default:
        case 5: r = 255; g = 0;   b = dn;  break;
    }
    *out_r = r; *out_g = g; *out_b = b;
}

static int speed_to_ms_exp(int speed_0_255, int min_ms, int max_ms) {
    int s = clampi(speed_0_255, 0, 255);
    float t = (float)s / 255.0f;
    if (min_ms < 1) min_ms = 1;
    if (max_ms < min_ms) max_ms = min_ms;
    float ratio = (float)min_ms / (float)max_ms;
    float msf = (float)max_ms * powf(ratio, t);
    return clampi((int)(msf + 0.5f), min_ms, max_ms);
}

/* ---------------- Layout helpers for the effects ---------------- */

/* Position along a strip, 0..1 in the direction the animations travel
 * (owner-checked on the console: the top strip runs from index 0 up, the
 * shoulder strip from L1 to R1). */
static float strip_x(int idx) {
    if (idx >= STRIP_START && idx < STRIP_START + STRIP_COUNT)
        return (float)(idx - STRIP_START) / (float)(STRIP_COUNT - 1);
    if (idx >= SHOULDER_START && idx < SHOULDER_START + SHOULDER_COUNT)
        return (float)(SHOULDER_START + SHOULDER_COUNT - 1 - idx) / (float)(SHOULDER_COUNT - 1);
    if (idx == F1_IDX) return 0.25f;
    if (idx == F2_IDX) return 0.75f;
    return 0.0f;
}

/* Ring slot 0..3 (top-left, counter-clockwise), or -1 for a strip LED. */
static int ring_slot(int idx) {
    if (idx >= LRING_START && idx < LRING_START + RING_COUNT) return idx - LRING_START;
    if (idx >= RRING_START && idx < RRING_START + RING_COUNT) return idx - RRING_START;
    return -1;
}

/* Rainbow hue offset: one full hue turn around each ring (swirl), and half a
 * turn across the console for the strips and buttons (scroll). */
static float led_rainbow_offset(int idx) {
    int slot = ring_slot(idx);
    if (slot >= 0) return (float)slot / (float)RING_COUNT;
    return 0.5f * strip_x(idx);
}

/* Chase: how much of the moving highlight (0..1) this LED shows at phase
 * 0..1. The highlight has a continuous position and lights the LEDs it
 * passes in proportion to their distance (wrapping at the ends), so it
 * glides instead of stepping a whole LED at a time. */
static float chase_weight_at(float here, float pos, int count) {
    float d = fabsf(here - pos);
    if (d > (float)count * 0.5f) d = (float)count - d;   /* wrap */
    float w = 1.0f - d;                                  /* one LED wide */
    return w > 0.0f ? w : 0.0f;
}

static float led_chase_weight(int idx, float phase) {
    int slot = ring_slot(idx);
    if (slot >= 0)
        return chase_weight_at((float)slot, phase * RING_COUNT, RING_COUNT);
    if (idx == F1_IDX || idx == F2_IDX) {
        /* light up as the strip highlight crosses the middle */
        float pos = phase * STRIP_COUNT;
        return chase_weight_at((float)(STRIP_COUNT - 1) * 0.5f, pos, STRIP_COUNT);
    }
    int count = (idx >= SHOULDER_START) ? SHOULDER_COUNT : STRIP_COUNT;
    float here = strip_x(idx) * (float)(count - 1);
    return chase_weight_at(here, phase * count, count);
}

/* ---------------- Effect state + renderer ---------------- */

typedef struct {
    int active_effect;
    long long start_ns;
    float curT[NUM_LEDS], tgtT[NUM_LEDS];
    float twinkle_ease;
} effect_state_t;

static void effect_reset(effect_state_t *st, int effect_value, long long now_ns) {
    if (!st) return;
    st->active_effect = effect_value;
    st->start_ns = now_ns;
    st->twinkle_ease = 0.12f;
    for (int i = 0; i < NUM_LEDS; i++) {
        float v = rnd_f01();
        st->curT[i] = st->tgtT[i] = v;
    }
}

static void effect_render_frame(int effect_value,
                                effect_state_t *st,
                                long long now_ns,
                                int speed_0_255,
                                int level_1_100,
                                int main_r, int main_g, int main_b,
                                int follow_r, int follow_g, int follow_b,
                                uint8_t out[NUM_LEDS * 3]) {
    memset(out, 0, NUM_LEDS * 3);

    if (!st || st->active_effect != effect_value)
        effect_reset(st, effect_value, now_ns);

    long long elapsed_ns = now_ns - st->start_ns;
    if (elapsed_ns < 0) elapsed_ns = 0;
    const long long MS = 1000000LL;

    if (effect_value == 1) {
        int cycle_ms = speed_to_ms_exp(speed_0_255, 1200, 9000);
        long long cyc_ns = (long long)cycle_ms * MS;
        float t = (cyc_ns > 0) ? (float)(elapsed_ns % cyc_ns) / (float)cyc_ns : 0.0f;

        for (int idx = 0; idx < NUM_LEDS; idx++) {
            /* strips and buttons scroll left to right, rings swirl */
            float h = t + led_rainbow_offset(idx);
            int r, g, b;
            hue_to_rgb_full(h, &r, &g, &b);
            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);
            set_pixel(out, idx, r, g, b);
        }
        return;
    }

    if (effect_value == 2) {
        int cycle_ms = speed_to_ms_exp(speed_0_255, 1400, 12000);
        long long cyc_ns = (long long)cycle_ms * MS;
        float t = (cyc_ns > 0) ? (float)(elapsed_ns % cyc_ns) / (float)cyc_ns : 0.0f;

        int r, g, b;
        bright_rgb_edge_cycle(t, &r, &g, &b);
        apply_calibration(&r, &g, &b);
        scale_level(&r, &g, &b, level_1_100);
        fill_all_solid(out, r, g, b);
        return;
    }

    if (effect_value == 3) {
        int rate = (speed_0_255 * 100 + 127) / 255;
        rate = clampi(rate, 0, 100);
        if (rate == 0) rate = 5;

        for (int p = 0; p < NUM_LEDS; p++) {
            if ((rand() % 100) < rate) st->tgtT[p] = rnd_f01();
            st->curT[p] = approach_circular(st->curT[p], st->tgtT[p], st->twinkle_ease);

            int r, g, b;
            bright_rgb_edge_cycle(st->curT[p], &r, &g, &b);
            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);
            set_pixel(out, p, r, g, b);
        }
        return;
    }

    if (effect_value == 4) {
        int period_ms = speed_to_ms_exp(speed_0_255, 900, 7000);
        long long per_ns = (long long)period_ms * MS;
        float phase = (per_ns > 0) ? (float)(elapsed_ns % per_ns) / (float)per_ns : 0.0f;
        float w = breathe_wave(phase);

        int r = clamp255((int)((float)main_r * w + 0.5f));
        int g = clamp255((int)((float)main_g * w + 0.5f));
        int b = clamp255((int)((float)main_b * w + 0.5f));
        apply_calibration(&r, &g, &b);
        scale_level(&r, &g, &b, level_1_100);
        fill_all_solid(out, r, g, b);
        return;
    }

    // 5 = chase
    {
        int cycle_ms = speed_to_ms_exp(speed_0_255, 700, 8000);
        long long cyc_ns = (long long)cycle_ms * MS;
        /* One highlight per group, all on the same clock: it walks the
         * top strip and the shoulder strip left to right and goes round
         * each stick ring; F1/F2 flash as the strip highlight passes the
         * middle. */
        float phase = (cyc_ns > 0) ? (float)(elapsed_ns % cyc_ns) / (float)cyc_ns : 0.0f;

        float base_dim = 0.35f;
        int br = clamp255((int)((float)main_r * base_dim + 0.5f));
        int bg = clamp255((int)((float)main_g * base_dim + 0.5f));
        int bb = clamp255((int)((float)main_b * base_dim + 0.5f));

        for (int i = 0; i < NUM_LEDS; i++) {
            float w = led_chase_weight(i, phase);
            int r = clamp255((int)((float)br + (float)(follow_r - br) * w + 0.5f));
            int g = clamp255((int)((float)bg + (float)(follow_g - bg) * w + 0.5f));
            int b = clamp255((int)((float)bb + (float)(follow_b - bb) * w + 0.5f));
            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);
            set_pixel(out, i, r, g, b);
        }
    }
}

/* ---------------- Follow glide ---------------- */

/* The screen sampler updates rgb_hex only every so often and jumps to each
 * new colour, so follow mode eases the LEDs towards the latest colour at
 * 60 fps instead: exponential approach with time constant FOLLOW_TAU_S
 * (95 % of the way in about three of them), smooth however rarely or
 * suddenly the target moves. The first colour after a reset is taken as is. */
#define FOLLOW_TAU_S 0.12f
static bool g_glide_valid = false;
static float g_glide_r, g_glide_g, g_glide_b;
static long long g_glide_ns = 0;

static void follow_glide_reset(void) {
    g_glide_valid = false;
}

static void follow_glide(int *r, int *g, int *b, long long now_ns) {
    if (!g_glide_valid) {
        g_glide_r = (float)*r; g_glide_g = (float)*g; g_glide_b = (float)*b;
        g_glide_ns = now_ns;
        g_glide_valid = true;
        return;
    }
    float dt = (float)(now_ns - g_glide_ns) / 1e9f;
    g_glide_ns = now_ns;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.5f) dt = 0.5f;               /* after a stall, do not overshoot time */
    float a = 1.0f - expf(-dt / FOLLOW_TAU_S);
    g_glide_r += ((float)*r - g_glide_r) * a;
    g_glide_g += ((float)*g - g_glide_g) * a;
    g_glide_b += ((float)*b - g_glide_b) * a;
    *r = clamp255((int)(g_glide_r + 0.5f));
    *g = clamp255((int)(g_glide_g + 0.5f));
    *b = clamp255((int)(g_glide_b + 0.5f));
}

/* ---------------- Static keep-alive ---------------- */

/* Static colours are re-sent once a second: the MCU may have been power
 * cycled (sleep) or knocked out of step by a short frame, and one good frame
 * puts it right. The hardware ceiling property is re-read at the same pace. */
static bool static_refresh_due(long long now_ns) {
    if (now_ns - g_last_send_ns < 1000000000LL) return false;
    refresh_hw_max();
    return true;
}

/* ---------------- Cache reset helpers ---------------- */

static void follow_glide_reset(void);

static void reset_color_caches(void) {
    follow_glide_reset();
    last_unified_valid = 0;
    last_split_valid = 0;
}

/* ---------------- Signals ---------------- */

static volatile sig_atomic_t g_run = 1;
static void on_sig(int sig) {
    (void)sig;
    g_run = 0;
}

/* ---------------- One-shot blank ---------------- */

/* gammargb --off
 * Writes an all-zero frame to the MCU, then powers the LED rails down and
 * exits. Used by the init "led_off" service when persist.gammaos.rgb.enable=0.
 *
 * init issues "stop gammargb" immediately before "start led_off", so a
 * previous animator instance may still be alive (and pushing coloured frames)
 * for a few milliseconds. Push the zero frame repeatedly for ~400ms so the
 * final blank wins the race once init reaps the animator. */
static int run_off_mode(void) {
    if (ledc_init() != 0) return 1;
    for (int i = 0; i < 16; i++) {
        (void)push_off();
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 25 * 1000000L; /* 25ms */
        nanosleep(&ts, NULL);
    }
    (void)push_off();
    ledc_close();
    /* LEDs dark and unpowered; the MCU rails stay up for the pad. */
    ledswitch_set("LED_POWER_GPIO", 0);
    ledswitch_set("SUB_FAN_EN", 0);
    return 0;
}

/* ---------------- Main ---------------- */

int main(int argc, char **argv) {
    srand((unsigned)time(NULL) ^ (unsigned)getpid());

    for (int i = 1; i < argc; i++) {
        if (argv[i] && strcmp(argv[i], "--off") == 0)
            return run_off_mode();
    }

    bool want_rt = false;
    int argi = 1;

    if (argi < argc && argv[argi] && argv[argi][0] && argv[argi][0] != '-') {
        g_prop = argv[argi];
        argi++;
    }
    if (argi < argc && argv[argi] && argv[argi][0] && argv[argi][0] != '-') {
        int fps = atoi(argv[argi]);
        if (fps > 0 && fps <= 240) g_fps = fps;
        argi++;
    }
    for (int i = argi; i < argc; ++i) {
        const char *a = argv[i];
        if (!a || !*a) continue;

        if (strcmp(a, "--rt") == 0) {
            want_rt = true;
        } else if (strcmp(a, "--enable-each") == 0) {
            g_enable_each = true;
        } else if (strncmp(a, "--maxb=", 7) == 0) {
            g_maxb = clamp255(atoi(a + 7));
        } else if (strncmp(a, "--gain-r=", 9) == 0) {
            g_gain_r = parse_float(a + 9, g_gain_r);
        } else if (strncmp(a, "--gain-g=", 9) == 0) {
            g_gain_g = parse_float(a + 9, g_gain_g);
        } else if (strncmp(a, "--gain-b=", 9) == 0) {
            g_gain_b = parse_float(a + 9, g_gain_b);
        } else if (strncmp(a, "--hue-r=", 8) == 0) {
            g_hue_r = parse_float(a + 8, g_hue_r);
        } else if (strncmp(a, "--hue-g=", 8) == 0) {
            g_hue_g = parse_float(a + 8, g_hue_g);
        } else if (strncmp(a, "--hue-b=", 8) == 0) {
            g_hue_b = parse_float(a + 8, g_hue_b);
        } else if (strncmp(a, "--c-green=", 10) == 0) {
            g_c_wg = parse_float(a + 10, g_c_wg);
        } else if (strncmp(a, "--c-blue=", 9) == 0) {
            g_c_wb = parse_float(a + 9, g_c_wb);
        } else if (strncmp(a, "--m-red=", 8) == 0) {
            g_m_wr = parse_float(a + 8, g_m_wr);
        } else if (strncmp(a, "--m-blue=", 9) == 0) {
            g_m_wb = parse_float(a + 9, g_m_wb);
        } else if (strncmp(a, "--y-red=", 8) == 0) {
            g_y_wr = parse_float(a + 8, g_y_wr);
        } else if (strncmp(a, "--y-green=", 10) == 0) {
            g_y_wg = parse_float(a + 10, g_y_wg);
        }
    }

    if (g_fps <= 0) g_fps = 120;

    if (want_rt) {
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = 2;
        (void)sched_setscheduler(0, SCHED_FIFO, &sp);

        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(0, &set);
        (void)sched_setaffinity(0, sizeof(set), &set);
    }

    if (ledc_init() != 0) return 1;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    bool last_screen_on = is_screen_on();

    effect_state_t eff;
    memset(&eff, 0, sizeof(eff));
    eff.active_effect = 0;

    effect_sel_t sel0 = read_effect_sel();
    bool split0 = (sel0.effect_is_none && read_split_enabled());
    run_mode_t mode0 = (sel0.effect_value >= 1 && sel0.effect_value <= 5) ? MODE_EFFECT :
                       (split0 ? MODE_SPLIT : MODE_UNIFIED);
    bool follow0 = (mode0 == MODE_UNIFIED) ? sel0.effect_is_follow : false;

    last_mode = (run_mode_t)-1;
    last_effect_value = 0;
    last_follow_mode = false;
    reset_color_caches();

    if (last_screen_on) {
        if (mode0 == MODE_EFFECT) {
            effect_reset(&eff, sel0.effect_value, mono_ns());
            int speed = get_effect_speed();
            int level = get_effect_led_level();
            int main_r = 0, main_g = 0, main_b = 0;
            (void)read_prop_hex_rgb(g_prop, &main_r, &main_g, &main_b, "#000000");
            int fol_r = 255, fol_g = 255, fol_b = 255;
            (void)read_prop_hex_rgb(g_prop_follow, &fol_r, &fol_g, &fol_b, "#FFFFFF");
            uint8_t frame[NUM_LEDS * 3];
            effect_render_frame(sel0.effect_value, &eff, mono_ns(), speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                frame);
            (void)send_frame(frame);
        } else if (mode0 == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0, Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);
            (void)push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb);
        } else {
            int r = 0, g = 0, b = 0;
            if (follow0)
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
            else
                read_unified_static_color(&r, &g, &b);
            (void)push_solid_both(r, g, b);
            uint8_t want[NUM_LEDS * 3];
            int rc = r, gc = g, bc = b;
            apply_calibration(&rc, &gc, &bc);
            fill_all_solid(want, rc, gc, bc);
            memcpy(last_unified_frame, want, sizeof(last_unified_frame));
            last_unified_valid = 1;
        }
    } else {
        leds_sleep();
    }

    int active_fps = (mode0 == MODE_EFFECT) ? 60 : g_fps;
    long frame_ns = (active_fps > 0) ? (1000000000L / active_fps) : 16666666L;
    long long deadline_ns = mono_ns() + frame_ns;

    while (g_run) {
        bool screen_on = is_screen_on();
        long long now_ns = mono_ns();

        if (!screen_on) {
            if (last_screen_on) {
                leds_sleep();
                reset_color_caches();
                eff.active_effect = 0;
                last_mode = (run_mode_t)-1;
                last_effect_value = 0;
                last_follow_mode = false;
            }
            last_screen_on = false;
            if (now_ns < deadline_ns) {
                struct timespec ts;
                ts.tv_sec = (time_t)(deadline_ns / 1000000000LL);
                ts.tv_nsec = (long)(deadline_ns % 1000000000LL);
                while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) { }
            }
            deadline_ns += frame_ns;
            continue;
        }

        if (!last_screen_on && screen_on) {
            leds_wake();
            reset_color_caches();
            eff.active_effect = 0;
            last_mode = (run_mode_t)-1;
            last_effect_value = 0;
            last_follow_mode = false;
        }
        last_screen_on = true;

        effect_sel_t sel = read_effect_sel();
        bool split = (sel.effect_is_none && read_split_enabled());
        run_mode_t mode =
            (sel.effect_value >= 1 && sel.effect_value <= 5) ? MODE_EFFECT :
            (split ? MODE_SPLIT : MODE_UNIFIED);
        bool follow_mode = (mode == MODE_UNIFIED) ? sel.effect_is_follow : false;

        /* Effects and follow mode animate at 60 fps; static colours poll. */
        int want_fps = (mode == MODE_EFFECT || (mode == MODE_UNIFIED && follow_mode)) ? 60 : g_fps;
        if (want_fps != active_fps) {
            active_fps = want_fps;
            frame_ns = (active_fps > 0) ? (1000000000L / active_fps) : 16666666L;
            deadline_ns = now_ns + frame_ns;
        }

        if (mode != last_mode ||
            (mode == MODE_EFFECT && sel.effect_value != last_effect_value) ||
            (mode == MODE_UNIFIED && follow_mode != last_follow_mode)) {

            reset_color_caches();
            if (mode == MODE_EFFECT)
                effect_reset(&eff, sel.effect_value, now_ns);
            else
                eff.active_effect = 0;

            last_mode = mode;
            last_effect_value = (mode == MODE_EFFECT) ? sel.effect_value : 0;
            last_follow_mode = follow_mode;
        }

        if (mode == MODE_EFFECT) {
            int speed = get_effect_speed();
            int level = get_effect_led_level();
            int main_r = 0, main_g = 0, main_b = 0;
            (void)read_prop_hex_rgb(g_prop, &main_r, &main_g, &main_b, "#000000");
            int fol_r = 255, fol_g = 255, fol_b = 255;
            (void)read_prop_hex_rgb(g_prop_follow, &fol_r, &fol_g, &fol_b, "#FFFFFF");

            uint8_t frame[NUM_LEDS * 3];
            effect_render_frame(sel.effect_value, &eff, now_ns, speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                frame);
            (void)send_frame(frame);
        } else if (mode == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0, Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);

            uint8_t want_split[NUM_LEDS * 3];
            int Lr_c = Lr, Lg_c = Lg, Lb_c = Lb;
            int Rr_c = Rr, Rg_c = Rg, Rb_c = Rb;
            apply_calibration(&Lr_c, &Lg_c, &Lb_c);
            apply_calibration(&Rr_c, &Rg_c, &Rb_c);
            for (int i = 0; i < NUM_LEDS; i++) {
                if (g_left_side[i]) set_pixel(want_split, i, Lr_c, Lg_c, Lb_c);
                else                set_pixel(want_split, i, Rr_c, Rg_c, Rb_c);
            }

            if (!last_split_valid || static_refresh_due(now_ns) ||
                memcmp(want_split, last_split_frame, sizeof(want_split)) != 0) {
                if (push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb) == 0) {
                    memcpy(last_split_frame, want_split, sizeof(want_split));
                    last_split_valid = 1;
                }
            }
        } else {
            int r = 0, g = 0, b = 0;
            if (follow_mode) {
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
                follow_glide(&r, &g, &b, now_ns);
            } else {
                follow_glide_reset();
                read_unified_static_color(&r, &g, &b);
            }

            uint8_t want_frame[NUM_LEDS * 3];
            int rc = r, gc = g, bc = b;
            apply_calibration(&rc, &gc, &bc);
            fill_all_solid(want_frame, rc, gc, bc);

            if (!last_unified_valid || static_refresh_due(now_ns) ||
                memcmp(want_frame, last_unified_frame, sizeof(want_frame)) != 0) {
                if (push_solid_both(r, g, b) == 0) {
                    memcpy(last_unified_frame, want_frame, sizeof(want_frame));
                    last_unified_valid = 1;
                }
            }
        }

        now_ns = mono_ns();
        if (now_ns < deadline_ns) {
            struct timespec ts;
            ts.tv_sec = (time_t)(deadline_ns / 1000000000LL);
            ts.tv_nsec = (long)(deadline_ns % 1000000000LL);
            while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) { }
        }
        deadline_ns += frame_ns;
    }

    (void)push_off();
    ledc_close();
    return 0;
}

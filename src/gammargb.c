// gammargb.c
// TrimUI Brick: Property-driven 14-LED RGB driver via /dev/sunxi_ledc_ctrl
//
// Hardware:
// - 14 addressable LEDs on an Allwinner LEDC chain (MMIO 0x05018000, PE5)
// - /dev/sunxi_ledc_ctrl: write(fd, buf, NUM_LEDS) -- count is LEDs, not bytes
//   Driver reads count*4 bytes from buf (one XRGB word per LED).
// - GPIO preconditions (PE1/PE2 HIGH for level shifter, PD11 HIGH for chain
//   power) are handled by DTB regulator nodes at boot. A fallback
//   sunxi_dump/write path sets them if DTB regulators are absent.
//
// Chain layout (output_mode=GRB in DTB):
//   Index 0..7  Centre strip  RGB chips (need R<->G pre-swap to compensate)
//   Index 8     F2 button     RGB chip
//   Index 9     F1 button     RGB chip
//   Index 10    L1 ring       GRB chip (direct, matches wire order)
//   Index 11    L2 ring       GRB chip
//   Index 12    R2 ring       GRB chip
//   Index 13    R1 ring       GRB chip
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
#include <time.h>
#include <unistd.h>

/* ---------------- Hardware constants ---------------- */

#define LEDC_DEVICE       "/dev/sunxi_ledc_ctrl"
#define DUMP_WRITE_PATH   "/sys/class/sunxi_dump/write"
#define NUM_LEDS          14

/* Zone indices */
#define CENTRE_START  0
#define CENTRE_END    7
#define F2_IDX        8
#define F1_IDX        9
#define L1_IDX        10
#define L2_IDX        11
#define R2_IDX        12
#define R1_IDX        13

/* Left side = centre + F1 + F2 + L1 + L2  (indices 0..11) */
#define LEFT_COUNT  12
/* Right side = R2 + R1 (indices 12..13) */
#define RIGHT_START 12
#define RIGHT_COUNT 2

static int g_ledc_fd = -1;
static int g_maxb = 255;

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
static uint8_t last_left_frame[LEFT_COUNT * 3];
static uint8_t last_right_frame[RIGHT_COUNT * 3];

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

/* ---------------- LEDC hardware helpers ---------------- */

static int dump_write(unsigned long addr, unsigned long val) {
    int fd = open(DUMP_WRITE_PATH, O_WRONLY);
    if (fd < 0) return -1;
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "0x%08lx 0x%08lx\n", addr, val);
    int rc = write(fd, buf, n);
    close(fd);
    return rc < 0 ? -1 : 0;
}

static int gpio_configure(void) {
    if (dump_write(0x0300B090, 0x77577117) < 0) return -1;
    if (dump_write(0x0300B0A0, 0x00000006) < 0) return -1;
    if (dump_write(0x0300B070, 0x00001744) < 0) return -1;
    if (dump_write(0x0300B07C, 0x007ff800) < 0) return -1;
    return 0;
}

static inline uint32_t encode_pixel(int idx, uint8_t r, uint8_t g, uint8_t b) {
    int maxb = clamp255(g_maxb);
    if (r > maxb) r = (uint8_t)maxb;
    if (g > maxb) g = (uint8_t)maxb;
    if (b > maxb) b = (uint8_t)maxb;

    if (idx >= 0 && idx <= 9)
        return ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
    return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}

static int send_frame(const uint8_t pixels[NUM_LEDS * 3]) {
    if (g_ledc_fd < 0) return -1;

    uint32_t frame[NUM_LEDS];
    for (int i = 0; i < NUM_LEDS; i++) {
        int base = i * 3;
        frame[i] = encode_pixel(i,
                                pixels[base + 0],
                                pixels[base + 1],
                                pixels[base + 2]);
    }
    ssize_t n = write(g_ledc_fd, frame, NUM_LEDS);
    return n < 0 ? -1 : 0;
}

static int ledc_init(void) {
    (void)gpio_configure();

    g_ledc_fd = open(LEDC_DEVICE, O_WRONLY);
    if (g_ledc_fd < 0) {
        fprintf(stderr, "open(%s): %s\n", LEDC_DEVICE, strerror(errno));
        return -1;
    }
    return 0;
}

static void ledc_close(void) {
    if (g_ledc_fd >= 0) { close(g_ledc_fd); g_ledc_fd = -1; }
}

/* ---------------- Frame encoding helpers ---------------- */

static void set_pixel(uint8_t frame[NUM_LEDS * 3], int idx, int r, int g, int b) {
    if (idx < 0 || idx >= NUM_LEDS) return;
    int base = idx * 3;
    frame[base + 0] = (uint8_t)clamp255(r);
    frame[base + 1] = (uint8_t)clamp255(g);
    frame[base + 2] = (uint8_t)clamp255(b);
}

static void fill_solid(uint8_t *frame, int count, int r, int g, int b) {
    for (int i = 0; i < count; i++) {
        int base = i * 3;
        frame[base + 0] = (uint8_t)clamp255(r);
        frame[base + 1] = (uint8_t)clamp255(g);
        frame[base + 2] = (uint8_t)clamp255(b);
    }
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
    for (int i = 0; i < LEFT_COUNT; i++)
        set_pixel(frame, i, lr, lg, lb);
    for (int i = RIGHT_START; i < NUM_LEDS; i++)
        set_pixel(frame, i, rr, rg, rb);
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
            float h = t + ((float)idx / (float)NUM_LEDS);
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
        int pos = 0;
        if (cyc_ns > 0) {
            long long step_ns = cyc_ns / NUM_LEDS;
            if (step_ns < 1) step_ns = 1;
            pos = (int)((elapsed_ns / step_ns) % NUM_LEDS);
        }

        float base_dim = 0.35f;
        int br = clamp255((int)((float)main_r * base_dim + 0.5f));
        int bg = clamp255((int)((float)main_g * base_dim + 0.5f));
        int bb = clamp255((int)((float)main_b * base_dim + 0.5f));

        for (int i = 0; i < NUM_LEDS; i++) {
            int r = br, g = bg, b = bb;
            if (i == pos) {
                r = follow_r; g = follow_g; b = follow_b;
            }
            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);
            set_pixel(out, i, r, g, b);
        }
    }
}

/* ---------------- Cache reset helpers ---------------- */

static void reset_color_caches(void) {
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
 * Opens the LEDC chain and writes an all-zero frame, then exits. This is the
 * only way to actually darken the 14 addressable LEDs: they are driven solely
 * through /dev/sunxi_ledc_ctrl, so writing 0 to the per-LED /sys/class/leds
 * brightness nodes does nothing to them. Used by the init "led_off" service
 * when persist.gammaos.rgb.enable=0.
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
        (void)push_off();
    }

    int active_fps = (mode0 == MODE_EFFECT) ? 60 : g_fps;
    long frame_ns = (active_fps > 0) ? (1000000000L / active_fps) : 16666666L;
    long long deadline_ns = mono_ns() + frame_ns;

    while (g_run) {
        bool screen_on = is_screen_on();
        long long now_ns = mono_ns();

        if (!screen_on) {
            if (last_screen_on) {
                (void)push_off();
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

        int want_fps = (mode == MODE_EFFECT) ? 60 : g_fps;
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

            uint8_t want_left[LEFT_COUNT * 3];
            uint8_t want_right[RIGHT_COUNT * 3];
            int Lr_c = Lr, Lg_c = Lg, Lb_c = Lb;
            int Rr_c = Rr, Rg_c = Rg, Rb_c = Rb;
            apply_calibration(&Lr_c, &Lg_c, &Lb_c);
            apply_calibration(&Rr_c, &Rg_c, &Rb_c);
            fill_solid(want_left,  LEFT_COUNT,  Lr_c, Lg_c, Lb_c);
            fill_solid(want_right, RIGHT_COUNT, Rr_c, Rg_c, Rb_c);

            if (!last_split_valid ||
                memcmp(want_left,  last_left_frame,  sizeof(want_left))  != 0 ||
                memcmp(want_right, last_right_frame, sizeof(want_right)) != 0) {

                if (push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb) == 0) {
                    memcpy(last_left_frame,  want_left,  sizeof(want_left));
                    memcpy(last_right_frame, want_right, sizeof(want_right));
                    last_split_valid = 1;
                }
            }
        } else {
            int r = 0, g = 0, b = 0;
            if (follow_mode)
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
            else
                read_unified_static_color(&r, &g, &b);

            uint8_t want_frame[NUM_LEDS * 3];
            int rc = r, gc = g, bc = b;
            apply_calibration(&rc, &gc, &bc);
            fill_all_solid(want_frame, rc, gc, bc);

            if (!last_unified_valid ||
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

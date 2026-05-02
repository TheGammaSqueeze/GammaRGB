// gammargb.c
// Mangmi Air X: Property-driven joystick ring LED driver via AW20036 sysfs
//
// Hardware interface:
// - Two AW20036 LED matrix drivers, one per ring, exposed at:
//     /sys/class/leds/aw20036_led_l   (LEFT  ring)
//     /sys/class/leds/aw20036_led_r   (RIGHT ring)
// - Each ring exposes 8 RGB LEDs (LED0..LED7) controlled via tcrgball:
//     "FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB"
//   The 8 tokens are written per LED in left-to-right order; the leading
//   "FF" is the alpha byte (always 0xFF).
// - Writing all-zero pixels sets state=0 on the chip (LEDs fully off);
//   any non-zero token brings state back to 1 automatically.
// - The init sequence below mirrors the original AirX driver to keep the
//   chip in user-controlled-frame mode (effect=0x00) with hwen=1 and the
//   global brightness register at full.
//
// Properties:
// - persist.gammaos.primary.rgb_hex            (main color, sampler-scaled in follow paths)
// - persist.gammaos.primary.rgb_hex_custom     (user-chosen unscaled main color for static)
// - persist.gammaos.primary.rgb_hex_follow     (secondary "follow" color used by effects 1-5)
// - persist.gammaos.rgb.effect                 ("none", "follow", or "1".."5")
// - persist.gammaos.rgb.color_split            ("1" enables split in static "none" only)
// - persist.gammaos.rgb.left_hex               (sampler-scaled left ring color in split static)
// - persist.gammaos.rgb.right_hex              (sampler-scaled right ring color in split static)
// - persist.gammaos.rgb.left_hex_custom        (user-chosen unscaled left ring color)
// - persist.gammaos.rgb.right_hex_custom       (user-chosen unscaled right ring color)
// - sys.screen.state                           ("on"/"off")
//
// Effect tuning properties:
// - persist.gammaos.rgb.effect_speed           (0..255, default 20)
// - persist.gammaos.rgb.led_brightness         (0..255, default 255) - manual LED slider
// - persist.gammaos.rgb.min_led_brightness     (0..255, default 14) - floor for non-black colors
// - persist.gammaos.rgb.scale_with_brightness  ("1" follows screen brightness via sampler)
// - debug.tracing.screen_brightness            (0.0..1.0)
//
// Brightness model:
// - Effects 1..5 render frames in user space at 60 FPS. The daemon multiplies
//   the per-pixel RGB by scale_level(level_1_100). When scale_with_brightness
//   == 1 the level comes from debug.tracing.screen_brightness; otherwise it is
//   derived from led_brightness (0..255 mapped to 1..100).
// - Static modes ("none", "none"+split, and unrecognized non-empty effect
//   strings) write a single frame per change. When scale_with_brightness == 1
//   the daemon reads the sampler-scaled rgb_hex / left_hex / right_hex and
//   avoids any extra scaling so it does not race the sampler. Otherwise the
//   daemon reads the unscaled rgb_hex_custom / left_hex_custom / right_hex_custom
//   and multiplies the RGB channels itself by led_brightness/255, with a
//   min_led_brightness floor so low slider values dim but do not extinguish a
//   non-black colour.
// - Follow mode ("follow") always reads rgb_hex; the GammaRgbSampler in
//   SurfaceFlinger owns brightness for that path.
//
// Modes:
// - effect == "none" (or missing/empty): static mode
//     * If color_split == "1": split static using left/right hex (custom or sampler-scaled)
//     * Else: unified static using rgb_hex / rgb_hex_custom (immediate update on change)
// - effect == "follow": unified follow mode using rgb_hex with smooth fades
// - effect == "1".."5": animated effects at 60 FPS (always writes frames)
//
// Effect mapping (user-space animations):
//   1 = swirl    (rainbow swirl around ring)
//   2 = fade     (all LEDs same color, vivid RGB-edge cycle)
//   3 = twinkle  (per-LED vivid colors with smooth easing on RGB-edge cycle)
//   4 = breath   (all LEDs breathe using main color from rgb_hex)
//   5 = chase    (dim base main + moving highlight of follow color)
//
// CLI:
//   gammargb [prop] [fps] [flags...]
//     prop: overrides unified main color property (default persist.gammaos.primary.rgb_hex)
//     fps : poll FPS for non-effect modes only (default 30). Effects always run at 60 FPS.
// Flags:
//   --rt
//   --maxb=N          (0..255, clamp per-channel maximum, default 255)
//   --enable-each     (accepted for compatibility, ignored on this device)
//   Calibration flags:
//     --gain-r=F   --gain-g=F   --gain-b=F
//     --hue-r=F    --hue-g=F    --hue-b=F
//     --c-green=F  --c-blue=F
//     --m-red=F    --m-blue=F
//     --y-red=F    --y-green=F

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
#include <sys/system_properties.h> // __system_property_get, PROP_VALUE_MAX
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

/* ---------------- AW20036 sysfs base paths ---------------- */
#define AW_LEFT_BASE   "/sys/class/leds/aw20036_led_l"
#define AW_RIGHT_BASE  "/sys/class/leds/aw20036_led_r"

/* ---------------- AW write cadence ---------------- */
#define STAGGER_US 1000   /* gap between LEFT and RIGHT writes */
#define LEDS_PER_RING 8

#define FADE_STEPS 60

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

static const char *g_led_bri_prop     = "persist.gammaos.rgb.led_brightness";       // 0..255
static const char *g_min_led_bri_prop = "persist.gammaos.rgb.min_led_brightness";   // 0..255
static const char *g_scale_prop       = "persist.gammaos.rgb.scale_with_brightness";
static const char *g_speed_prop       = "persist.gammaos.rgb.effect_speed";         // 0..255
static const char *g_bright_prop      = "debug.tracing.screen_brightness";          // 0.0..1.0

/* ---------------- Poll FPS ---------------- */

static int g_fps = 30;
static bool g_enable_each = false; // accepted for compatibility, ignored

/* ---------------- AW20036 file descriptors ---------------- */

static int l_trig=-1, r_trig=-1;
static int l_hwen=-1, r_hwen=-1;
static int l_bri=-1,  r_bri=-1;
static int l_reg=-1,  l_all=-1;
static int l_eff=-1,  r_eff=-1;
static int l_tcb=-1,  r_tcb=-1;

/* ---------------- Caches ---------------- */

// Last per-ring frame caches in raw RGB bytes. -1 in any byte forces a re-push.
static int last_unified_valid = 0;
static uint8_t last_unified_frame[LEDS_PER_RING * 3];

static int last_split_valid = 0;
static uint8_t last_left_frame[LEDS_PER_RING * 3];
static uint8_t last_right_frame[LEDS_PER_RING * 3];

typedef enum {
    MODE_UNIFIED = 0,
    MODE_SPLIT   = 1,
    MODE_EFFECT  = 2,
} run_mode_t;

static run_mode_t last_mode = (run_mode_t)-1;
static int last_effect_value = 0;
static bool last_follow_mode = false;

/* ---------------- Calibration controls ---------------- */

static float g_gain_r = 1.0f, g_gain_g = 1.0f, g_gain_b = 1.0f;
static float g_hue_r  = 0.0f, g_hue_g  = 0.0f, g_hue_b  = 0.0f;
static float g_c_wg   = 1.0f, g_c_wb   = 1.0f;
static float g_m_wr   = 1.0f, g_m_wb   = 1.0f;
static float g_y_wr   = 1.0f, g_y_wg   = 1.0f;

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

    r *= g_gain_r;
    g *= g_gain_g;
    b *= g_gain_b;

    if (r < 0.0f) r = 0.0f;
    if (g < 0.0f) g = 0.0f;
    if (b < 0.0f) b = 0.0f;

    {
        float y = (r < g) ? r : g;
        if (y > 0.0f) {
            float r_only = r - y;
            float g_only = g - y;
            float r_y = y * g_y_wr;
            float g_y = y * g_y_wg;
            r = r_only + r_y;
            g = g_only + g_y;
        }
    }

    {
        float c = (g < b) ? g : b;
        if (c > 0.0f) {
            float g_only = g - c;
            float b_only = b - c;
            float g_c = c * g_c_wg;
            float b_c = c * g_c_wb;
            g = g_only + g_c;
            b = b_only + b_c;
        }
    }

    {
        float m = (r < b) ? r : b;
        if (m > 0.0f) {
            float r_only = r - m;
            float b_only = b - m;
            float r_m = m * g_m_wr;
            float b_m = m * g_m_wb;
            r = r_only + r_m;
            b = b_only + b_m;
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
    int h = nibble(hi);
    int l = nibble(lo);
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

// Uses fallback for missing OR invalid values when fallback is non-NULL.
// When fallback is NULL, returns 0 without modifying *r,*g,*b on missing/invalid.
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
    int  effect_value; // 0 or 1..5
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

    // Any other string: treat as unified static (split disabled)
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
        if (end != val && *end == '\0') {
            return clampi((int)v, 0, 255);
        }
    }
    return 255;
}

static int get_min_led_brightness_prop(void) {
    char val[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_min_led_bri_prop, val) > 0) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        if (end != val && *end == '\0') {
            return clampi((int)v, 0, 255);
        }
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

    int nr = (int)((*r) * f + 0.5f);
    int ng = (int)((*g) * f + 0.5f);
    int nb = (int)((*b) * f + 0.5f);
    *r = clamp255(nr);
    *g = clamp255(ng);
    *b = clamp255(nb);
}

static void read_unified_static_color(int *r, int *g, int *b) {
    if (follow_screen_brightness_enabled()) {
        (void)read_prop_hex_rgb(g_prop, r, g, b, "#000000");
        return;
    }
    if (!read_prop_hex_rgb(g_prop_custom, r, g, b, NULL)) {
        (void)read_prop_hex_rgb(g_prop, r, g, b, "#000000");
    }
    apply_static_rgb_brightness(r, g, b);
}

static void read_split_static_colors(int *Lr, int *Lg, int *Lb,
                                     int *Rr, int *Rg, int *Rb) {
    if (follow_screen_brightness_enabled()) {
        (void)read_prop_hex_rgb(g_left_hex_prop,  Lr, Lg, Lb, "#000000");
        (void)read_prop_hex_rgb(g_right_hex_prop, Rr, Rg, Rb, "#000000");
        return;
    }
    if (!read_prop_hex_rgb(g_left_hex_custom, Lr, Lg, Lb, NULL)) {
        (void)read_prop_hex_rgb(g_left_hex_prop, Lr, Lg, Lb, "#000000");
    }
    if (!read_prop_hex_rgb(g_right_hex_custom, Rr, Rg, Rb, NULL)) {
        (void)read_prop_hex_rgb(g_right_hex_prop, Rr, Rg, Rb, "#000000");
    }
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
                int lvl = (int)(f * 100.0f + 0.5f);
                return clampi(lvl, 1, 100);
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
        if (errno == 0 && end != sv && *end == '\0' && v >= 0 && v <= 255) {
            return (int)v;
        }
    }
    return 20;
}

/* ---------------- AW20036 sysfs helpers ---------------- */

static int open_path(const char *path, int flags) {
    int fd = open(path, flags | O_CLOEXEC);
    if (fd < 0) fprintf(stderr, "open(%s): %s\n", path, strerror(errno));
    return fd;
}

static int open_aw_node(const char *base, const char *name, int flags) {
    char path[PATH_MAX];
    snprintf(path, sizeof(path), "%s/%s", base, name);
    return open_path(path, flags);
}

static int write_int_node(int fd, int v) {
    if (fd < 0) return -1;
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%d", v);
    if (lseek(fd, 0, SEEK_SET) < 0) return -1;
    if (write(fd, buf, (size_t)len) < 0) return -1;
    return 0;
}

static int write_str_node(int fd, const char *s) {
    if (fd < 0) return -1;
    size_t len = strlen(s);
    if (lseek(fd, 0, SEEK_SET) < 0) return -1;
    if (write(fd, s, len) < 0) return -1;
    return 0;
}

static int write_buf_node(int fd, const void *buf, size_t len) {
    if (fd < 0) return -1;
    if (lseek(fd, 0, SEEK_SET) < 0) return -1;
    if (write(fd, buf, len) < 0) return -1;
    return 0;
}

/* Build an AW20036 8-LED text frame from a raw RGB byte array
 * (8 LEDs * 3 bytes; bytes are R,G,B per LED). Returns the number of
 * characters written (excluding the trailing NUL), or -1 on overflow.
 *
 * Output format: "FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB FFRRGGBB"
 * (8 tokens of 8 hex chars separated by 7 spaces -> 71 bytes + NUL = 72 bytes).
 */
static int build_aw_text_frame(const uint8_t frame[LEDS_PER_RING * 3],
                               char *out, size_t outsz) {
    const size_t needed = (size_t)LEDS_PER_RING * 8u + (size_t)(LEDS_PER_RING - 1) + 1u;
    if (outsz < needed) return -1;

    char *p = out;
    for (int i = 0; i < LEDS_PER_RING; i++) {
        int base = i * 3;
        int r = frame[base + 0];
        int g = frame[base + 1];
        int b = frame[base + 2];
        int n = snprintf(p, outsz - (size_t)(p - out),
                         "FF%02X%02X%02X", r, g, b);
        if (n != 8) return -1;
        p += 8;
        if (i < LEDS_PER_RING - 1) *p++ = ' ';
    }
    *p = '\0';
    return (int)(p - out);
}

static int send_frames(const uint8_t left[LEDS_PER_RING * 3],
                       const uint8_t right[LEDS_PER_RING * 3]) {
    char buf[128];

    if (build_aw_text_frame(left, buf, sizeof(buf)) <= 0) return -1;
    if (write_str_node(l_tcb, buf) < 0) return -1;

    usleep(STAGGER_US);

    if (build_aw_text_frame(right, buf, sizeof(buf)) <= 0) return -1;
    if (write_str_node(r_tcb, buf) < 0) return -1;

    return 0;
}

/* Fast init: set the AW20036 chips into user-controlled-frame mode. Mirrors
 * the original AirX init sequence: trigger=none, hwen=1, brightness=255,
 * a small register nudge on the left side, allrgbbrightness=0xFFFFFF, and
 * effect=0x00 on both sides so hardware effects do not interfere with our
 * per-frame writes via tcrgball.
 */
static int aw_fast_init(void) {
    l_trig = open_aw_node(AW_LEFT_BASE,  "trigger",          O_WRONLY);
    r_trig = open_aw_node(AW_RIGHT_BASE, "trigger",          O_WRONLY);
    l_hwen = open_aw_node(AW_LEFT_BASE,  "hwen",             O_WRONLY);
    r_hwen = open_aw_node(AW_RIGHT_BASE, "hwen",             O_WRONLY);
    l_bri  = open_aw_node(AW_LEFT_BASE,  "brightness",       O_WRONLY);
    r_bri  = open_aw_node(AW_RIGHT_BASE, "brightness",       O_WRONLY);
    l_reg  = open_aw_node(AW_LEFT_BASE,  "reg",              O_WRONLY);
    l_all  = open_aw_node(AW_LEFT_BASE,  "allrgbbrightness", O_WRONLY);
    l_eff  = open_aw_node(AW_LEFT_BASE,  "effect",           O_WRONLY);
    r_eff  = open_aw_node(AW_RIGHT_BASE, "effect",           O_WRONLY);
    l_tcb  = open_aw_node(AW_LEFT_BASE,  "tcrgball",         O_WRONLY);
    r_tcb  = open_aw_node(AW_RIGHT_BASE, "tcrgball",         O_WRONLY);

    if (l_trig<0||r_trig<0||l_hwen<0||r_hwen<0||l_bri<0||r_bri<0||
        l_reg<0||l_all<0||l_eff<0||r_eff<0||l_tcb<0||r_tcb<0) {
        fprintf(stderr, "ERROR: Missing AW20036 sysfs nodes\n");
        return -1;
    }

    write_str_node(l_trig, "none");
    write_str_node(r_trig, "none");
    write_int_node(l_hwen, 1);
    write_int_node(r_hwen, 1);
    write_int_node(l_bri,  255);
    write_int_node(r_bri,  255);

    const char *reg_init = "0xF0 0xC0\n0x01 0x00\n0x80 0x02\n";
    write_buf_node(l_reg, reg_init, strlen(reg_init));
    write_str_node(l_all, "0xFFFFFF");

    write_str_node(l_eff, "0x00");
    write_str_node(r_eff, "0x00");
    return 0;
}

static void aw_close_all(void) {
    if (l_trig>=0) close(l_trig);
    if (r_trig>=0) close(r_trig);
    if (l_hwen>=0) close(l_hwen);
    if (r_hwen>=0) close(r_hwen);
    if (l_bri>=0)  close(l_bri);
    if (r_bri>=0)  close(r_bri);
    if (l_reg>=0)  close(l_reg);
    if (l_all>=0)  close(l_all);
    if (l_eff>=0)  close(l_eff);
    if (r_eff>=0)  close(r_eff);
    if (l_tcb>=0)  close(l_tcb);
    if (r_tcb>=0)  close(r_tcb);
    l_trig=r_trig=l_hwen=r_hwen=l_bri=r_bri=-1;
    l_reg=l_all=l_eff=r_eff=l_tcb=r_tcb=-1;
}

/* ---------------- Frame encoding helpers ---------------- */

static void set_pixel(uint8_t frame[LEDS_PER_RING * 3], int idx, int r, int g, int b) {
    if (idx < 0 || idx >= LEDS_PER_RING) return;

    r = clamp255(r);
    g = clamp255(g);
    b = clamp255(b);

    int maxb = clamp255(g_maxb);
    if (r > maxb) r = maxb;
    if (g > maxb) g = maxb;
    if (b > maxb) b = maxb;

    int base = idx * 3;
    frame[base + 0] = (uint8_t)r;
    frame[base + 1] = (uint8_t)g;
    frame[base + 2] = (uint8_t)b;
}

static void fill_solid(uint8_t frame[LEDS_PER_RING * 3], int r, int g, int b) {
    for (int i = 0; i < LEDS_PER_RING; i++) {
        set_pixel(frame, i, r, g, b);
    }
}

static inline void scale_level(int *r, int *g, int *b, int level_1_100) {
    int lvl = clampi(level_1_100, 1, 100);
    *r = clamp255(((*r) * lvl + 50) / 100);
    *g = clamp255(((*g) * lvl + 50) / 100);
    *b = clamp255(((*b) * lvl + 50) / 100);
}

/* ---------------- Static push helpers ---------------- */

static int push_off(void) {
    uint8_t z[LEDS_PER_RING * 3];
    memset(z, 0, sizeof(z));
    return send_frames(z, z);
}

static int push_solid_both(int r, int g, int b) {
    apply_calibration(&r, &g, &b);
    uint8_t left[LEDS_PER_RING * 3];
    uint8_t right[LEDS_PER_RING * 3];
    fill_solid(left,  r, g, b);
    fill_solid(right, r, g, b);
    return send_frames(left, right);
}

static int push_solid_split(int lr, int lg, int lb, int rr, int rg, int rb) {
    apply_calibration(&lr, &lg, &lb);
    apply_calibration(&rr, &rg, &rb);
    uint8_t left[LEDS_PER_RING * 3];
    uint8_t right[LEDS_PER_RING * 3];
    fill_solid(left,  lr, lg, lb);
    fill_solid(right, rr, rg, rb);
    return send_frames(left, right);
}

/* Smooth fade for unified output (used in follow mode) */
static void fade_both(int *cur_r, int *cur_g, int *cur_b,
                      int tr, int tg, int tb,
                      int steps, int us_per_step) {
    if (!cur_r || !cur_g || !cur_b) return;
    if (steps < 1) steps = 1;
    if (us_per_step < 0) us_per_step = 0;

    int sr = *cur_r, sg = *cur_g, sb = *cur_b;

    for (int s = 1; s <= steps; s++) {
        int nr = sr + ((tr - sr) * s + steps / 2) / steps;
        int ng = sg + ((tg - sg) * s + steps / 2) / steps;
        int nb = sb + ((tb - sb) * s + steps / 2) / steps;

        (void)push_solid_both(nr, ng, nb);

        if (us_per_step > 0) usleep((useconds_t)us_per_step);
    }

    *cur_r = tr; *cur_g = tg; *cur_b = tb;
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

    *out_r = r;
    *out_g = g;
    *out_b = b;
}

static int speed_to_ms_exp(int speed_0_255, int min_ms, int max_ms) {
    int s = clampi(speed_0_255, 0, 255);
    float t = (float)s / 255.0f;
    if (min_ms < 1) min_ms = 1;
    if (max_ms < min_ms) max_ms = min_ms;
    float ratio = (float)min_ms / (float)max_ms;
    float msf = (float)max_ms * powf(ratio, t);
    int ms = (int)(msf + 0.5f);
    return clampi(ms, min_ms, max_ms);
}

/* ---------------- Effect state + renderer ---------------- */

typedef struct {
    int active_effect;
    long long start_ns;
    float curTL[LEDS_PER_RING], tgtTL[LEDS_PER_RING];
    float curTR[LEDS_PER_RING], tgtTR[LEDS_PER_RING];
    float twinkle_ease;
} effect_state_t;

static void effect_reset(effect_state_t *st, int effect_value, long long now_ns) {
    if (!st) return;
    st->active_effect = effect_value;
    st->start_ns = now_ns;
    st->twinkle_ease = 0.12f;

    for (int i = 0; i < LEDS_PER_RING; i++) {
        float vL = rnd_f01();
        float vR = rnd_f01();
        st->curTL[i] = st->tgtTL[i] = vL;
        st->curTR[i] = st->tgtTR[i] = vR;
    }
}

static void effect_render_frame(int effect_value,
                                effect_state_t *st,
                                long long now_ns,
                                int speed_0_255,
                                int level_1_100,
                                int main_r, int main_g, int main_b,
                                int follow_r, int follow_g, int follow_b,
                                uint8_t out_left[LEDS_PER_RING * 3],
                                uint8_t out_right[LEDS_PER_RING * 3]) {
    memset(out_left,  0, LEDS_PER_RING * 3);
    memset(out_right, 0, LEDS_PER_RING * 3);

    if (!st || st->active_effect != effect_value) {
        effect_reset(st, effect_value, now_ns);
    }

    long long elapsed_ns = now_ns - st->start_ns;
    if (elapsed_ns < 0) elapsed_ns = 0;

    const long long MS = 1000000LL;

    if (effect_value == 1) {
        int cycle_ms = speed_to_ms_exp(speed_0_255, 1200, 9000);
        long long cyc_ns = (long long)cycle_ms * MS;
        float t = (cyc_ns > 0) ? (float)(elapsed_ns % cyc_ns) / (float)cyc_ns : 0.0f;

        for (int idx = 0; idx < LEDS_PER_RING; idx++) {
            float h = t + ((float)idx / (float)LEDS_PER_RING);
            int r, g, b;
            hue_to_rgb_full(h, &r, &g, &b);

            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);

            set_pixel(out_left,  idx, r, g, b);
            set_pixel(out_right, idx, r, g, b);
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

        fill_solid(out_left,  r, g, b);
        fill_solid(out_right, r, g, b);
        return;
    }

    if (effect_value == 3) {
        int rate = (speed_0_255 * 100 + 127) / 255;
        rate = clampi(rate, 0, 100);
        if (rate == 0) rate = 5;

        for (int p = 0; p < LEDS_PER_RING; p++) {
            if ((rand() % 100) < rate) st->tgtTL[p] = rnd_f01();
            if ((rand() % 100) < rate) st->tgtTR[p] = rnd_f01();

            st->curTL[p] = approach_circular(st->curTL[p], st->tgtTL[p], st->twinkle_ease);
            st->curTR[p] = approach_circular(st->curTR[p], st->tgtTR[p], st->twinkle_ease);

            int rL, gL, bL;
            int rR, gR, bR;
            bright_rgb_edge_cycle(st->curTL[p], &rL, &gL, &bL);
            bright_rgb_edge_cycle(st->curTR[p], &rR, &gR, &bR);

            apply_calibration(&rL, &gL, &bL);
            apply_calibration(&rR, &gR, &bR);

            scale_level(&rL, &gL, &bL, level_1_100);
            scale_level(&rR, &gR, &bR, level_1_100);

            set_pixel(out_left,  p, rL, gL, bL);
            set_pixel(out_right, p, rR, gR, bR);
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

        fill_solid(out_left,  r, g, b);
        fill_solid(out_right, r, g, b);
        return;
    }

    // 5 = chase
    {
        int cycle_ms = speed_to_ms_exp(speed_0_255, 700, 8000);
        long long cyc_ns = (long long)cycle_ms * MS;

        int pos = 0;
        if (cyc_ns > 0) {
            long long step_ns = cyc_ns / LEDS_PER_RING;
            if (step_ns < 1) step_ns = 1;
            pos = (int)((elapsed_ns / step_ns) % LEDS_PER_RING);
        }

        float base_dim = 0.35f;
        int br = clamp255((int)((float)main_r * base_dim + 0.5f));
        int bg = clamp255((int)((float)main_g * base_dim + 0.5f));
        int bb = clamp255((int)((float)main_b * base_dim + 0.5f));

        for (int i = 0; i < LEDS_PER_RING; i++) {
            int r = br, g = bg, b = bb;
            if (i == pos) {
                r = follow_r; g = follow_g; b = follow_b;
            }

            apply_calibration(&r, &g, &b);
            scale_level(&r, &g, &b, level_1_100);

            set_pixel(out_left,  i, r, g, b);
            set_pixel(out_right, i, r, g, b);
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

/* ---------------- Main ---------------- */

int main(int argc, char **argv) {
    srand((unsigned)time(NULL) ^ (unsigned)getpid());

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
            g_enable_each = true; // ignored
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

    if (aw_fast_init() != 0) return 1;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    bool last_screen_on = is_screen_on();

    effect_state_t eff;
    memset(&eff, 0, sizeof(eff));
    eff.active_effect = 0;

    int cur_u_r = 0, cur_u_g = 0, cur_u_b = 0;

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

            uint8_t L[LEDS_PER_RING * 3], R[LEDS_PER_RING * 3];
            effect_render_frame(sel0.effect_value, &eff, mono_ns(), speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                L, R);
            (void)send_frames(L, R);
        } else if (mode0 == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0;
            int Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);

            if (push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb) == 0) {
                fill_solid(last_left_frame,  Lr, Lg, Lb);
                fill_solid(last_right_frame, Rr, Rg, Rb);
                last_split_valid = 1;
                cur_u_r = (Lr + Rr) / 2;
                cur_u_g = (Lg + Rg) / 2;
                cur_u_b = (Lb + Rb) / 2;
            }
        } else {
            int r = 0, g = 0, b = 0;
            if (follow0) {
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
            } else {
                read_unified_static_color(&r, &g, &b);
            }

            if (follow0) {
                int step_us = ((1000000 / g_fps) / FADE_STEPS);
                fade_both(&cur_u_r, &cur_u_g, &cur_u_b, r, g, b, FADE_STEPS, step_us);
            } else {
                if (push_solid_both(r, g, b) == 0) {
                    cur_u_r = r; cur_u_g = g; cur_u_b = b;
                }
            }
            fill_solid(last_unified_frame, r, g, b);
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

            if (mode == MODE_EFFECT) {
                effect_reset(&eff, sel.effect_value, now_ns);
            } else {
                eff.active_effect = 0;
            }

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

            uint8_t L[LEDS_PER_RING * 3], R[LEDS_PER_RING * 3];
            effect_render_frame(sel.effect_value, &eff, now_ns, speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                L, R);
            (void)send_frames(L, R);
        } else if (mode == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0;
            int Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);

            uint8_t want_left[LEDS_PER_RING * 3];
            uint8_t want_right[LEDS_PER_RING * 3];

            int Lr_c = Lr, Lg_c = Lg, Lb_c = Lb;
            int Rr_c = Rr, Rg_c = Rg, Rb_c = Rb;
            apply_calibration(&Lr_c, &Lg_c, &Lb_c);
            apply_calibration(&Rr_c, &Rg_c, &Rb_c);
            fill_solid(want_left,  Lr_c, Lg_c, Lb_c);
            fill_solid(want_right, Rr_c, Rg_c, Rb_c);

            if (!last_split_valid ||
                memcmp(want_left,  last_left_frame,  sizeof(want_left))  != 0 ||
                memcmp(want_right, last_right_frame, sizeof(want_right)) != 0) {

                if (send_frames(want_left, want_right) == 0) {
                    memcpy(last_left_frame,  want_left,  sizeof(want_left));
                    memcpy(last_right_frame, want_right, sizeof(want_right));
                    last_split_valid = 1;
                    cur_u_r = (Lr + Rr) / 2;
                    cur_u_g = (Lg + Rg) / 2;
                    cur_u_b = (Lb + Rb) / 2;
                }
            }
        } else {
            int r = 0, g = 0, b = 0;
            if (follow_mode) {
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
            } else {
                read_unified_static_color(&r, &g, &b);
            }

            uint8_t want_frame[LEDS_PER_RING * 3];
            int rc = r, gc = g, bc = b;
            apply_calibration(&rc, &gc, &bc);
            fill_solid(want_frame, rc, gc, bc);

            if (!last_unified_valid ||
                memcmp(want_frame, last_unified_frame, sizeof(want_frame)) != 0) {

                if (follow_mode) {
                    int step_us = ((1000000 / active_fps) / FADE_STEPS);
                    fade_both(&cur_u_r, &cur_u_g, &cur_u_b, r, g, b, FADE_STEPS, step_us);
                    memcpy(last_unified_frame, want_frame, sizeof(want_frame));
                    last_unified_valid = 1;
                } else {
                    // push_solid_both re-applies calibration; build the request from
                    // the unscaled rgb so the calibration path stays the single source.
                    if (push_solid_both(r, g, b) == 0) {
                        memcpy(last_unified_frame, want_frame, sizeof(want_frame));
                        last_unified_valid = 1;
                        cur_u_r = r; cur_u_g = g; cur_u_b = b;
                    }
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
    aw_close_all();
    return 0;
}

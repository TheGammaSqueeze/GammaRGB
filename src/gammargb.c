// gammargb.c
// AYANEO Pocket Air Mini: Property-driven joystick ring LED driver via /dev/rz_led
//
// Hardware interface:
// - /dev/rz_led expects 24-byte frames (8 LEDs * 3 bytes)
// - Before each write: ioctl(fd, 0x40045201, &sel)
// - Verified selector mapping:
//     sel = 0 -> RIGHT ring
//     sel = 1 -> LEFT ring
// - IMPORTANT: We always write RIGHT first, then LEFT (stock behavior)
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
// - Effects 1..5 render frames in user space at 60 FPS. The daemon multiplies the
//   per-pixel RGB by scale_level(level_1_100). When scale_with_brightness == 1 the
//   level comes from debug.tracing.screen_brightness; otherwise it is derived from
//   led_brightness (0..255 mapped to 1..100).
// - Static modes ("none", "none"+split, and unrecognized non-empty effect strings)
//   write a single frame per change. When scale_with_brightness == 1 the daemon
//   reads the sampler-scaled rgb_hex / left_hex / right_hex and avoids any extra
//   scaling so it does not race the sampler. When scale_with_brightness == 0 the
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
//
// - effect == "follow": unified follow mode using rgb_hex with smooth fades
//
// - effect == "1".."5": animated effects at 60 FPS (always writes frames)
//
// Effect mapping (user-space animations on /dev/rz_led):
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
//   --grb | --rgb
//   --maxb=N          (0..255, clamp per-channel maximum, default 255)
//   --enable-each     (accepted for compatibility, ignored on this device)
//   Calibration flags (Thor style):
//     --gain-r=F   --gain-g=F   --gain-b=F
//     --hue-r=F    --hue-g=F    --hue-b=F
//     --c-green=F  --c-blue=F
//     --m-red=F    --m-blue=F
//     --y-red=F    --y-green=F
//
// Build (example):
//   aarch64-linux-android33-clang -O3 -ffast-math -flto gammargb.c -o gammargb -lm

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/system_properties.h> // __system_property_get, PROP_VALUE_MAX
#include <time.h>
#include <unistd.h>

#ifndef RZ_LED_DEV
#define RZ_LED_DEV "/dev/rz_led"
#endif

#define RZ_LED_IOCTL_SELECT_RING 0x40045201

enum rz_ring_sel {
    RZ_RING_RIGHT = 0,
    RZ_RING_LEFT  = 1,
};

typedef enum {
    ORDER_GRB = 0,
    ORDER_RGB = 1,
} color_order_t;

static color_order_t g_order = ORDER_GRB;
static int g_maxb = 255;

#define FADE_STEPS 60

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

/* ---------------- Device fd + caches ---------------- */

static int g_fd_led = -1;

// unified cache (scaled RGB after brightness)
static int last_r = -1, last_g = -1, last_b = -1;

// split cache (scaled RGB after brightness)
static int last_l_r = -1, last_l_g = -1, last_l_b = -1;
static int last_rr  = -1, last_rg  = -1, last_rb  = -1;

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

static int write_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, p + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}

static int wait_for_path(const char *p, int ms_timeout) {
    const int step_ms = 100;
    int waited = 0;
    while (waited < ms_timeout) {
        if (access(p, F_OK) == 0) return 0;
        usleep((useconds_t)step_ms * 1000u);
        waited += step_ms;
    }
    return access(p, F_OK);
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

    // Yellow (R+G)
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

    // Cyan (G+B)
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

    // Magenta (R+B)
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

    // Hue cross-talk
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
    // Accept "#RRGGBB", "RRGGBB", "#AARRGGBB", "AARRGGBB"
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

/* Read persist.gammaos.rgb.led_brightness (0-255). Default 255 if missing. */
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

/* Read persist.gammaos.rgb.min_led_brightness (0-255). Default 14 if missing.
 * Mirrors the floor GammaRgbSampler uses so a very low slider value never
 * fully kills a non-black colour - the LED stays dim but visible.
 */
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

/* Apply static brightness scaling to R,G,B (0..255) in-place. Used for the
 * static / split / unrecognized-effect paths where the daemon writes the LED
 * frame directly and there is no hardware brightness register.
 *
 * Scale source:
 *   persist.gammaos.rgb.scale_with_brightness == "1" -> debug.tracing.screen_brightness (0..1)
 *   else                                             -> persist.gammaos.rgb.led_brightness / 255
 *
 * Floor: if the input colour is not #000000, the effective scale is clamped to
 *        min_led_brightness/255 so low slider values dim but do not extinguish.
 *        A true #000000 request passes through untouched.
 */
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

/* ---------------- Static colour readers ---------------- */

/* Resolve the unified static colour. In follow-screen-brightness mode the
 * sampler pre-scales rgb_hex; otherwise read the unscaled rgb_hex_custom and
 * apply the manual brightness slider here.
 */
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

/* Resolve the split static colours. Same sampler-vs-manual split as the
 * unified path, applied per side.
 */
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

/* Effect 1-5 brightness as 1..100. When scale_with_brightness == 1 it tracks
 * debug.tracing.screen_brightness; otherwise it is derived from the manual
 * led_brightness slider (0..255 -> 1..100).
 */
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
    // Returns 0..255 (default 20)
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

/* ---------------- /dev/rz_led write path ---------------- */

static int open_led_dev(void) {
    return open(RZ_LED_DEV, O_WRONLY | O_CLOEXEC);
}

static int ensure_led_fd(void) {
    if (g_fd_led >= 0) return 0;
    g_fd_led = open_led_dev();
    return (g_fd_led >= 0) ? 0 : -1;
}

static void close_led_fd(void) {
    if (g_fd_led >= 0) close(g_fd_led);
    g_fd_led = -1;
}

static int write_ring_frame(int fd, enum rz_ring_sel sel, const uint8_t frame[24]) {
    int selector = (int)sel;
    if (ioctl(fd, RZ_LED_IOCTL_SELECT_RING, &selector) < 0) return -1;
    if (write_all(fd, frame, 24) < 0) return -1;
    return 0;
}

static int send_frames_fd(int fd, const uint8_t left[24], const uint8_t right[24]) {
    // RIGHT first, then LEFT
    if (write_ring_frame(fd, RZ_RING_RIGHT, right) < 0) return -1;
    if (write_ring_frame(fd, RZ_RING_LEFT,  left)  < 0) return -1;
    return 0;
}

static int send_frames_reopen(const uint8_t left[24], const uint8_t right[24]) {
    if (ensure_led_fd() != 0) return -1;
    if (send_frames_fd(g_fd_led, left, right) == 0) return 0;

    close_led_fd();
    if (ensure_led_fd() != 0) return -1;
    return send_frames_fd(g_fd_led, left, right);
}

/* ---------------- Frame encoding helpers ---------------- */

static void set_pixel(uint8_t frame[24], int idx, int r, int g, int b) {
    if (idx < 0 || idx > 7) return;

    r = clamp255(r);
    g = clamp255(g);
    b = clamp255(b);

    int maxb = clamp255(g_maxb);
    if (r > maxb) r = maxb;
    if (g > maxb) g = maxb;
    if (b > maxb) b = maxb;

    int base = idx * 3;
    if (g_order == ORDER_GRB) {
        frame[base + 0] = (uint8_t)g;
        frame[base + 1] = (uint8_t)r;
        frame[base + 2] = (uint8_t)b;
    } else {
        frame[base + 0] = (uint8_t)r;
        frame[base + 1] = (uint8_t)g;
        frame[base + 2] = (uint8_t)b;
    }
}

static void fill_solid(uint8_t frame[24], int r, int g, int b) {
    for (int i = 0; i < 8; i++) {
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
    uint8_t z[24];
    memset(z, 0, sizeof(z));
    return send_frames_reopen(z, z);
}

static int push_solid_both(int r, int g, int b) {
    apply_calibration(&r, &g, &b);
    uint8_t left[24], right[24];
    memset(left, 0, sizeof(left));
    memset(right, 0, sizeof(right));
    fill_solid(left,  r, g, b);
    fill_solid(right, r, g, b);
    return send_frames_reopen(left, right);
}

static int push_solid_split(int lr, int lg, int lb, int rr, int rg, int rb) {
    apply_calibration(&lr, &lg, &lb);
    apply_calibration(&rr, &rg, &rb);
    uint8_t left[24], right[24];
    memset(left, 0, sizeof(left));
    memset(right, 0, sizeof(right));
    fill_solid(left,  lr, lg, lb);
    fill_solid(right, rr, rg, rb);
    return send_frames_reopen(left, right);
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
    int active_effect;       // 1..5, else 0
    long long start_ns;      // time base for effect
    float curTL[8], tgtTL[8];
    float curTR[8], tgtTR[8];
    float twinkle_ease;
} effect_state_t;

static void effect_reset(effect_state_t *st, int effect_value, long long now_ns) {
    if (!st) return;
    st->active_effect = effect_value;
    st->start_ns = now_ns;
    st->twinkle_ease = 0.12f;

    for (int i = 0; i < 8; i++) {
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
                                uint8_t out_left[24],
                                uint8_t out_right[24]) {
    memset(out_left,  0, 24);
    memset(out_right, 0, 24);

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

        for (int idx = 0; idx < 8; idx++) {
            float h = t + ((float)idx / 8.0f);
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
        int rate = (speed_0_255 * 100 + 127) / 255; // 0..100
        rate = clampi(rate, 0, 100);
        if (rate == 0) rate = 5;

        for (int p = 0; p < 8; p++) {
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
            long long step_ns = cyc_ns / 8;
            if (step_ns < 1) step_ns = 1;
            pos = (int)((elapsed_ns / step_ns) % 8);
        }

        float base_dim = 0.35f;
        int br = clamp255((int)((float)main_r * base_dim + 0.5f));
        int bg = clamp255((int)((float)main_g * base_dim + 0.5f));
        int bb = clamp255((int)((float)main_b * base_dim + 0.5f));

        for (int i = 0; i < 8; i++) {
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
    last_r = last_g = last_b = -1;
    last_l_r = last_l_g = last_l_b = -1;
    last_rr  = last_rg  = last_rb  = -1;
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

    // Override unified source property
    if (argi < argc && argv[argi] && argv[argi][0] && argv[argi][0] != '-') {
        g_prop = argv[argi];
        argi++;
    }

    // Override non-effect polling FPS
    if (argi < argc && argv[argi] && argv[argi][0] && argv[argi][0] != '-') {
        int fps = atoi(argv[argi]);
        if (fps > 0 && fps <= 240) g_fps = fps;
        argi++;
    }

    // Flags
    for (int i = argi; i < argc; ++i) {
        const char *a = argv[i];
        if (!a || !*a) continue;

        if (strcmp(a, "--rt") == 0) {
            want_rt = true;
        } else if (strcmp(a, "--enable-each") == 0) {
            g_enable_each = true; // ignored
        } else if (strcmp(a, "--grb") == 0) {
            g_order = ORDER_GRB;
        } else if (strcmp(a, "--rgb") == 0) {
            g_order = ORDER_RGB;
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

    if (wait_for_path(RZ_LED_DEV, 10000) != 0) {
        fprintf(stderr, "ERROR: Missing device node: %s\n", RZ_LED_DEV);
        return 1;
    }

    if (ensure_led_fd() != 0) {
        fprintf(stderr, "ERROR: open(%s) failed: %s\n", RZ_LED_DEV, strerror(errno));
        return 1;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    bool last_screen_on = is_screen_on();

    effect_state_t eff;
    memset(&eff, 0, sizeof(eff));
    eff.active_effect = 0;

    // Current unified output color (used as fade start in follow mode)
    int cur_u_r = 0, cur_u_g = 0, cur_u_b = 0;

    // Initial apply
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

            uint8_t L[24], R[24];
            effect_render_frame(sel0.effect_value, &eff, mono_ns(), speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                L, R);
            (void)send_frames_reopen(L, R);
        } else if (mode0 == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0;
            int Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);

            if (push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb) == 0) {
                last_l_r = Lr; last_l_g = Lg; last_l_b = Lb;
                last_rr  = Rr; last_rg  = Rg; last_rb  = Rb;
                cur_u_r = (Lr + Rr) / 2;
                cur_u_g = (Lg + Rg) / 2;
                cur_u_b = (Lb + Rb) / 2;
            }
        } else {
            int r = 0, g = 0, b = 0;
            if (follow0) {
                // Follow mode: sampler pre-scales rgb_hex.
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
            last_r = r; last_g = g; last_b = b;
        }
    } else {
        (void)push_off();
    }

    // Pacing: effects fixed 60 FPS, others use g_fps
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
            // Force a refresh on wake
            reset_color_caches();
            eff.active_effect = 0;
            last_mode = (run_mode_t)-1;
            last_effect_value = 0;
            last_follow_mode = false;
        }
        last_screen_on = true;

        effect_sel_t sel = read_effect_sel();

        // Split is supported for static "none" only.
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

            // Clear "last" caches so the new mode forces an update,
            // but keep cur_u_* so follow mode can fade from the previous visible color.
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

            uint8_t L[24], R[24];
            effect_render_frame(sel.effect_value, &eff, now_ns, speed, level,
                                main_r, main_g, main_b,
                                fol_r, fol_g, fol_b,
                                L, R);
            (void)send_frames_reopen(L, R);
        } else if (mode == MODE_SPLIT) {
            int Lr = 0, Lg = 0, Lb = 0;
            int Rr = 0, Rg = 0, Rb = 0;
            read_split_static_colors(&Lr, &Lg, &Lb, &Rr, &Rg, &Rb);

            if (Lr != last_l_r || Lg != last_l_g || Lb != last_l_b ||
                Rr != last_rr  || Rg != last_rg  || Rb != last_rb) {

                if (push_solid_split(Lr, Lg, Lb, Rr, Rg, Rb) == 0) {
                    last_l_r = Lr; last_l_g = Lg; last_l_b = Lb;
                    last_rr  = Rr; last_rg  = Rg; last_rb  = Rb;

                    cur_u_r = (Lr + Rr) / 2;
                    cur_u_g = (Lg + Rg) / 2;
                    cur_u_b = (Lb + Rb) / 2;
                }
            }
        } else {
            // MODE_UNIFIED (static unified, follow unified, and unknown strings)
            int r = 0, g = 0, b = 0;
            if (follow_mode) {
                (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#000000");
            } else {
                read_unified_static_color(&r, &g, &b);
            }

            if (r != last_r || g != last_g || b != last_b) {
                if (follow_mode) {
                    int step_us = ((1000000 / active_fps) / FADE_STEPS);
                    fade_both(&cur_u_r, &cur_u_g, &cur_u_b, r, g, b, FADE_STEPS, step_us);
                } else {
                    if (push_solid_both(r, g, b) == 0) {
                        cur_u_r = r; cur_u_g = g; cur_u_b = b;
                    }
                }
                last_r = r; last_g = g; last_b = b;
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
    close_led_fd();
    return 0;
}

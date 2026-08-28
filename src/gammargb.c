/*
 * gammargbairx.c — Property→singleadc-joy LED driver with Thor-style CLI,
 *                   split/unified color selection, and effect modes 1–5
 *
 * Build:
 *   /work/android-ndk-r27c/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android33-clang \
 *     -march=armv8-a+crypto+simd -O3 -funroll-loops -fomit-frame-pointer -flto -ffast-math \
 *     gammargbairx.c -o gammargbairx -lm
 *
 * Notes:
 * - Uses Anbernic singleadc-joypad sysfs interface:
 *     /sys/bus/platform/devices/singleadc-joypad/enable
 *     /sys/bus/platform/devices/singleadc-joypad/led_mode
 *     /sys/bus/platform/devices/singleadc-joypad/led_level
 *     /sys/bus/platform/devices/singleadc-joypad/led_speed
 *     /sys/bus/platform/devices/singleadc-joypad/led_switch
 *     /sys/bus/platform/devices/singleadc-joypad/custum_rgb_r
 *     /sys/bus/platform/devices/singleadc-joypad/custum_rgb_g
 *     /sys/bus/platform/devices/singleadc-joypad/custum_rgb_b
 *     /sys/bus/platform/devices/singleadc-joypad/led_set
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_r1
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_g1
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_b1
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_r2
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_g2
 *     /sys/bus/platform/devices/singleadc-joypad/Led_rgb_b2
 *
 * - Thor-style behavior:
 *     • Default unified color from persist.gammaos.primary.rgb_hex
 *     • Split mode if persist.gammaos.rgb.color_split==1 AND
 *       persist.gammaos.rgb.effect=="none":
 *         left from  persist.gammaos.rgb.left_hex
 *         right from persist.gammaos.rgb.right_hex
 *     • Calibration flags: --gain-*, --hue-*, --c-*, --m-*, --y-*
 *     • Optional --rt, FPS override, etc.
 *
 * - Effect integration (persist.gammaos.rgb.effect):
 *     • "1","2","3","4","5" => hardware effect modes:
 *           led_mode = 2,3,4,5,6 respectively.
 *         In these modes we:
 *           - Fill custum_rgb_r/g/b with the main color
 *           - Fill Led_rgb_r2/g2/b2 with the main color
 *           - Fill Led_rgb_r1/g1/b1 with the "follow" color from
 *             persist.gammaos.primary.rgb_hex_follow, or white (#FFFFFF)
 *             if that prop is missing/invalid.
 *           - led_level is driven by:
 *               * If persist.gammaos.rgb.scale_with_brightness == "1":
 *                     led_level = int(debug.tracing.screen_brightness * 100)
 *                 else:
 *                     led_level derived from persist.gammaos.rgb.led_brightness
 *                     (0–255) mapped to 0–100, default 255 (→100) if missing.
 *                     This matches GammaRgbSampler.applyStaticLedBrightness so
 *                     the same slider in JoystickLedPicker controls brightness
 *                     across Screen RGB, static, and effect modes.
 *           - led_speed from persist.gammaos.rgb.effect_speed (0–255),
 *             default 20 if invalid.
 *
 *     • Any other value (including "none", "follow", arbitrary strings/numbers not 1–5):
 *           - led_mode forced back to 1
 *           - led_speed forced to 0
 *           - led_level rules in unified mode:
 *               * If effect=="none": led_level = 100
 *               * Else (non-1..5 effect like "follow"):
 *                     - If persist.gammaos.primary.rgb_hex == "#000000":
 *                           led_level = 0
 *                       else:
 *                           led_level = 100
 *           - On transition from 1–5 → any non-1..5 value, we force led_level=100
 *             once, then apply the above rules from the next frame.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <sched.h>
#include <limits.h>
#include <sys/system_properties.h> // __system_property_get

/* ---------- singleadc-joypad sysfs base ---------- */
/* RG 55G1 (SM4450): the joypad platform device is soc:singleadc_joypad. */
#define SYSFS_BASE   "/sys/bus/platform/devices/soc:singleadc_joypad"

/* ---------- Timing constants ---------- */
#define DEFAULT_FPS  12     /* update cadence */
#define FADE_STEPS   10     /* smooth steps per change */

/* ---------- CLI/props ---------- */
static const char *g_prop             = "persist.gammaos.primary.rgb_hex";
static const char *g_prop_custom      = "persist.gammaos.primary.rgb_hex_custom";
static const char *g_prop_follow      = "persist.gammaos.primary.rgb_hex_follow";
static const char *g_effect_prop      = "persist.gammaos.rgb.effect";
static const char *g_split_prop       = "persist.gammaos.rgb.color_split";
static const char *g_left_hex_prop    = "persist.gammaos.rgb.left_hex";
static const char *g_right_hex_prop   = "persist.gammaos.rgb.right_hex";
static const char *g_left_hex_custom  = "persist.gammaos.rgb.left_hex_custom";
static const char *g_right_hex_custom = "persist.gammaos.rgb.right_hex_custom";
static const char *g_screen_prop      = "sys.screen.state";               /* "on"/"off" */
static const char *g_led_bri_prop     = "persist.gammaos.rgb.led_brightness"; /* 0–255 */
static const char *g_scale_prop       = "persist.gammaos.rgb.scale_with_brightness";
static const char *g_speed_prop       = "persist.gammaos.rgb.effect_speed"; /* 0–255 */
static const char *g_bright_prop      = "debug.tracing.screen_brightness";  /* 0.0–1.0 */

static int   g_fps         = DEFAULT_FPS;
static bool  g_enable_each = false; /* parsed but unused; kept for CLI parity */

/* ---------- Calibration (from Thor) ---------- */
static float g_gain_r = 1.0f, g_gain_g = 1.0f, g_gain_b = 1.0f;
static float g_hue_r  = 0.0f, g_hue_g  = 0.0f, g_hue_b  = 0.0f;
static float g_c_wg   = 1.0f, g_c_wb   = 1.0f; /* cyan distribute to G/B */
static float g_m_wr   = 1.0f, g_m_wb   = 1.0f; /* magenta distribute to R/B */
static float g_y_wr   = 1.0f, g_y_wg   = 1.0f; /* yellow distribute to R/G */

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

/* Apply RGB+CMY calibration (gain/hue/secondary blend). */
static void apply_calibration(int *R, int *G, int *B) {
    if (!R || !G || !B) return;
    int r_in = *R, g_in = *G, b_in = *B;
    if (r_in < 0) r_in = 0; if (r_in > 255) r_in = 255;
    if (g_in < 0) g_in = 0; if (g_in > 255) g_in = 255;
    if (b_in < 0) b_in = 0; if (b_in > 255) b_in = 255;

    float r = (float)r_in / 255.0f;
    float g = (float)g_in / 255.0f;
    float b = (float)b_in / 255.0f;

    /* Gain */
    r *= g_gain_r; g *= g_gain_g; b *= g_gain_b;
    if (r < 0.0f) r = 0.0f; if (g < 0.0f) g = 0.0f; if (b < 0.0f) b = 0.0f;

    /* Yellow (R+G) */
    {
        float y = (r < g) ? r : g;
        if (y > 0.0f) {
            float r_only = r - y, g_only = g - y;
            float r_y = y * g_y_wr, g_y = y * g_y_wg;
            r = r_only + r_y; g = g_only + g_y;
        }
    }
    /* Cyan (G+B) */
    {
        float c = (g < b) ? g : b;
        if (c > 0.0f) {
            float g_only = g - c, b_only = b - c;
            float g_c = c * g_c_wg, b_c = c * g_c_wb;
            g = g_only + g_c; b = b_only + b_c;
        }
    }
    /* Magenta (R+B) */
    {
        float m = (r < b) ? r : b;
        if (m > 0.0f) {
            float r_only = r - m, b_only = b - m;
            float r_m = m * g_m_wr, b_m = m * g_m_wb;
            r = r_only + r_m; b = b_only + b_m;
        }
    }

    /* Hue cross-talk */
    {
        float hr = clampf(g_hue_r, -1.0f, 1.0f);
        float hg = clampf(g_hue_g, -1.0f, 1.0f);
        float hb = clampf(g_hue_b, -1.0f, 1.0f);

        if (hr != 0.0f && r > 0.0f) {
            float amount = r * ((hr > 0.0f) ? hr : -hr);
            if (amount > r) amount = r;
            if (hr > 0.0f) { r -= amount; g += amount; }
            else           { r -= amount; b += amount; }
        }
        if (hg != 0.0f && g > 0.0f) {
            float amount = g * ((hg > 0.0f) ? hg : -hg);
            if (amount > g) amount = g;
            if (hg > 0.0f) { g -= amount; b += amount; }
            else           { g -= amount; r += amount; }
        }
        if (hb != 0.0f && b > 0.0f) {
            float amount = b * ((hb > 0.0f) ? hb : -hb);
            if (amount > b) amount = b;
            if (hb > 0.0f) { b -= amount; r += amount; }
            else           { b -= amount; g += amount; }
        }
    }

    r = clampf(r, 0.0f, 1.0f);
    g = clampf(g, 0.0f, 1.0f);
    b = clampf(b, 0.0f, 1.0f);
    *R = (int)(r * 255.0f + 0.5f);
    *G = (int)(g * 255.0f + 0.5f);
    *B = (int)(b * 255.0f + 0.5f);
}

/* ---------- hex helpers ---------- */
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
    if (n != 6 && n != 8) return false; /* accept AARRGGBB / RRGGBB */
    const char *rgb = p;
    if (n == 8) rgb = p + 2; /* drop AA */
    *r = hexpair_to_u8(rgb[0], rgb[1]);
    *g = hexpair_to_u8(rgb[2], rgb[3]);
    *b = hexpair_to_u8(rgb[4], rgb[5]);
    if (*r < 0 || *g < 0 || *b < 0) return false;
    return true;
}

/* ---------- props helpers ---------- */
static inline int is_effect_none(const char* s) {
    if (!s) return 0;
    return ( (s[0]=='n'||s[0]=='N') &&
             (s[1]=='o'||s[1]=='O') &&
             (s[2]=='n'||s[2]=='N') &&
             (s[3]=='e'||s[3]=='E') && s[4]=='\0');
}
static inline bool is_screen_on(void) {
    char st[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(g_screen_prop, st);
    if (n <= 0) return true; /* default to on */
    return (st[0]=='o'||st[0]=='O') && (st[1]=='n'||st[1]=='N') && st[2]=='\0';
}
static int read_prop_hex_rgb(const char* prop, int* r, int* g, int* b, const char* fallback) {
    char val[PROP_VALUE_MAX] = {0};
    int n = __system_property_get(prop, val);
    if (n <= 0 && fallback) {
        strncpy(val, fallback, sizeof(val)-1);
        val[sizeof(val)-1] = '\0';
    }
    if (!parse_hex_rgb(val, r, g, b)) return 0;
    return 1;
}

/* Read persist.gammaos.rgb.led_brightness (0–255). Default 255 if missing. */
static int get_led_brightness_prop(void) {
    char val[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_led_bri_prop, val) > 0) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        if (end != val && *end == '\0') {
            if (v < 0)   v = 0;
            if (v > 255) v = 255;
            return (int)v;
        }
    }
    return 255;
}

/* Read persist.gammaos.rgb.min_led_brightness (0–255). Default 14 if missing.
 * Mirrors the floor GammaRgbSampler uses so a very low slider value never
 * fully kills a non-black colour — the LED stays dim but visible.
 */
static int get_min_led_brightness_prop(void) {
    char val[PROP_VALUE_MAX] = {0};
    if (__system_property_get("persist.gammaos.rgb.min_led_brightness", val) > 0) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        if (end != val && *end == '\0') {
            if (v < 0)   v = 0;
            if (v > 255) v = 255;
            return (int)v;
        }
    }
    return 14;
}

/* Apply static brightness scaling to R,G,B (0..255) in-place. Used for
 * effect=none where the singleadc-joypad driver in mode=1 renders
 * custum_rgb_r/g/b directly and does NOT honour led_level, so we must scale
 * the RGB payload ourselves.
 *
 * Scale source:
 *   persist.gammaos.rgb.scale_with_brightness == "1" → debug.tracing.screen_brightness (0..1)
 *   else                                             → persist.gammaos.rgb.led_brightness / 255
 *
 * Floor: if the *input* colour is not #000000, the effective scale is clamped
 *        to min_led_brightness/255 so low slider values dim but do not
 *        extinguish. A true #000000 request passes through untouched.
 */
static void apply_static_rgb_brightness(int *r, int *g, int *b) {
    if (!r || !g || !b) return;
    const bool input_is_black = (*r == 0 && *g == 0 && *b == 0);

    float f = 1.0f;
    char scale[PROP_VALUE_MAX] = {0};
    int have_scale = __system_property_get(g_scale_prop, scale);
    if (have_scale > 0 && scale[0] == '1') {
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
    if (nr < 0) nr = 0; if (nr > 255) nr = 255;
    if (ng < 0) ng = 0; if (ng > 255) ng = 255;
    if (nb < 0) nb = 0; if (nb > 255) nb = 255;
    *r = nr; *g = ng; *b = nb;
}

/* Effect 1–5 brightness (hardware led_level, 0..100). */
static int get_effect_led_level(void) {
    char scale[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_scale_prop, scale) > 0 && scale[0] == '1') {
        /* Follow Screen Brightness ON: drive led_level from screen brightness. */
        char bval[PROP_VALUE_MAX] = {0};
        if (__system_property_get(g_bright_prop, bval) > 0) {
            char *end = NULL;
            float f = strtof(bval, &end);
            if (end != bval) {
                if (f < 0.0f) f = 0.0f;
                if (f > 1.0f) f = 1.0f;
                int lvl = (int)(f * 100.0f);
                if (lvl < 1)   lvl = 1;
                if (lvl > 100) lvl = 100;
                return lvl;
            }
        }
        return 100;
    } else {
        /* Follow Screen Brightness OFF: use the manual led_brightness slider
         * (persist.gammaos.rgb.led_brightness, 0–255). Map to led_level 0..100.
         * Kernel led_level multiplies input by 2.55 internally, so 100 = full.
         */
        int bri = get_led_brightness_prop();
        int lvl = (bri * 100 + 127) / 255;
        if (lvl < 0)   lvl = 0;
        if (lvl > 100) lvl = 100;
        return lvl;
    }
}

/* Effect 1–5 speed */
static int get_effect_speed(void) {
    char sv[PROP_VALUE_MAX] = {0};
    if (__system_property_get(g_speed_prop, sv) > 0) {
        char *end = NULL;
        long v = strtol(sv, &end, 10);
        if (end != sv && *end == '\0' && v >= 0 && v <= 255) {
            return (int)v;
        }
    }
    return 20;
}

/* ---------- sysfs fds ---------- */
static int fd_enable   = -1;
static int fd_mode     = -1;
static int fd_level    = -1;
static int fd_speed    = -1;
static int fd_switch   = -1;
static int fd_cr       = -1;
static int fd_cg       = -1;
static int fd_cb       = -1;
static int fd_led_set  = -1;
static int fd_r1       = -1;
static int fd_g1       = -1;
static int fd_b1       = -1;
static int fd_r2       = -1;
static int fd_g2       = -1;
static int fd_b2       = -1;

static int open_node(const char *name) {
    char path[PATH_MAX];
    snprintf(path, sizeof(path), SYSFS_BASE "/%s", name);
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "open(%s): %s\n", path, strerror(errno));
    }
    return fd;
}
static void write_int_node(int fd, int v) {
    if (fd < 0) return;
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%d", v);
    lseek(fd, 0, SEEK_SET);
    if (write(fd, buf, (size_t)len) < 0) {
        fprintf(stderr, "write_int(%d): %s\n", v, strerror(errno));
    }
}

/* Init; only place we write "enable" */
static int aw_fast_init(void) {
    fd_enable  = open_node("enable");
    fd_mode    = open_node("led_mode");
    fd_level   = open_node("led_level");
    fd_speed   = open_node("led_speed");
    fd_switch  = open_node("led_switch");
    fd_cr      = open_node("custum_rgb_r");
    fd_cg      = open_node("custum_rgb_g");
    fd_cb      = open_node("custum_rgb_b");
    fd_led_set = open_node("led_set");
    fd_r1      = open_node("Led_rgb_r1");
    fd_g1      = open_node("Led_rgb_g1");
    fd_b1      = open_node("Led_rgb_b1");
    fd_r2      = open_node("Led_rgb_r2");
    fd_g2      = open_node("Led_rgb_g2");
    fd_b2      = open_node("Led_rgb_b2");

    if (fd_enable<0 || fd_mode<0 || fd_level<0 || fd_speed<0 ||
        fd_switch<0 || fd_cr<0 || fd_cg<0 || fd_cb<0 || fd_led_set<0) {
        fprintf(stderr, "ERROR: Missing singleadc-joypad core sysfs nodes\n");
        return -1;
    }

    write_int_node(fd_enable, 1);   /* only once */

    write_int_node(fd_mode,   1);
    write_int_node(fd_level,  100);
    write_int_node(fd_speed,  0);
    write_int_node(fd_switch, 1);
    return 0;
}

/* Core color write */
static void joy_push_color(int r, int g, int b) {
    apply_calibration(&r, &g, &b);
    if (r < 0) r = 0; if (r > 255) r = 255;
    if (g < 0) g = 0; if (g > 255) g = 255;
    if (b < 0) b = 0; if (b > 255) b = 255;

    write_int_node(fd_switch, 1);
    write_int_node(fd_cr, r);
    write_int_node(fd_cg, g);
    write_int_node(fd_cb, b);
    write_int_node(fd_led_set, 1);
}

static void aw_push_both(int r, int g, int b) { joy_push_color(r, g, b); }
static void aw_push_left(int r, int g, int b) { joy_push_color(r, g, b); }
static void aw_push_right(int r, int g, int b){ joy_push_color(r, g, b); }

/* Fades */
static void aw_fade_both(int *cur_r, int *cur_g, int *cur_b,
                         int tr, int tg, int tb, int steps, int us_per_step) {
    int sr = *cur_r, sg = *cur_g, sb = *cur_b;
    for (int s = 1; s <= steps; s++) {
        int nr = sr + ((tr - sr) * s + steps / 2) / steps;
        int ng = sg + ((tg - sg) * s + steps / 2) / steps;
        int nb = sb + ((tb - sb) * s + steps / 2) / steps;
        aw_push_both(nr, ng, nb);
        usleep(us_per_step);
    }
    *cur_r = tr; *cur_g = tg; *cur_b = tb;
}

static void aw_fade_split(int *cl_r, int *cl_g, int *cl_b,
                          int *cr_r, int *cr_g, int *cr_b,
                          int Lr, int Lg, int Lb, int Rr, int Rg, int Rb,
                          int steps, int us_per_step) {
    int slr = *cl_r, slg = *cl_g, slb = *cl_b;
    int srr = *cr_r, srg = *cr_g, srb = *cr_b;

    for (int s = 1; s <= steps; s++) {
        int ln_r = slr + ((Lr - slr) * s + steps / 2) / steps;
        int ln_g = slg + ((Lg - slg) * s + steps / 2) / steps;
        int ln_b = slb + ((Lb - slb) * s + steps / 2) / steps;
        int rn_r = srr + ((Rr - srr) * s + steps / 2) / steps;
        int rn_g = srg + ((Rg - srg) * s + steps / 2) / steps;
        int rn_b = srb + ((Rb - srb) * s + steps / 2) / steps;

        int avg_r = (ln_r + rn_r) / 2;
        int avg_g = (ln_g + rn_g) / 2;
        int avg_b = (ln_b + rn_b) / 2;

        joy_push_color(avg_r, avg_g, avg_b);
        usleep(us_per_step);
    }
    *cl_r = Lr; *cl_g = Lg; *cl_b = Lb;
    *cr_r = Rr; *cr_g = Rg; *cr_b = Rb;
}

/* Fade-out */
static void aw_fadeout_black(int cur_r, int cur_g, int cur_b) {
    int steps = 30;
    int v0 = (cur_r + cur_g + cur_b) / 3;
    for (int s = 1; s <= steps; s++) {
        int v = v0 + ((0 - v0) * s + steps / 2) / steps;
        joy_push_color(v, v, v);
        usleep((1000000 / 3) / steps);
    }
    write_int_node(fd_switch, 0);
}

/* Apply effect 1–5 config */
static void apply_hw_effect_config(int mode,
                                   int level,
                                   int speed,
                                   int main_r, int main_g, int main_b,
                                   int follow_r, int follow_g, int follow_b) {
    apply_calibration(&main_r, &main_g, &main_b);
    apply_calibration(&follow_r, &follow_g, &follow_b);

    if (main_r < 0) main_r = 0; if (main_r > 255) main_r = 255;
    if (main_g < 0) main_g = 0; if (main_g > 255) main_g = 255;
    if (main_b < 0) main_b = 0; if (main_b > 255) main_b = 255;

    if (follow_r < 0) follow_r = 0; if (follow_r > 255) follow_r = 255;
    if (follow_g < 0) follow_g = 0; if (follow_g > 255) follow_g = 255;
    if (follow_b < 0) follow_b = 0; if (follow_b > 255) follow_b = 255;

    if (level < 0) level = 0;
    if (level > 100) level = 100;
    if (speed < 0) speed = 0;
    if (speed > 255) speed = 255;

    write_int_node(fd_mode,   mode);
    write_int_node(fd_level,  level);
    write_int_node(fd_speed,  speed);
    write_int_node(fd_switch, 1);

    write_int_node(fd_cr, main_r);
    write_int_node(fd_cg, main_g);
    write_int_node(fd_cb, main_b);
    write_int_node(fd_led_set, 1);

    if (fd_r2 >= 0) write_int_node(fd_r2, main_r);
    if (fd_g2 >= 0) write_int_node(fd_g2, main_g);
    if (fd_b2 >= 0) write_int_node(fd_b2, main_b);

    if (fd_r1 >= 0) write_int_node(fd_r1, follow_r);
    if (fd_g1 >= 0) write_int_node(fd_g1, follow_g);
    if (fd_b1 >= 0) write_int_node(fd_b1, follow_b);
}

/* Reset from effect 1–5 back to mode=1/speed=0; led_level handled separately */
static void reset_to_normal_mode(void) {
    write_int_node(fd_mode,   1);
    write_int_node(fd_speed,  0);
    write_int_node(fd_switch, 1);
}

/* ---------- Signals ---------- */
static volatile sig_atomic_t g_run = 1;
static void on_sig(int sig) { (void)sig; g_run = 0; }

int main(int argc, char **argv) {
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
    if (g_fps <= 0) g_fps = DEFAULT_FPS;

    if (want_rt) {
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = 2;
        sched_setscheduler(0, SCHED_FIFO, &sp);
#ifdef __linux__
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(0, &set);
        sched_setaffinity(0, sizeof(set), &set);
#endif
    }

    if (aw_fast_init() != 0) return 1;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* Caches/state */
    int last_unified_r=-1, last_unified_g=-1, last_unified_b=-1;
    int cur_unified_r=0,  cur_unified_g=0,  cur_unified_b=0;

    int last_l_r=-1, last_l_g=-1, last_l_b=-1;
    int last_r_r=-1, last_r_g=-1, last_r_b=-1;
    int cur_l_r=0,   cur_l_g=0,   cur_l_b=0;
    int cur_r_r=0,   cur_r_g=0,   cur_r_b=0;

    int last_split_mode  = -1; /* -1 unknown, 0 unified, 1 split */
    int last_effect_none = -1;

    int last_effect_value     = 0;   /* 0 => not in 1–5, otherwise 1–5 */
    int last_led_mode         = 1;
    int last_led_level_effect = 100;
    int last_led_speed        = 5;
    int last_main_r           = -1;
    int last_main_g           = -1;
    int last_main_b           = -1;
    int last_follow_r         = -1;
    int last_follow_g         = -1;
    int last_follow_b         = -1;

    int last_led_level_normal = 100; /* non 1–5 modes */
    bool last_screen_on = is_screen_on();

    const int  steps    = FADE_STEPS;
    const int  step_us  = (1000000 / g_fps) / steps;
    const long frame_ns = (g_fps > 0) ? (1000000000L / g_fps) : 16666666L;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long long deadline_ns =
        (long long)now.tv_sec * 1000000000LL + now.tv_nsec + frame_ns;

    while (g_run) {
        bool screen_on = is_screen_on();
        bool just_left_hw_effect = false;

        char ef[PROP_VALUE_MAX] = {0};
        int eff_len = __system_property_get(g_effect_prop, ef);
        bool effect_is_none = (eff_len > 0 && is_effect_none(ef));
        int effect_value = -1;
        if (!effect_is_none && eff_len > 0) {
            char *end = NULL;
            long v = strtol(ef, &end, 10);
            if (end != ef && *end == '\0') {
                effect_value = (int)v;
            }
        }
        bool hw_effect = (effect_value >= 1 && effect_value <= 5);

        char spv[PROP_VALUE_MAX] = {0};
        int split = (__system_property_get(g_split_prop, spv) > 0 && spv[0]=='1');

        bool need_effect_reinit = false;

        if (!last_screen_on && screen_on) {
            if (hw_effect) {
                need_effect_reinit = true;
            } else {
                last_unified_r = last_unified_g = last_unified_b = -1;
                last_l_r = last_l_g = last_l_b = -1;
                last_r_r = last_r_g = last_r_b = -1;
            }
        }
        last_screen_on = screen_on;

        if (!screen_on) {
            clock_gettime(CLOCK_MONOTONIC, &now);
            long long now_ns =
                (long long)now.tv_sec * 1000000000LL + now.tv_nsec;
            if (now_ns < deadline_ns) {
                struct timespec ts;
                ts.tv_sec  = (time_t)(deadline_ns / 1000000000LL);
                ts.tv_nsec = (long)(deadline_ns % 1000000000LL);
                while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
                }
            }
            deadline_ns += frame_ns;
            continue;
        }

        if (hw_effect) {
            int effect_mode = effect_value + 1; /* 1->2, 2->3, 3->4, 4->5, 5->6 */

            char val[PROP_VALUE_MAX] = {0};
            int n = __system_property_get(g_prop, val);
            if (n <= 0) {
                strncpy(val, "#000000", sizeof(val)-1);
                val[sizeof(val)-1] = '\0';
            }
            int main_r = 0, main_g = 0, main_b = 0;
            if (!parse_hex_rgb(val, &main_r, &main_g, &main_b)) {
                main_r = main_g = main_b = 0;
            }

            int follow_r = 255, follow_g = 255, follow_b = 255;
            (void)read_prop_hex_rgb(g_prop_follow,
                                    &follow_r, &follow_g, &follow_b,
                                    "#FFFFFF");

            int level = get_effect_led_level();
            int speed = get_effect_speed();

            if (need_effect_reinit ||
                effect_value          != last_effect_value     ||
                effect_mode           != last_led_mode         ||
                level                 != last_led_level_effect ||
                speed                 != last_led_speed        ||
                main_r                != last_main_r           ||
                main_g                != last_main_g           ||
                main_b                != last_main_b           ||
                follow_r              != last_follow_r         ||
                follow_g              != last_follow_g         ||
                follow_b              != last_follow_b) {

                apply_hw_effect_config(effect_mode,
                                       level,
                                       speed,
                                       main_r, main_g, main_b,
                                       follow_r, follow_g, follow_b);

                last_led_mode         = effect_mode;
                last_led_level_effect = level;
                last_led_speed        = speed;
                last_main_r           = main_r;
                last_main_g           = main_g;
                last_main_b           = main_b;
                last_follow_r         = follow_r;
                last_follow_g         = follow_g;
                last_follow_b         = follow_b;
                last_effect_value     = effect_value;
            }
        } else {
            /* Leaving 1–5 -> non-1–5 (follow/none/etc.) */
            if (last_effect_value >= 1 && last_effect_value <= 5) {
                reset_to_normal_mode();
                write_int_node(fd_level, 100);      /* force full brightness */
                last_led_level_normal = 100;
                last_effect_value     = 0;
                last_led_mode         = 1;
                last_led_level_effect = 100;
                last_led_speed        = 0;
                last_main_r = last_main_g = last_main_b = -1;
                last_follow_r = last_follow_g = last_follow_b = -1;
                just_left_hw_effect   = true;
            }

            if (effect_is_none != last_effect_none ||
                split          != last_split_mode) {

                last_effect_none = effect_is_none;
                last_split_mode  = split ? 1 : 0;

                last_unified_r = last_unified_g = last_unified_b = -1;
                last_l_r = last_l_g = last_l_b = -1;
                last_r_r = last_r_g = last_r_b = -1;
            }

            if (effect_is_none && split) {
                int Lr=128,Lg=128,Lb=128, Rr=128,Rg=128,Rb=128;
                char scl[PROP_VALUE_MAX] = {0};
                bool follow_brightness =
                    (__system_property_get(g_scale_prop, scl) > 0 && scl[0] == '1');

                if (follow_brightness) {
                    /* Sampler pre-scales left/right_hex per screen brightness. */
                    (void)read_prop_hex_rgb(g_left_hex_prop,  &Lr,&Lg,&Lb, "#808080");
                    (void)read_prop_hex_rgb(g_right_hex_prop, &Rr,&Rg,&Rb, "#808080");
                } else {
                    if (!read_prop_hex_rgb(g_left_hex_custom,  &Lr,&Lg,&Lb, NULL)) {
                        (void)read_prop_hex_rgb(g_left_hex_prop,  &Lr,&Lg,&Lb,  "#808080");
                    }
                    if (!read_prop_hex_rgb(g_right_hex_custom, &Rr,&Rg,&Rb, NULL)) {
                        (void)read_prop_hex_rgb(g_right_hex_prop, &Rr,&Rg,&Rb, "#808080");
                    }
                    apply_static_rgb_brightness(&Lr, &Lg, &Lb);
                    apply_static_rgb_brightness(&Rr, &Rg, &Rb);
                }

                if (Lr != last_l_r || Lg != last_l_g || Lb != last_l_b ||
                    Rr != last_r_r || Rg != last_r_g || Rb != last_r_b) {

                    aw_fade_split(&cur_l_r,&cur_l_g,&cur_l_b,
                                  &cur_r_r,&cur_r_g,&cur_r_b,
                                  Lr,Lg,Lb, Rr,Rg,Rb,
                                  steps, step_us);

                    last_l_r=Lr; last_l_g=Lg; last_l_b=Lb;
                    last_r_r=Rr; last_r_g=Rg; last_r_b=Rb;

                    int avg_r = (Lr + Rr) / 2;
                    int avg_g = (Lg + Rg) / 2;
                    int avg_b = (Lb + Rb) / 2;
                    cur_unified_r = last_unified_r = avg_r;
                    cur_unified_g = last_unified_g = avg_g;
                    cur_unified_b = last_unified_b = avg_b;
                }
            } else {
                int r=128,g=128,b=128;
                if (effect_is_none) {
                    /* In Follow Screen Brightness mode the GammaRgbSampler
                     * already writes the brightness-scaled value into rgb_hex;
                     * reading rgb_hex_custom and scaling here would race the
                     * sampler and cause flicker. Defer to rgb_hex in that
                     * mode. In manual LED-brightness mode we read the unscaled
                     * custom hex and scale ourselves (mode=1 ignores led_level).
                     */
                    char scl[PROP_VALUE_MAX] = {0};
                    bool follow_brightness =
                        (__system_property_get(g_scale_prop, scl) > 0 && scl[0] == '1');
                    if (follow_brightness) {
                        (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#808080");
                    } else {
                        if (!read_prop_hex_rgb(g_prop_custom, &r, &g, &b, NULL)) {
                            (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#808080");
                        }
                        apply_static_rgb_brightness(&r, &g, &b);
                    }
                } else {
                    /* Screen RGB (follow): sampler already pre-scales rgb_hex. */
                    (void)read_prop_hex_rgb(g_prop, &r, &g, &b, "#808080");
                }

                /* led_level for non-1–5 effects:
                 *   #000000  => 0
                 *   otherwise => 100 (mode=1 ignores led_level anyway; for
                 *                     follow, sampler owns brightness)
                 * Skip on the first frame after leaving 1–5 so the explicit
                 * led_level=100 from the transition block always wins.
                 */
                if (!just_left_hw_effect) {
                    int desired_level = (r == 0 && g == 0 && b == 0) ? 0 : 100;
                    if (desired_level != last_led_level_normal) {
                        write_int_node(fd_level, desired_level);
                        last_led_level_normal = desired_level;
                    }
                }

                if (r != last_unified_r || g != last_unified_g || b != last_unified_b) {
                    aw_fade_both(&cur_unified_r,&cur_unified_g,&cur_unified_b,
                                 r, g, b, steps, step_us);
                    last_unified_r = r; last_unified_g = g; last_unified_b = b;
                }
            }
        }

        clock_gettime(CLOCK_MONOTONIC, &now);
        long long now_ns =
            (long long)now.tv_sec * 1000000000LL + now.tv_nsec;
        if (now_ns < deadline_ns) {
            struct timespec ts;
            ts.tv_sec  = (time_t)(deadline_ns / 1000000000LL);
            ts.tv_nsec = (long)(deadline_ns % 1000000000LL);
            while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
            }
        }
        deadline_ns += frame_ns;
    }

    if (last_effect_value >= 1 && last_effect_value <= 5) {
        aw_fadeout_black(0, 0, 0);
    } else if (last_split_mode == 1 && last_effect_none == 1) {
        int avg = (cur_l_r + cur_l_g + cur_l_b +
                   cur_r_r + cur_r_g + cur_r_b) / 6;
        aw_fadeout_black(avg, avg, avg);
    } else {
        aw_fadeout_black(cur_unified_r, cur_unified_g, cur_unified_b);
    }

    if (fd_enable  >=0) close(fd_enable);
    if (fd_mode    >=0) close(fd_mode);
    if (fd_level   >=0) close(fd_level);
    if (fd_speed   >=0) close(fd_speed);
    if (fd_switch  >=0) close(fd_switch);
    if (fd_cr      >=0) close(fd_cr);
    if (fd_cg      >=0) close(fd_cg);
    if (fd_cb      >=0) close(fd_cb);
    if (fd_led_set >=0) close(fd_led_set);
    if (fd_r1      >=0) close(fd_r1);
    if (fd_g1      >=0) close(fd_g1);
    if (fd_b1      >=0) close(fd_b1);
    if (fd_r2      >=0) close(fd_r2);
    if (fd_g2      >=0) close(fd_g2);
    if (fd_b2      >=0) close(fd_b2);
    return 0;
}

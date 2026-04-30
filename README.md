# GammaRGB

LED driver daemon for the AYANEO Pocket Air Mini joystick rings, running on
GammaOS. It watches a small set of Android system properties and drives the
`/dev/rz_led` character device to render either a solid colour, a split
(left/right) colour pair, a screen-following colour, or one of five animated
ring effects.

This repository hosts the `ayaneo_pocketairmini_rgb` branch, which targets
`aarch64-linux-android` and is cross-compiled with the Android NDK.

## Repository layout

```
.
|-- Makefile            Top-level build (cross-compiles for aarch64 Android)
|-- scripts/
|   |-- build.sh        Wrapper around `make` for convenience
|   `-- clean.sh        Removes the build directory
|-- src/
|   `-- gammargb.c      Daemon source
`-- build/              Produced by `make` (ignored in git)
```

## Requirements

- Android NDK r27c (or any recent NDK that ships the
  `aarch64-linux-androidXX-clang` wrapper). Default path is
  `/work/android-ndk-r27c`; override with `NDK=...`.
- GNU Make.
- A target device running GammaOS on the AYANEO Pocket Air Mini that exposes
  `/dev/rz_led`.

## Build

```sh
# Default: uses /work/android-ndk-r27c with API level 33
make

# Override NDK location / API level
make NDK=/opt/android-ndk-r27c API_LEVEL=33

# Build and strip
make strip

# Remove build artifacts
make clean
```

The resulting binary is written to `build/gammargb`.

Equivalent shell invocations:

```sh
./scripts/build.sh
./scripts/build.sh strip
./scripts/clean.sh
```

## Deploy to a device

```sh
make install-device           # uses `adb`; override with ADB=/path/to/adb
```

This pushes the binary to `/data/local/tmp/gammargb` and marks it executable.

## Hardware interface

The Pocket Air Mini exposes its two joystick rings through a single character
device, `/dev/rz_led`. Each ring has 8 LEDs and is updated by writing a
24-byte frame (8 LEDs * 3 bytes). Before each frame the daemon issues an
ioctl to select which ring receives the next write:

```
ioctl(fd, 0x40045201, &sel);   // sel = 0 -> RIGHT, sel = 1 -> LEFT
write(fd, frame, 24);
```

The stock firmware writes RIGHT first then LEFT on every refresh; `gammargb`
mirrors that order. Effect modes (1-5) are rendered entirely in user space at
60 FPS - there is no hardware brightness register on this device, so all
brightness scaling happens inside the daemon.

## Runtime

`gammargb` is intended to be launched by the init / property system on the
device. Once running it polls the following properties (default 30 Hz for
static / follow modes; effects always render at 60 Hz):

| Property                                       | Purpose                                         |
|------------------------------------------------|-------------------------------------------------|
| `persist.gammaos.primary.rgb_hex`              | Primary unified colour (`#RRGGBB`) written by the Screen RGB sampler after any brightness scaling it applies; also the source for effects 1-5 main colour |
| `persist.gammaos.primary.rgb_hex_custom`       | User-chosen unscaled primary colour for static (effect=`none`) mode |
| `persist.gammaos.primary.rgb_hex_follow`       | Follow colour for effects 1-5                   |
| `persist.gammaos.rgb.effect`                   | `none`, `follow`, or `1`-`5`                    |
| `persist.gammaos.rgb.color_split`              | `1` enables split mode (only with `none`)       |
| `persist.gammaos.rgb.left_hex` / `right_hex`   | Left / right colours for split mode (sampler-scaled) |
| `persist.gammaos.rgb.left_hex_custom` / `right_hex_custom` | User-chosen unscaled left / right colours |
| `persist.gammaos.rgb.led_brightness`           | 0-255 manual LED brightness slider; applies when `scale_with_brightness` is `0` across all effect modes |
| `persist.gammaos.rgb.min_led_brightness`       | 0-255 floor so very low slider values dim without extinguishing a non-black colour (default `14`) |
| `persist.gammaos.rgb.effect_speed`             | 0-255 speed for effects 1-5                     |
| `persist.gammaos.rgb.scale_with_brightness`    | `1` to derive LED level from screen brightness; `0` to use the manual `led_brightness` slider |
| `debug.tracing.screen_brightness`              | 0.0-1.0, used when scaling is enabled           |
| `sys.screen.state`                             | `on` / `off`; LEDs pause while off              |

### Brightness model

The LED brightness slider (`led_brightness`, 0-255) and the *Follow Screen
Brightness* toggle (`scale_with_brightness`) apply across every effect mode.
Because `/dev/rz_led` has no hardware brightness register, the daemon always
applies the slider itself; the only difference between paths is whether the
scaling happens in `scale_level` (effects) or `apply_static_rgb_brightness`
(static / split):

- **Effects 1-5** render frames in user space at 60 FPS. Each pixel is run
  through `scale_level(level_1_100)`. When *Follow Screen Brightness* is on,
  `level_1_100` tracks `debug.tracing.screen_brightness`; otherwise it is
  derived from `led_brightness` (0-255 mapped to 1-100). The main colour
  comes from `rgb_hex` and the secondary "follow" colour from
  `rgb_hex_follow`.
- **Static (`none`) mode** writes a single frame per change. In *follow*
  mode the `GammaRgbSampler` in SurfaceFlinger pre-scales `rgb_hex_custom`
  into `rgb_hex` and `gammargb` simply reads `rgb_hex` so there is only one
  writer. In *manual* mode `gammargb` reads the unscaled `rgb_hex_custom`
  and multiplies the RGB channels itself by `led_brightness / 255`, clamping
  to `min_led_brightness / 255` for any non-`#000000` colour so the LEDs
  never fully extinguish at low slider values. `#000000` bypasses the floor.
- **Split (`none` + `color_split=1`)** mirrors the static path using
  `left_hex_custom` / `right_hex_custom` per side.
- **Screen RGB (`follow`)** defers entirely to the sampler, which already
  applies the active brightness policy to `rgb_hex`.

### CLI

```
gammargb [<primary_prop>] [<fps>] \
         [--rt] [--enable-each] \
         [--grb] [--rgb] [--maxb=N] \
         [--gain-r=F] [--gain-g=F] [--gain-b=F] \
         [--hue-r=F]  [--hue-g=F]  [--hue-b=F] \
         [--c-green=F] [--c-blue=F] \
         [--m-red=F]   [--m-blue=F] \
         [--y-red=F]   [--y-green=F]
```

- The first positional argument overrides which property supplies the primary
  colour (default `persist.gammaos.primary.rgb_hex`).
- The second positional argument sets the poll rate in frames per second for
  static / follow modes (1-240, default 30). Effects always render at 60 FPS.
- `--rt` pins the process to CPU 0 with `SCHED_FIFO` priority 2.
- `--grb` / `--rgb` selects the wire byte order for `/dev/rz_led` frames
  (default GRB).
- `--maxb=N` clamps each channel to at most N (0-255, default 255).
- The calibration flags tune per-channel gain, hue cross-talk, and how the
  secondary CMY colours (cyan, magenta, yellow) are redistributed to the two
  contributing RGB channels.

## License

See the project repository on GitHub for licensing details.

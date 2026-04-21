# GammaRGB

LED driver daemon for Anbernic RG-series handhelds running GammaOS. It watches a
small set of Android system properties and drives the `singleadc-joypad` sysfs
interface to render either a solid colour, a split (left/right) colour pair, or
one of five built-in hardware effect modes.

This repository hosts the `anbernic_rgb` branch, which targets
`aarch64-linux-android` and is cross-compiled with the Android NDK.

## Repository layout

```
.
├── Makefile            Top-level build (cross-compiles for aarch64 Android)
├── scripts/
│   ├── build.sh        Wrapper around `make` for convenience
│   └── clean.sh        Removes the build directory
├── src/
│   └── gammargb.c      Daemon source
└── build/              Produced by `make` (ignored in git)
```

## Requirements

- Android NDK r27c (or any recent NDK that ships the
  `aarch64-linux-androidXX-clang` wrapper). Default path is
  `/work/android-ndk-r27c`; override with `NDK=...`.
- GNU Make.
- A target device running GammaOS on a supported Anbernic handheld that exposes
  `/sys/bus/platform/devices/singleadc-joypad/*`.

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

## Runtime

`gammargb` is intended to be launched by the init / property system on the
device. Once running it polls the following properties at `DEFAULT_FPS` (12 Hz):

| Property                                       | Purpose                                   |
|------------------------------------------------|-------------------------------------------|
| `persist.gammaos.primary.rgb_hex`              | Primary unified colour (`#RRGGBB`)        |
| `persist.gammaos.primary.rgb_hex_follow`       | Follow colour for effects 1-5             |
| `persist.gammaos.rgb.effect`                   | `none`, `follow`, or `1`-`5`              |
| `persist.gammaos.rgb.color_split`              | `1` enables split mode (only with `none`) |
| `persist.gammaos.rgb.left_hex` / `right_hex`   | Left / right colours for split mode       |
| `persist.gammaos.rgb.led_level`                | 0-100 brightness for effects 1-5          |
| `persist.gammaos.rgb.effect_speed`             | 0-255 speed for effects 1-5               |
| `persist.gammaos.rgb.scale_with_brightness`    | `1` to derive LED level from screen       |
| `debug.tracing.screen_brightness`              | 0.0-1.0, used when scaling is enabled     |
| `sys.screen.state`                             | `on` / `off`; LEDs pause while off        |

### CLI

```
gammargb [<primary_prop>] [<fps>] \
         [--rt] [--enable-each] \
         [--gain-r=F] [--gain-g=F] [--gain-b=F] \
         [--hue-r=F]  [--hue-g=F]  [--hue-b=F] \
         [--c-green=F] [--c-blue=F] \
         [--m-red=F]   [--m-blue=F] \
         [--y-red=F]   [--y-green=F]
```

- The first positional argument overrides which property supplies the primary
  colour (default `persist.gammaos.primary.rgb_hex`).
- The second positional argument sets the poll rate in frames per second
  (1-240, default 12).
- `--rt` pins the process to CPU 0 with `SCHED_FIFO` priority 2.
- The calibration flags tune per-channel gain, hue cross-talk, and how the
  secondary CMY colours (cyan, magenta, yellow) are redistributed to the two
  contributing RGB channels.

## License

See the project repository on GitHub for licensing details.

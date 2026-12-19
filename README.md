# GammaRGB

LED driver daemon for the TrimUI Brick Pro U (TG4070) running GammaOS. It
watches the GammaOS `persist.gammaos.rgb.*` properties and drives the 24 LEDs
of the console (top edge strip, both stick rings, F1/F2, shoulder strip)
through the controller MCU on `/dev/ttyMCU1`: a solid colour, a split
(left/right) pair, the screen-follow colour, or one of five effects.

This is the `trimui_brick_pro_u_rgb` branch, cross-compiled for
`aarch64-linux-android` with the Android NDK. The binary ships in the
GammaOSCoreVendor `trimui_brick_pro_u` vendor tree as `/vendor/bin/gammargb`.

## Hardware

- Frame to the MCU (115200 8N1): `FE EF EF FE`, `60 00`, then 24 x
  `FF c1 c2 c3`, then `5A A5 A5 5A` (106 bytes).
- LEDs 1-8 top strip, 9-12 left stick ring, 13 F1, 14 F2, 15-18 right stick
  ring (RGB chips); 19-24 shoulder strip R1, R2, two decorative, L2, L1 (GRB
  chips).
- Rails in `/sys/class/led_switch/ledswitch`: `LED_POWER_GPIO` (LEDs 1-18),
  `SUB_FAN_EN` (shoulder strip), `MCU_POWER_GPIO` and `IO_CTRL_EN` (MCU).
- Output is scaled to `persist.gammaos.rgb.hw_max` (default 110, TrimUI's own
  limit). `gammargb --off` blanks the LEDs and powers their rails down.

Effects: 1 rainbow (scrolls along the strips, swirls round the stick rings),
2 fade, 3 twinkle, 4 breath, 5 chase (glides along the strips and round the
rings).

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
- A TrimUI Brick Pro U running GammaOS with the `trimui_brick_pro_u` vendor.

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

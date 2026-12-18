<div align="center">
  <h1>Supertooth</h1>

  <picture style="display: inline-block;">
    <source media="(prefers-color-scheme: dark)" srcset="imgs/Behold_Supertooth.png">
    <source media="(prefers-color-scheme: light)" srcset="imgs/Behold_Supertooth.png">
    <img alt="Supertooth logo" src="imgs/Behold_Supertooth.png" width="180">
  </picture>
</div>

Supertooth is a C-based software-defined radio (SDR) project for observing Bluetooth traffic. It offers:

- Passive, wideband multi-channel monitoring for BR/EDR + LE
- Packet decoding for active Bluetooth connections as an outside party
- Pure host-side processing for using a HackRF, bladeRF or BirriaSDR (an MT7921AU USB Wi-Fi dongle) off-the-shelf

It includes two runtime binaries:

1. `supertooth`: CLI with various modes (bredr, le, and hybrid)
2. `supertooth-desktop`: Qt GUI application with live BR/EDR + LE capture, spectrum view, and packet log.

## Install

### Linux

Pre-built `.deb` packages are available on the [releases page](https://github.com/daltoncox/supertooth/releases). Download the latest package for your architecture and install it:

```bash
sudo apt install ./supertooth_*.deb
supertooth          # CLI
supertooth-desktop  # GUI
```

The package bundles dependencies such as Qt 6.8 and the radio libraries to make use of newer features than those offered by the apt sources. As such, binaries are placed in `/opt/supertooth` and are symlinked into `bin`.

### macOS (Apple Silicon)

Download the latest `supertooth_macos_arm64.dmg` from the [releases page](https://github.com/daltoncox/supertooth/releases), open it, and drag `Supertooth.app` to `/Applications`.

The CLI ships inside the bundle alongside the GUI:

```bash
/Applications/Supertooth.app/Contents/MacOS/supertooth -h
/Applications/Supertooth.app/Contents/MacOS/supertooth-desktop
```

> **Gatekeeper note:** macOS will likely refuse to open the app on first launch. To resolve this, open Settings -> Privacy & Security, scroll to the bottom, and under Security, click `Open Anyway`.

## Building from source

### Dependencies and Build Options

| Dependency | CMake Option | Build Default | In Release |
|---|---|---|---|
| `libhackrf` | ENABLE_HACKRF | ON | yes |
| `libbladerf` | ENABLE_BLADERF | OFF | yes |
| `libbirriasdr` | ENABLE_BIRRIASDR | OFF | yes |
| `Qt 6.8+` | BUILD_GUI | OFF | yes |
| - | BUILD_TESTS | OFF | no |
| - | SUPERTOOTH_PORTABLE (no AVX512/AMX, keeps AVX2) | OFF | yes |

> **NOTE:** liquid-dsp is also required to build this project. However, it is automatically pulled and statically compiled by CMake into the binaries, so there is no need to install it from a package manager. 

### Minimal Dependency Install (no GUI, only HackRF)

Linux (Debian-based):

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config git \
  libhackrf-dev
```

macOS (Homebrew):

```bash
brew install cmake pkg-config hackrf
```

### BirriaSDR (MT7921AU Wi-Fi dongle)

[BirriaSDR](https://github.com/luigifcruz/BirriaSDR) turns an MT7921AU USB Wi-Fi/Bluetooth dongle (USB IDs `0e8d:7961`, `3574:6211`, or the Wi-Fi-only Netgear A8000 `0846:9060`) into a 14-bit receiver. At 80 Msps it covers all 79 BR/EDR channels. It has no distro package, so build it into `/opt/birriasdr` first. The script pins a commit with the USB aggregation fix that 80 Msps needs to run without gaps:

```bash
sudo bash packaging/build-birriasdr-linux.sh      # or build-birriasdr-macos.sh
cmake -DENABLE_BIRRIASDR=ON ..
```

The dongle stays a normal Wi-Fi/Bluetooth card until a session uses it (`-d birria[:<usb-port>]`, or "BirriaSDR" in the GUI). On Linux, `supertooth-radio-helper` then unbinds its `mt7921u` and `btusb` drivers through pkexec, which asks for an admin password, cached for a few minutes. When the session ends, or if it crashes, the helper binds them again. If the card ever stays unbound, `sudo /opt/supertooth/libexec/supertooth-radio-helper --release <usb-port>` restores it. USB access without root needs the udev rule, which the `.deb` and `sudo cmake --install` both install to `/usr/lib/udev/rules.d` and apply to dongles already plugged in (you must be in the plugdev group). `cmake --install` also renames a same-named copy in `/etc/udev/rules.d` or `/etc/polkit-1/rules.d` to `*.disabled`, because a copy there would override the newly installed rule.

Devices are named by USB port (`birria:8-1`), because these dongles all report the same serial number. The only sample rates are 10, 20, 40 and 80 Msps, so sessions accept only windows of exactly those widths (BR/EDR: 10, 20, 40 or all 79 channels; LE: 5, 10, 20 or 40). Gain is set with raw codes (`-g LNA,LPF,DIG`; an invalid value prints the ranges). Active Info Collection (`--hci`) cannot use the dongle's own Bluetooth adapter.

### GUI Dependency (needs Qt 6.8+)

The GUI requires **Qt 6.8+** with Quick, QuickLayouts, and Graphs. On certain distros, such as Ubuntu Noble (24.04) and earlier, it is not available through `apt` and must be installed from elsewhere. This could affect other applications that use Qt if you are not careful, so discretion is advised.

macOS users can use the Homebrew package:

```bash
brew install qt@6
```

## Build

```bash
cd supertooth
mkdir build
cd build
cmake ..
make
```

To enable certain features, pass their corresponding arguments from the above table to CMake. For example, `cmake -DENABLE_BLADERF=ON ..`.

> **x86-64 CPU requirement:** x86-64 builds (including the release `.deb`) are compiled for `x86-64-v3` and require a CPU with AVX2/FMA/BMI2 (Intel Haswell, AMD Zen, or newer); on older CPUs the program exits with a message at startup. To build for generic x86-64 instead, configure with `-DSUPERTOOTH_X86_LEVEL=`. ARM builds (Apple Silicon, Linux arm64) are unaffected.



Output binaries are in `build/src/apps/cli/supertooth` (CLI) and `build/src/apps/gui/supertooth-desktop` (GUI, plus `Supertooth.app` on macOS).

## Run

All binaries require a HackRF, bladeRF or BirriaSDR dongle by default. A plain run picks a dedicated SDR before a BirriaSDR dongle; choose one with `-d` (list them with `supertooth devices`):

```bash
./build/src/apps/cli/supertooth le
./build/src/apps/cli/supertooth bredr
./build/src/apps/cli/supertooth hybrid
./build/src/apps/gui/supertooth-desktop
```

Running `supertooth` with no arguments (or `-h`) prints the mode list.
Each mode has its own help with `General Options` plus the sections that
apply to it (`BREDR Options`, `LE Options`):

```bash
./build/src/apps/cli/supertooth hybrid -h
```

CLI output defaults to `--view summary`. All decode modes also accept
`--view full|summary|devices`.

### Active Info Collection (BR/EDR)

Once a piconet's address (LAP + UAP) is known, Supertooth can ask its
central for more information through one of this machine's Bluetooth
adapters (`--hci hciN`; a bare `--hci` lists them). The GUI has the same
switches and an adapter dropdown.

```bash
# names only (no privileges needed)
./build/src/apps/cli/supertooth bredr --hci hci0 --probe-names on
# plus LMP version, manufacturer and features (needs CAP_NET_RAW: runs
# supertooth-hci-helper, which asks via polkit unless you are in the
# supertooth group)
./build/src/apps/cli/supertooth bredr --hci hci0 --probe-extended-info on
# also scan for discoverable devices every 30 s
./build/src/apps/cli/supertooth bredr --hci hci0 --probe-discoverable on
```

Devices that only the inquiry scan found are never paged unless you add
`--page-discoverable on`. Use `--discover-interval 10|30|60|120|300` to
change the scan interval.

The `.deb` and a root `sudo cmake --install` create a `supertooth` group
and add you to it. Members can run both privileged helpers (`hci` and
`radio`) without a password; log out and back in after installing.

### Exporting devices

`--export-devices <file>` writes the device list when the session ends:
JSON if the name ends in `.json`, otherwise CSV. In the GUI, use
Export (CSV, JSON or TXT) on the Devices page toolbar (Ctrl+E).

## Architecture

### Source layout

```text
src/
  apps/
    cli/        CLI application code for various modes and views
    gui/        Qt GUI application
  core/
    dsp/           Shared DSP utilities 
    models/        Shared packet and receive metadata types
    radio/         Radio integration and sample dispatcher
    service/       Session API, channel processors, channelizer_service
    protocol/
      ble/         BLE bitstream decoder, codec, registry, display utilities, BT assigned numbers
      bredr/       BR/EDR bitstream decoder, codec, registry, clock recovery, display utilities
```

## References
- [Ubertooth One](https://greatscottgadgets.com/ubertoothone/) - The primary inspiration for this project (hence the name).
- [libbtbb](https://github.com/greatscottgadgets/libbtbb) - Reference for many of the algorithms.
- [liquid-dsp](https://liquidsdr.org/) - A fantastic DSP library.

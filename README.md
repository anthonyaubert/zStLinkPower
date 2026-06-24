# zStLinkPower

A small command-line tool to drive the **STMicroelectronics STLINK-V3PWR** from
macOS / Linux, written in [Zig](https://ziglang.org/). It controls the
programmable power output, streams voltage and current measurements, and drives
the four bridge **GPIO** lines (`IO0..IO3`) — all over USB, using only
`libusb`, with no ST proprietary library required.

## Features

- **Power control** — turn the target supply on/off, set the output voltage.
- **Voltage measurement** — continuous readout of the target voltage (USB bulk).
- **Current streaming** — timestamped current samples at a configurable rate.
- **Bridge GPIO** — configure, write and read the `IO0..IO3` lines, plus a
  wiring self-test.
- **Raw shell passthrough** — send any command to the device's VCP shell.

## Requirements

- Zig **0.16.0**
- `libusb` 1.0 (`brew install libusb` on macOS, `apt install libusb-1.0-0-dev`
  on Debian/Ubuntu)
- An STLINK-V3PWR (PID `0x3754`/`0x3757`). The bridge code also recognizes
  STLINK-V3E/V3 (`0x374E`/`0x374F`).

## Building

```sh
zig build           # produces zig-out/bin/zStLinkPower
zig build run -- pwr get
```

The build script auto-detects the Homebrew prefix (`/opt/homebrew` on Apple
Silicon, `/usr/local` on Intel) for the `libusb` headers and library.

### macOS note

If you hit permission errors, make sure no other tool (STM32CubeMonitor, the ST
Power Monitor app, …) is holding the device open.

## Usage

```
zStLinkPower                 periodic voltage measurement
zStLinkPower pwr on          turn power output ON
zStLinkPower pwr off         turn power output OFF
zStLinkPower pwr get         get power state
zStLinkPower volt <mV>       set voltage (1600-3600, step 100)
zStLinkPower volt get        get current voltage setting
zStLinkPower curr <ms> [hz]  stream current samples for <ms> at [hz]
                             (default 1000 Hz); stdout: "<t_ms> <uA>"
zStLinkPower raw <cmd>       send a raw shell command (e.g. 'help')
zStLinkPower gpio init <pin> <in|out|out-od>   configure a bridge GPIO
zStLinkPower gpio write <pin> <0|1>            drive an output GPIO
zStLinkPower gpio read <pin>                   read a GPIO level
zStLinkPower gpio test                         wiring self-test
                             <pin> = 0..3 or io0..io3 (Bridge_GPIO0..3)
```

### Examples

```sh
# Set the output to 3.3 V and turn it on
zStLinkPower volt 3300
zStLinkPower pwr on

# Continuously print the target voltage
zStLinkPower

# Stream current for 2 s at 2 kHz into a file
zStLinkPower curr 2000 2000 > current.log

# Drive IO0 high, then read it back
zStLinkPower gpio init io0 out
zStLinkPower gpio write io0 1
zStLinkPower gpio read io0

# Any device shell command
zStLinkPower raw help
```

## Bridge GPIO

The STLINK-V3PWR exposes four general-purpose lines, `Bridge_GPIO0..3`, on its
22-pin (2×11, 2.54 mm) bridge connector. They are driven through ST's bridge
USB protocol (command prefix `0xFC`, opcodes `0x60`/`0x61`/`0x62` for
init/write/read).

> **Prerequisite:** the GPIO lines do nothing at the connector unless **T_VCC
> (pin 13) is powered** — it is the reference for the bridge level shifters.
> See [⚠️ T_VCC is required](#️-t_vcc-is-required) below before wiring anything.

GPIO configuration **persists in the device** until reconfigured or
power-cycled, so `init` in one invocation is still in effect for a later
`write`/`read`.

### Connector pinout (bridge, 2×11)

```
        odd column                        even column
   1  | TRIG_OUT   |                  | TRIG_IN    |  2
   3  | IO0  GPIO0 |  <-- GPIO        | SPI_NSS    |  4
   5  | IO1  GPIO1 |  <-- GPIO        | SPI_MOSI   |  6
   7  | IO2  GPIO2 |  <-- GPIO        | SPI_MISO   |  8
   9  | IO3  GPIO3 |  <-- GPIO        | SPI_SCK    | 10
  11  | +5V        |                  | GND        | 12
  13  | T_VCC      |  <-- REF IN      | I2C_SCL    | 14
  15  | CAN_RX     |                  | CAN_TX     | 16
  17  | UART_RTS   |                  | UART_RXD   | 18
  19  | UART_TXD   |                  | UART_CTS   | 20
  21  | I2C_SDA    |                  | (NC)       | 22
```

Only `IO0..IO3` (pins 3, 5, 7, 9) are addressable as GPIO. The SPI signals
(`SPI_NSS/MOSI/MISO/SCK`, pins 4, 6, 8, 10) belong to the SPI engine and are
**not** controllable through the GPIO commands.

### ⚠️ T_VCC is required

Pin **13 (T_VCC)** is the reference voltage for the bridge I/O level shifters
and **must be supplied** (1.65–3.6 V, referenced to GND on pin 12). It is a
*separate, dedicated pin*: powering your target board does not power it.

If T_VCC is left floating, `gpio init/write/read` still succeed and a pin reads
back its own driven value, but the connector pins are high-impedance, so no
signal actually reaches the outside world. Always tie T_VCC to your logic
voltage before wiring anything to `IO0..IO3`.

The device's own programmable output is a convenient 3.3 V source for T_VCC:

```sh
zStLinkPower volt 3300
zStLinkPower pwr on
```

Note that the power output resets to **off** when the USB cable is
re-plugged, so re-run `pwr on` (and thus re-power T_VCC) after reconnecting.

### Wiring self-test

`gpio test` drives each `IO` line high and low and reads the others back, in a
single USB session. A jumper between two IO pins is reported as a confirmed
pair:

```sh
# With a jumper IO0<->IO1 and another IO2<->IO3, and T_VCC powered:
zStLinkPower gpio test
# PAIR: IO0 <-> IO1 connected
# PAIR: IO2 <-> IO3 connected
```

If you get `no confirmed pair`, either the jumpers are open or T_VCC (pin 13)
is not powered.

## Project layout

| File             | Purpose                                                       |
|------------------|---------------------------------------------------------------|
| `src/main.zig`   | CLI argument parsing and command dispatch                     |
| `src/usb.zig`    | libusb bridge transport: voltage measurement + GPIO commands  |
| `src/power.zig`  | VCP serial shell: power/voltage/current commands              |

## Credits

The bridge GPIO byte layout was cross-checked against ST's open-source
[STLINK-V3-BRIDGE](https://github.com/martonmiklos/STLINK-V3-BRIDGE_libusb)
C++ API and the STLINK-V3PWR user manual. This project is not affiliated with
or endorsed by STMicroelectronics.

## License

[MIT](LICENSE) © 2026 Anthony Aubert

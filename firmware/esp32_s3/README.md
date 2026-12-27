# ESP32-S3 Hardware Bridge v2.1

This Arduino sketch is the firmware counterpart to the PC `Esp32HidInput`
backend. It receives 16-byte control frames over the USB serial connection at
921600 baud, runs the stick mixer on a 1 kHz schedule, and can return 12-byte
telemetry frames. The native USB connection also exposes a standard HID
gamepad and relative HID mouse; the selected mode is controlled by the frame's
`HID Mouse` flag.

## Requirements

- ESP32-S3 board with native USB device support and Arduino-ESP32 core 3.x.
- Arduino IDE 2.x or `arduino-cli`, with the ESP32-S3 board package installed.
- Select a board USB mode that supports TinyUSB HID and CDC serial (commonly
  **USB-OTG (TinyUSB)** with **USB CDC On Boot** enabled).
- Optional Victrix USB input: MAX3421E USB Host Shield and the
  [USB Host Shield Library 2.0](https://github.com/felis/USB_Host_Shield_2.0).

The sketch compiles without the host shield by default. To enable host polling,
add `-DENABLE_USB_HOST_VICTRIX` to the build's compiler flags and install the
USB Host Shield Library 2.0. The sketch includes the library's `USB`/`XBOXUSB`
interfaces to poll right-stick axes and buttons over a MAX3421E shield. The
host headers are included before the Arduino USB-device headers to accommodate
their identically named `USB` class and global device object. The library's
`XBOXUSB` driver is for wired Xbox 360/XInput devices with supported
identifiers; it is not a generic USB gamepad driver and does not cover every
Victrix model or wireless receiver. Confirm the specific controller is
supported by that library before relying on host input.

The MAX3421E shield and the ESP32-S3 native USB HID device use separate USB
connections. Shield wiring, SPI pins, interrupt pin, chip-select, and host
power depend on the carrier/shield; verify those pins and the library's ESP32
board definitions for your hardware. Some shield/library combinations may
need pin-definition adjustments to work on an ESP32-S3. Native USB VID/PID
descriptors are left at the Arduino-ESP32 core defaults (they are not set by
this sketch and can vary by core/board configuration). The PC backend's Auto
discovery only considers Espressif VID `303A` with PID `0002` or `1001`.
Select the COM port manually if your board uses other descriptors.

## Upload and connect

1. Select the ESP32-S3 board and a USB mode that enables both CDC and HID.
2. Select the ESP32-S3 USB port, compile, and upload this sketch.
3. Keep the native USB cable connected to the PC for serial control and HID
   output. If using a MAX3421E shield, connect the Victrix controller to that
   shield and provide its required USB power.
4. Configure the PC backend for the same serial port and **921600** baud.

The sketch emits no text diagnostics on the serial channel: bytes on that
channel are reserved for framed protocol data. If a valid control frame stops
arriving for more than 150 ms, stick output and buttons are released and the
telemetry status sets the fail-safe bit. The bridge remains available for a
new frame without rebooting.

## Wire protocol

All multibyte values are little-endian. The checksum is the XOR of every
preceding byte in that frame; it is a lightweight framing check, not a
cryptographic integrity mechanism.

### PC to ESP32-S3 control frame (16 bytes)

| Offset | Size | Meaning |
|---:|---:|---|
| 0 | 1 | `0xAA` |
| 1 | 1 | `0x55` |
| 2 | 2 | Signed `dx`, clamped to `-32767..32767` |
| 4 | 2 | Signed `dy`, clamped to `-32767..32767` |
| 6 | 1 | Flags: bit 0 trigger, bit 1 telemetry request, bit 2 rapid-fire, bit 3 relative HID mouse (`0` selects gamepad) |
| 7 | 1 | Physical stick anti-drift deadzone, clamped to `0..30` |
| 8 | 1 | Correction gain percent, clamped to `10..250` |
| 9 | 1 | EMA smoothing percent, clamped to `0..90` |
| 10 | 1 | Response curve: `0` linear, `1` micro-aim boost, `2` S-curve |
| 11 | 1 | Minimum nonzero correction output, clamped to `0..32` |
| 12 | 1 | Per-axis output clamp, clamped to `10..127` |
| 13 | 1 | Rapid-fire half-period in milliseconds, clamped to `10..250` |
| 14 | 1 | Rolling sequence number |
| 15 | 1 | XOR of bytes `0..14` |

### ESP32-S3 to PC telemetry frame (12 bytes)

One telemetry response is queued for each valid control frame with flag bit 1
set; its sequence byte echoes that request's sequence number. Responses are
drained on DSP ticks and written only when the serial transmit buffer has room.
Queued responses continue to be sent during fail-safe, with status bit 2 set.

| Offset | Size | Meaning |
|---:|---:|---|
| 0 | 1 | `0xAA` |
| 1 | 1 | `0x56` |
| 2 | 1 | Status: bit 0 bridge ready, bit 1 host controller connected (when enabled), bit 2 fail-safe active |
| 3 | 1 | Physical button mask: bits 0..7 are LT, RT, LB, RB, A, B, X, Y |
| 4 | 1 | Signed physical right-stick X (`-127..127`) |
| 5 | 1 | Signed physical right-stick Y (`-127..127`) |
| 6 | 1 | Signed mixed output X (`-127..127`) |
| 7 | 1 | Signed mixed output Y (`-127..127`) |
| 8 | 2 | DSP tick duration in microseconds |
| 10 | 1 | Acknowledged control-frame sequence |
| 11 | 1 | XOR of bytes `0..10` |

## DSP and HID behavior

The 1 kHz mixer applies, in order: physical stick anti-drift deadzone, gain and
response curve to the PC correction, minimum-output boost, physical/correction
mix, per-axis clamp, then EMA smoothing. Curve 1 applies a square-root
micro-aim boost; curve 2 applies smoothstep shaping. Output axes are signed
8-bit values. The rapid-fire flag gates the trigger at the configured
half-period. In gamepad mode the mixed axes are sent to the right stick and the
trigger is sent to RT; supported physical buttons are passed through. In mouse
mode the mixed axes become relative mouse deltas and trigger controls the left
mouse button. PC `dx`/`dy` is accumulated and consumed once at the next DSP
tick rather than replayed for the fail-safe timeout. A zero-delta frame with
zero flags immediately clears pending movement, smoothing state, and HID
buttons/axes; subsequent nonzero frames resume output normally.

Without `ENABLE_USB_HOST_VICTRIX`, telemetry reports no physical buttons or
stick input and the host-connected status bit stays clear. The sketch still
accepts PC-generated movement and produces its selected native USB HID output.

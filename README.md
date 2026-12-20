# IR Beam (3DS homebrew)

Record and send infrared from the 3DS IR port, using libctru's `ir:USER` service.

**Status: written but not yet compiled or run on hardware.** The build environment I wrote it in could not reach the devkitPro servers. Expect to tweak the settings below.

## What it does

| Menu item | What happens |
|---|---|
| Learn a remote | Polls the IR receive bit and measures the remote's burst and gap lengths, then replays them through the carrier sender. Press one button on the remote while the 3DS top-edge IR window faces it. A sends a test, Y saves it under a name (`.irl`). If Polls goes up but Hits stays at 0 while you press the remote, press R to turn on background receive and try again. |
| Record raw bytes (advanced) | Captures the bytes the IR chip's serial decoder produces. Useful for other IrDA devices, but TV remotes will not replay from it. B stops and asks for a name (Cancel keeps the default name) and saves to `sdmc:/3ds/irbeam/<name>.irc`. |
| Saved beams | Your library, with one level of folders (one per remote). Tap a row, or use Up/Down and A, to open a folder or send a beam. Rename, delete and New folder are on-screen buttons (X, Y and L on the buttons). Left/Right turn pages. |
| Send NEC code | Builds a standard NEC frame (address, command) for TV, stereo and similar remotes. Y saves the code under a name. |
| Send Sony SIRC-12 | Builds a 12-bit Sony frame, repeated 3 times. Y saves the code under a name. |
| Carrier test | Sends a continuous ~38 kHz burst while A is held. |
| Settings | Bit-rate value (3 to 9). |

## Hardware limits you should know about

The 3DS IR port is an **IrDA-style serial transceiver** (UART bytes over IR), not a TV-remote sensor or an IR blaster.

- **Sending remote codes (NEC and Sony)** works by faking a carrier. A byte `0x55` at 8N1 alternates every bit, so the LED toggles at half the baud rate. The chip only accepts bit-rate values 3 to 9 (115,200 down to 18,000 baud). Value 5 (72,000 baud, the default) gives a 36 kHz carrier, a little under the usual 38 kHz, so expect reduced range. Marks are sent as `0x55` and spaces as `0xFF`. Timing resolution is one byte time, about 130 µs, which is fine for NEC and Sony.
- **Recording** can only see what the transceiver and UART hand over. The transceiver has no 38 kHz demodulating filter, so a remote's bursts come through as bytes at whatever bit rate you chose. Replaying them at the same rate often approximates the original, but it is not guaranteed to work. Capturing and replaying 3DS-to-3DS or other IrDA traffic is the most reliable use.
- The LED is weak and short-range. Hold the 3DS within about 1 m of the target.

## Things to verify on a real console

1. **Bit rate.** Verified against 3dbrew: valid values are 3 to 9 (baud = 1,152,000 / divisor). Anything else fails with error `E0E10FED`. Value 5 is the best fit for TV remotes; try 4 (48 kHz carrier) or 6 (24 kHz) only for experiments.
2. **Seeing the LED.** Most phone cameras show the IR LED as a purple or white glow. Use Carrier test to confirm it transmits.
3. **Recording mode.** Recording uses the IR module's variable-length receive: it streams bytes into a ring buffer, and the app polls the byte counter every millisecond. Bytes that arrive close together become one chunk, and a pause of more than 3 ms starts a new one. The app restarts the receive when the module signals an idle timeout or a transfer error, so recording keeps going.
4. **Stopping a recording.** B cancels the receive through `WaitRecvTransfer`. If that ever fails the app says "recv is stuck" and you have to restart it to record again.

## Build

Needs devkitPro with devkitARM and libctru:

```
export DEVKITPRO=/opt/devkitpro
export DEVKITARM=$DEVKITPRO/devkitARM
make
```

This produces `irbeam.3dsx`. Copy it to `sdmc:/3ds/` and launch it from the Homebrew Launcher.

### CIA

`make cia` produces `irbeam.cia` (needs `makerom` and `bannertool` on your PATH). `cia/app.rsf` lists the services the app may use, including `ir:USER`; without it the app would fail to start as an installed title. The title ID `0xFF3F9` is arbitrary, so change it if it clashes. Install the CIA with FBI.

With no local toolchain, push this folder to GitHub. `.github/workflows/build.yml` builds it in the official devkitPro container and builds `makerom` and `bannertool` from source, and uploads both the `.3dsx` and the `.cia` as build artifacts.

## Learned remote format (`.irl`)

One line of text: `IRL1 <count> <mark_us> <space_us> <mark_us> ...`, alternating burst and gap lengths in microseconds, starting and ending with a burst.

## Saved code format (`.irk`)

One line of text, so you can also write them by hand: `IRK1 NEC 7 2`, `IRK1 SIRC 1 21` or `IRK1 SAMSUNG 7 2` (protocol, address, command in decimal). Ready-made Samsung TV beams are in `beams/samsung/`.

## Folders and touch

Folders are one level deep inside `sdmc:/3ds/irbeam/`, one per remote (for example `Living room TV`). The folder you are browsing in Saved beams is where new recordings, learned remotes and codes get saved. The top screen shows "Saving to". To save into a folder, open it in Saved beams, then press Select (the [Menu] button) to go back to the main menu without leaving the folder. B goes up one level, and from the main folder back to the menu. Delete works on empty folders only.

The bottom screen is tappable: menu items and list rows respond to a tap, and each screen has on-screen buttons. In Carrier test, hold the HOLD TO SEND button. The physical buttons still work everywhere.

## Capture file format (`.irc`)

`"IRC1"`, `u8 rate`, `u8 flag`, `u16 count`, then `count` records of `u32 idle_gap_us`, `u16 length`, `length` bytes. All values are little-endian.

## Controls

Up/Down/Left/Right and A/B navigate. L/R change values by larger steps. START quits.

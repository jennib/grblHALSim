# grblHAL Simulator Desktop

Connect ncSender or another compatible sender to a virtual three-axis controller over raw TCP. The desktop app and its grblHAL protocol implementation use Python's standard library. The standalone Windows build includes Python and Tk.

## Connect to ncSender

1. Open `dist/python-controller/grblHAL-Simulator.exe`, or run `Launch-grblHAL.cmd` from source. On macOS or Linux, use `python3 app.py` with Tkinter installed.
2. The simulator starts automatically on the saved port. The default is `23` on Windows or `2323` on macOS and Linux. To change ports, click **Stop**, edit **Port**, and click **Start**.
3. In ncSender, select **Ethernet** and use `127.0.0.1` and the displayed port. For a sender on another machine, use the simulator PC's LAN IPv4 address. The listener accepts one sender at a time.
4. Use ncSender's **Firmware** settings to set axis travel (`$130`–`$132`), homing, and limits. The initial profile is 810 × 855 × 120 mm with Z homing first and then X and Y. Use **Home** after changing travel or homing direction.

The controller saves firmware settings and G54–G59.3 offsets in `.simulator/<port>/controller.json` when run from source, or `%LOCALAPPDATA%\grblHAL Simulator\<port>\controller.json` in the Windows build. Each port has its own profile. Use `ncsender-xyz-simulator-settings.txt` for the baseline values if you want to reapply that profile.

The DRO shows machine coordinates and coordinates in the active work offset, in millimeters. The X, Y, and Z limit indicators light up when their switches are triggered, including during homing. The **Activity** pane shows sender commands, alarms, and local input changes.

The **Playback speed** slider in the top toolbar defaults to `1×` for real-time motion. Drag it up to `12×` for a faster preview. Straight-line moves use the configured axis rates and acceleration, with an acceleration and braking ramp for each move. The sender's feed readout stays in machine units regardless of playback speed.

## Simulate a limit

Enable `$21=1`, move or jog, and click **X limit**, **Y limit**, or **Z limit**. The sender receives the active pin and hard-limit alarm. Release the switch and home again to recover machine position. To test a soft-limit alarm, enable `$20=1`, home, then request a regular move outside the configured travel. The desktop simulator also stops simulated travel past the machine envelope and sends `ALARM:1` when neither firmware limit catches it. **Feed hold** and **Cycle start** pause and resume movement. **E-stop** triggers a separate alarm.

The simulator accepts the four-axis masks used by ncSender profiles, including `$5=15` and `$23=11`. Firmware readback preserves the full masks. Virtual motion and homing use the X, Y, and Z bits. `$5` and `$6` store the requested wiring polarity. The virtual inputs model switches wired to match those settings, so changing polarity leaves released switches and probes released.

## Probe an XYZ corner

1. Home and jog to a point well inside the virtual travel with room on all sides. For the default profile, `G53 G0 X60 Y60 Z-35` positions the tool for this test.
2. Select the same corner in the simulator and in ncSender. In ncSender, choose **Standard Block → XYZ**. Match the XY wall thickness, Z thickness, and tool diameter in both apps. The simulator defaults to 10 mm, 15 mm, and 6.35 mm.
3. Choose the plate reference and click **Place plate**. **Under tool** places the top 5 mm below the tool tip. **Spoilboard** sets the plate base at **Board Z (machine)** plus **Above board**. Leave **Above board** at `0` for direct contact or enter the stock thickness to place it on top of stock. `Auto` uses the lower end of machine Z travel for the board. Both references align the selected corner with the tool's current XY position. The panel shows the plate's top in machine Z.
4. Jog the tool above the plate within the probe's search range, then start the XYZ cycle in ncSender. Each probe move stops at the corresponding face, and ncSender sets the work offsets using the measured contacts. The example with **Under tool** puts work zero at machine coordinates X60 Y60 Z−55.

Toggle **Probe** for ncSender's probe connection test, then release it before running a cycle. Use **Remove** to test a missed contact.

In ncSender’s two-touch Z cycle, `G0 Z4` lifts 4 mm, `G4 P0.1` waits 0.1 seconds, and the second touch at `F75` takes about 3.2 seconds to travel back 4 mm at `1×` playback. If a probe move reports `ALARM:5`, check that the plate lies within the programmed search distance. Jog commands limited to the current position by `$40` are acknowledged without moving the machine.

## 3D machine view

Click **3D View** to open the live machine view. Scroll to zoom in the normal window. **Reset** fits the machine to the window. Shrinking the window shortens the legend and hides the coordinate readout to leave more space for the machine. The view follows the tool tip in machine coordinates and shows the active work zero, the placed touch plate, and up to 32 successful probe contacts in order. Placing a new plate or resetting the controller clears the contact markers. Use **Always on top** in the main window or **On top** in the 3D view to pin either window independently. **On top** is enabled by default in the 3D view. On Windows, **3D View** opens in **Float** mode, which pins the machine in a compact, borderless view with a transparent background. Hover over the machine for two seconds to show the color legend. Right-drag or Shift-drag the machine to move the window. Shift-right-drag to resize it. Right-click the machine for **Exit Float**, **Reset view**, or **Close 3D view**. On macOS, enable **Float** from the 3D View toolbar. The native title bar stays visible for moving, resizing, and closing the window. Secondary-drag the machine to move the window. Secondary-click or Control-click opens the Float menu.

## Controller compatibility

The simulator supports linear motion, circular and helical interpolation in all three planes, G5 and G5.1 splines in the XY plane, inverse-time feed, feed per revolution, G38.2–G38.5 probing, and the nine work coordinate systems. G33 and G33.1 model spindle-synchronized travel and tapping with a virtual spindle. G28.1 and G30.1 save machine positions for G28 and G30. G51 scales the programmed axes and G50 cancels scaling. `$C` checks G-code without moving the machine or saving offsets and reference points.

The motion queue acknowledges regular moves on acceptance. Its look-ahead uses `$11` to calculate junction speeds between eligible queued moves. `G4 P0` waits for queued motion to finish. Numbered blocks report the executing line in `Ln:` when enabled by `$10`. The simulator models G73, G81–G83, G85, G86, and G89 canned cycles with G98 and G99 retract modes.

Set `$481` to 100–1000 ms for automatic status reports on controller reset or sender connection, or to `0` to disable them. Real-time `0x8C` toggles configured reporting and `0x87` requests a full status report. `$10` also supports reporting parser changes, alarm and probe substates, and distance to go.

`$60` controls whether program end (`M2` or `M30`) resets the feed, rapid, and spindle overrides or selects G54. Its two bits configure those actions independently.

`$N0` and `$N1` store startup blocks that run after an unlocked reset or successful full homing. G92 offsets persist by default and can be suspended or restored with G92.2 and G92.3. Set `$384=1` for volatile G92 offsets.

G-code expressions support named and numbered parameters, bracketed arithmetic, comparisons, and common math functions. Use `$#=<name or number>` to inspect a parameter. Put `P<number>.macro` files in the `macros` directory next to that port's `controller.json`. Call them with G65 or M98, or use G66 and G67 to enable and cancel a modal macro. The simulator supports nested calls, repeat counts, O-word conditionals and loops, and M70–M73 modal state operations.

The real-time protocol supports optional stop, single-block operation, coolant toggles, stop, and soft emergency stop. Click **Safety door** to simulate a latched door switch, or send `0x84` for a software door hold. Close the switch and send cycle start to resume. Enable parking with `$41` and configure the homed parking axis, pull-out, target, and rates with `$42` and `$56`–`$59`. `$392` and `$393` control accessory restart delays. With `$39=0`, printable real-time characters are preserved in parenthesized comments and system command text. `$43` controls the number of homing locate passes.

Homing supports six phase masks (`$44`–`$49`). Each axis in a phase stops at its own switch while the remaining axes continue. Enable per-axis homing rates with bit 9 of `$22` and set `$180`–`$182` for locate rates and `$190`–`$192` for seek rates. The first axis in a group supplies the rate for that group. An asserted switch after pull-off produces `ALARM:8`, and a missing contact produces `ALARM:9`. A test harness can suppress automatic homing contact with `set_homing_switch_available`.

The 32-entry virtual tool table supports G10 L1, L10, and L11, plus G43, G43.1, G43.2, and G49 compensation. M61 Qn sets the current tool directly. Manual `Tn M6` retracts the homed Z axis and enters the `Tool` state. The sender acknowledges with `0xA3` and sends cycle start when ready. `$341=2` uses G59.3 as the toolsetter approach position and waits for `$TPW`. `$341=3` performs the toolsetter probe automatically after cycle start. Use the virtual touch plate for contact. A `tc.macro` in the same `macros` directory can implement an automatic tool-change sequence with virtual I/O. `$341=4` ignores M6.

M62–M68 expose four virtual ports per input and output type. Immediate writes take effect when parsed. Synchronized writes take effect when the next programmed move starts. Tests and integrations can set inputs with `VirtualController.set_auxiliary_input`. M66 results appear in `#5399` and the status report.

The default profile is a three-axis mill. Set `$32=2` for lathe mode with G7/G8 diameter and radius programming, G96/G97 spindle modes, and G76 multi-pass threading. G96 models the changing spindle RPM at the current radius and supports a maximum RPM in the D word. G76 models progressive cuts, spring passes, and entry and exit tapers in G18.

Set `$32=1` for virtual laser mode. `M3` models constant power and `M4` scales power with the simulated cutting feed. Consecutive motion blocks can carry different `S` values through the queue. The speed value in `FS:` reports simulated laser power and drops to zero during rapids, feed holds, and safety-door holds. Desktop playback speed affects how fast the simulation runs, while the simulated feed and laser power use machine units.

The simulator uses continuous time. Remaining compatibility work includes firmware step and encoder timing, rotary axes, and hardware or plugin interfaces beyond the virtual profiles.

## Build and test

The [Build packages workflow](.github/workflows/packages.yml) builds a Windows x64
EXE, separate Apple Silicon and Intel DMGs, and a Debian package for any architecture
with Python 3.11 or newer and Tkinter. Download the packages from the workflow run's
artifacts. The DMGs are built without Developer ID signing or notarization.

Build the Debian package locally with `python3 packaging/build-deb.py`.

```powershell
py -3.14 -m unittest discover -s tests
py -3.14 -m pip install PyInstaller==6.22.3
py -3.14 -m PyInstaller --noconfirm --distpath dist/python-controller --workpath build/python-controller grblHAL-Simulator.spec
```

The app is distributed under GPL v3 or later. See `LICENSE`. The Windows EXE includes dependency notices under **Licenses**.

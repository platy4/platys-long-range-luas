<p align="center"><img src="img/header.gif" alt="Platy's Long Range LUAs: telemetry screens for long range FPV. preflt, QFlght and recovr running side by side"></p>

**Use one, or all three.** Each script works on its own, but they're made to run together, well within the radio's Lua CPU and memory limits.

**All you need:** an ExpressLRS (CRSF) link, telemetry on in Betaflight or INAV (it is by default), and an EdgeTX radio with a 128x64 screen ([compatibility](#compatibility)).

## The idea

- **Only what matters.** Each screen shows what you need at that moment of the flight. No menus, no pages, no bloat.
- **Raw values, no verdicts.** Values are shown as the flight controller sends them. The scripts never guess a cell count or say "ready". You decide.
- **One flag, everywhere.** The top left corner tells you if telemetry is arriving: `LQ 96` in plain text means it is; `LOST 2m05s`, `NO DATA` or `SAVED 14:32` inverted means it isn't. The last packet always stays on screen.
- **Light enough to forget.** Measured and optimised to run in the background all the time, so recovr's QR code is there the day you need it, even after the radio was switched off. Lua runs below the mixer in EdgeTX, so the scripts can never delay your sticks.

## Preflt: before take-off

Before any long-range flight, check your radio link, batteries and GPS status on one screen.

![preflt](img/annot_preflt.png)

![preflt: no data, GPS locking, lost](img/preflt.gif)

## QFlght and WFlght: in the air

Mostly a rescue screen. If you lose video, you can still watch how RTH is doing, or fly home IFR from it.

![QFlght](img/annot_flight.png)

![QFlght: no data, turning home, lost](img/flight.gif)

**Quad or wing.** The two differ only in where the ground's edge sits: about 30° nose down for a quad's cruise (QFlght), level for a wing (WFlght). Two scripts rather than a setting keeps each as light as possible, and you pick per model.

![QFlght vs WFlght](img/horizon.png)

**How fast the horizon moves.** The screens read telemetry every 0.2 s, so 5 fps is the ceiling; the real limit is the ELRS telemetry ratio.
- On **Std**, a new attitude gets through only every 5 to 8 s.
- For a live horizon: 500 Hz at 1:8, 250 Hz at 1:4 or 150 Hz at 1:2 (4 to 5 fps). The cost is stick updates: at 1:4, one packet in four is telemetry.

![QFlght and WFlght refresh per ELRS packet rate and telemetry ratio](img/fps.png)

<sub>INAV sends baro altitude too (about 15 % slower); without GPS it's about 30 % faster.</sub>

## Recovr: when there's no hope left

Everything you need for the recovery hike: distance and direction from take-off, altitude relative to take-off, and a QR code of the last GPS fix that opens Google Maps.

![recovr](img/annot_recovr.png)

![recovr: no data, flying out, saved after a reboot](img/recovr.gif)

Built to work when everything else has failed:
- **Lives in the background.** Open it after the crash: it has been tracking all flight, as long as it's set as one of the model's telemetry screens.
- **Survives a reboot.** The last fix is saved to the SD card. After the radio is switched off and on, it shows `SAVED` with the time of the save. When a quad links, the old position is cleared if you landed within 30 m of take-off. After a crash farther away, it stays until there is a new fix.
- **Scans in sunlight.** High error correction QR code, with the raw coordinates right beside it.

## Install

![Copy the scripts: plug the radio in by USB, pick USB Storage (SD), copy the .lua files to /SCRIPTS/TELEMETRY/](img/install_1.png)

![Discover the sensors: Model > Telemetry, aircraft powered and GPS locked, Discover new](img/install_2.png)

![Pick the script: Model > Display, set a screen to Script, pick the script; it runs in the background while the model is selected](img/install_3.png)

**Settings** are at the top of each script. The ones you may want to change, both in recovr:

| Setting | Default | What it does |
|---|---|---|
| `OLED` | `true` | `false` on radios with a classic LCD, so the QR's dark modules draw dark |
| `SAVE_FILE` | `/SCRIPTS/TELEMETRY/recovr.dat` | Where the last fix is saved. `nil` turns saving off |

## Compatibility

**ExpressLRS** (CRSF telemetry) with **Betaflight** or **INAV**. **EdgeTX** 2.9 to 2.11 tested (Lua 5.2 and 5.3); 2.12 should behave like 2.11, the 3.0 release candidate is untested. A missing sensor leaves its field blank; the rest of the screen keeps working.

Every EdgeTX radio with the 128x64 screen layout should show the scripts pixel for pixel, OLED or LCD (set `OLED = false` in recovr on an LCD).

| Brand | Confirmed working (same chip as the T20 V2) | Should work, untested (older chip, EdgeTX 2.11 max) |
|---|---|---|
| Jumper | T20, T20 V2, T-Pro V2, T-Pro S, T14, T12 MAX, Bumblebee | T12, T-Lite, T-Pro (first version) |
| RadioMaster | Boxer, Zorro, Pocket, TX12 MKII, GX12, MT12 | TX12 (first version), T8 |
| FrSky | QX7 Access (X7 Access) | QX7, X9 Lite, X9 Lite S, X-Lite, X-Lite S |
| iFlight | Commando 8 | |
| HelloRadioSky | V14, V14 LCD | |
| BETAFPV | NexRadio 14 (EdgeTX 3.0, untested) | LiteRadio 3 Pro |

**Not supported:** TBS Tango 2 and Mambo (no EdgeTX build); FrSky X9D, X9D Plus and X9E (212x64 screen).

## Inspirations and optimisations

The scripts grew out of [INAV LuaTelemetry](https://github.com/iNavFlight/LuaTelemetry) (QFlght) and [alufers' EdgeTX GPS QR code](https://github.com/alufers/edgetx-gps-qrcode) (recovr). Both inspired the idea and the code; credit goes to their authors.

Both scripts of each pair ran the same 15-minute flight under real Lua 5.2. CPU is Lua instructions per 50 ms cycle, memory the peak Lua heap; bars to scale.

### QFlght vs INAV LuaTelemetry 1.7.5, Pilot (glass cockpit) view

![QFlght vs INAV Pilot](img/flight_vs_inav.png)

Not a fair fight: the glass cockpit is a small part of INAV LuaTelemetry, which has several views, a menu, settings, alerts, voice callouts and support for many radios. It still shows how much lighter the bare minimum I use in the air can be.

### recovr vs GPS QR 1.0.0

![recovr vs GPS QR](img/recovr_vs_gpsqr.png)

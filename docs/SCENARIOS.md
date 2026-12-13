# Scripted flights, sensor errors and faults

`scenarios/` is a small Python tool (3.11 or newer, `pip install pyserial` for a flight controller) that sits between
the plugin and INAV. The plugin connects to it as it would to a SITL; the tool connects to INAV, which can be a SITL it
starts, a SITL already running, or a flight controller on USB:

```
cd scenarios
python -m inavsim xplane --profile t28 --sitl <inav_SITL> --sitl-port 5770 --plan takeoff_rth
```

The tool listens on 5760, the plugin's UART1, and connects the plugin itself with the X-Plane command
`inav_hitl/connect_sitl_uart1` (`--no-connect`: Plugins > INAV HITL/SITL > Link > Connect to SITL > UART1 by hand); the
SITL it starts gets another port. With a flight controller: `--port COM3` instead of `--sitl`.

On the way the tool:

- gives the plugin's frames the **sensor error models** and the **faults** below, and the sticks of a **scripted
  flight** (`--plan`), as INAV's SIM receiver; everything else the plugin and INAV say to each other (OSD, servos,
  settings) passes through untouched;
- while X-Plane stalls (no frame from the plugin for 0.1 s), sends INAV the last one standing still: in HITL INAV
  keeps the last rates it was sent and would integrate them all the while;
- with a plan, resets X-Plane's flight, takes it out of pause, releases the brakes and turns X-Plane's stick
  augmentation off, waits until INAV's attitude agrees with X-Plane's (3 deg in roll and pitch, 5 in heading when
  INAV has a compass: armed on a heading still off, a multirotor flies a growing spiral in position hold), then
  cycles the arm switch until INAV arms and says what blocks it meanwhile;
- with `--site M`, puts safehome 1 and its landing approach M metres ahead of the aircraft, landing the way it faces,
  and puts the board's own back at the end;
- with a plan or `--stop-on-crash`, stops on a crash (X-Plane's `has_crashed`); disarms INAV and leaves HITL cleanly
  at the end, puts back what it changed in X-Plane (stick augmentation, parking brake), and writes a CSV log of
  every frame with `--log`;
- with a plan, ends the run when INAV has not armed in 60 s, naming what blocks it.

The plugin has sensor models of its own (`inavhitl.ini`: `sensor_noise`, `mag_current`, `baro_dynamic`): use either
those or the tool's, not both, or the errors add up.

## INAV versions

The plugin sends format 3 to INAV 9.1 and later and format 2 to older ones; the tool reads INAV's version and passes
the frames on in the format INAV reads. From 9.1 the sticks of a plan, the rangefinder, the current sensor and the
failsafe flag travel in the frame. INAV 8.0 and 9.0 read format 2: the sticks go over MSP_SET_RAW_RC (the tool sets
`receiver_type = MSP` for a plan), the radio lost is the sticks held back, and there is no rangefinder or current
sensor from the simulator. INAV 8's SITL takes no other TCP port than 5760: give the plugin another one
(`--plugin-port 5761`, its UART2).

On a flight controller without INAV's HITL serial changes (#12323-#12325), which answers one MSP command per serial
run, the frames reach INAV 40-95 times a second (measured on a TBS Lucid H7 Wing with 9.0.1 and 10.0): enough for the
T-28.

## Starting a SITL

`--sitl EXE` starts INAV's SITL with its own TCP port (`--sitl-port`) and eeprom (`--sitl-dir`), loads the profile's
configuration and `--config` files through the CLI, and stops it at the end. The Windows build of INAV's SITL runs its
main loop at about 64 Hz (Windows' 15.6 ms timer); the Linux build in WSL runs at full rate: `--sitl-wsl <distro>` with
the Linux `inav_SITL`.

A SITL has no GPS driver or OSD of its own: to a SITL it starts the tool adds `configs/sitl.txt` (`gps_provider =
FAKE`, the SITL's driver that takes the simulated GPS) to its configuration, and with `--osd` (on in the T-28 profile)
`configs/osd_sitl.txt`, an MSP DisplayPort on UART3 on the PAL grid, so INAV has an OSD screen to send and the plugin
draws it.

## A flight controller

In HITL INAV takes every sensor from the plugin, but it does not recalibrate: it skips the gyro, baro, accelerometer and
compass updates, so a boot calibration still running when HITL starts never ends (`SENSORS_CALIBRATING` for good). The
tool lets the board finish them first, at most until it has been up for 15 s (what is left then, like the gravity of a
board that is not level, finishes on the plugin's data). The board's GPS feature has to survive its boot: INAV drops it when the GPS provider has no
serial port with the GPS function, or is one the build lacks (`FAKE` exists only in the SITL), and then ignores the
plugin's GPS too (no fix, `NAVIGATION_UNSAFE`). A port with the GPS function (no GPS needs to be connected) or
`gps_provider = MSP` will do; with a plan, the tool says so when it sees the feature off.

## The T-28 profile

`profiles/xplane/t28` sets up a SITL (or a board) completely for the scripted flights:

- [INSTALL.md](INSTALL.md)'s settings with the whole mixer: INAV reads the servo rules only up to the first empty one,
  so INSTALL.md's gear, flap and flap-compensation rules alone (written for a board that has its surface rules
  already) would leave INAV with no servo mixer, and the plugin with all-zero outputs;
- the modes the plans use (it replaces INSTALL.md's AUX table: put that back to fly with the plugin's radio), and
  channel 7 as INSTALL.md has it (1000 gear up, 1500 gear down with half flaps): up for the climb, down for the RTH and
  its landing;
- the gains and rates the T-28 flies with on the HITL bench, but INAV's default yaw gains (the real T-28's skidded
  the model in nav turns), a bank ceiling of 40 degrees (`max_angle_inclination_rll`: a nav turn banks up to it, not
  to `nav_fw_bank_angle`), a cruise throttle of 1350 (at INAV's 1400 the T-28 cruises at 34 m/s; at 1250 it circled
  the approach at 9 m/s and stalled in a turn), and X-Plane's height over the ground as the rangefinder
  (`--rangefinder`; the plugin's frames carry none, and INSTALL.md's fake rangefinder would otherwise report a
  hardware failure and block arming).

Flown with INAV 10's SITL (Linux, in WSL) and `--sensor-noise`: `takeoff_rth` (take-off, RTH at 50 m, the approach
circled at 8 m and 11.5 m/s, INAV's landing, disarmed on the ground) touches down 7-12 m past the landing point and
2-3 m to the side of it, at 9.5 m/s and 1 m/s of sink; the same with `--fault gps_lost@15+15` (no fix for 15 s in the
climb, then home) touches down 9 m past it. The first turn of the approach banks to 45 degrees and loses 2.5 m of
its 8: `--site 0,0,15` would leave more room, with a final twice as steep (not flown yet).

## Scripted flights (`--plan`)

`python -m inavsim plans` lists them with their numbers (`--plan-param KEY=VALUE`): runway take-off then RTH,
failsafe, a circuit or a straight cruise; the multirotor ones are for other aircraft. Channels: 1-4 AETR, 5 ARM,
6 flight mode (low ANGLE, middle NAV POSHOLD, high MANUAL), 7 gear, 8 NAV RTH. A flight ends with its plan, when INAV
disarms after landing, at `--duration`, on a crash or with Ctrl-C.

## Sensor models

| Option | Effect |
|---|---|
| `--sensor-noise` | gyro, accelerometer, barometer and compass noise measured on the real T-28, growing with the throttle |
| `--mag-current` | the compass moved by the motor current, as measured on the T-28 |
| `--mag-rotate DEG` | the compass turned about its z axis (a crooked mount) |
| `--baro-error K` | the barometer K m low per (m/s)^2 of airspeed (the T-28: 0.027) |
| `--baro-ground E,H` | the barometer E m low on the ground, 0 at H m |
| `--baro-noise SIGMA[,TAU]` | correlated barometer noise |
| `--gps-delay S` | the GPS S seconds late |
| `--no-pitot` | the airspeed flag cleared: INAV flies on its virtual pitot |
| `--rangefinder` | X-Plane's height over the ground as a rangefinder, up to 10 m (on by itself when INAV has a rangefinder: without readings it reports a hardware failure and refuses to arm) |
| `--range-offset CM` | the rangefinder reads CM more (one mounted high: what it reads on the ground) |
| `--range-min CM` | under CM the rangefinder sees nothing (a sensor too close to the ground) |
| `--range-noise CM` | rangefinder noise, standard deviation |
| `--no-use-imu` | the plugin's own choice (`attitude_use_sensors` in `inavhitl.ini`) instead of INAV estimating its attitude from the simulated gyro, accelerometer and compass as on a real board (the default) |

## Faults

`--fault NAME@WHEN[+S]`, repeatable or comma separated: at WHEN seconds after arming, or `state:N` when INAV's debug
value 0 is N (with `debug_mode = AUTOLAND`, a landing state); `+S` ends it after S seconds. `python -m inavsim faults`
lists them: `gps_lost`, `gps_frozen`, `gps_jump`, `gps_drift`, `gps_altitude`, `pitot_failure`, `pitot_stuck`,
`mag_zero`, `baro_stuck`, `rangefinder_failure`, `failsafe`.

## Tests

`python -m unittest discover tests` in `scenarios/`.

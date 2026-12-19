# GPS / NZ MSL time comparison

A Python terminal program that compares the time from a USB u-blox 7 GPS receiver
with the New Zealand Measurement Standards Laboratory (MSL) time server, and
combines the two into one weighted time.

## Features

- Syncs with `msltime.measurement.govt.nz` every 5 minutes
- Shows whether the GPS is searching, has valid time, or has a full position fix
- Lists each satellite by name, with signal strength and sky position
- Weights each source by its estimated uncertainty, or by weights you choose
- Falls back to one source if the other is unavailable
- Logs each comparison to CSV

It never changes the computer's clock.

## Install

Requires Python 3 and a u-blox USB GPS. Without the GPS it shows MSL time only.

```
git clone https://github.com/FRYED69/gps_msl_time.git
cd gps_msl_time
```

**Windows**

```
python -m pip install -r requirements.txt
python gps_msl_time.py
```

**Ubuntu**

```
sudo apt install python3-serial
sudo usermod -aG dialout $USER
```

Restart so the USB access takes effect, then run `python3 gps_msl_time.py`.

## Options

| Option | Purpose |
|---|---|
| `--port COM4` | Choose the GPS port (found automatically by default) |
| `--server HOST` | Use a different NTP server |
| `--interval 300` | Seconds between syncs (minimum 64) |
| `--weights 70 30` | Set fixed GPS and MSL weights |
| `--calibrate` | Measure the GPS USB delay against MSL and save it |
| `--gps-delay-ms 60` | Set the GPS USB delay by hand |
| `--once` | Do one comparison, then exit |
| `--update-sats` | Refresh the satellite names, then exit |

## How it works

- **MSL:** each sync takes four NTP samples and keeps the one with the shortest
  round trip.
- **GPS:** time comes from the receiver's `NAV-TIMEUTC` message, and is used only
  once the receiver reports that UTC, including leap seconds, is valid.
- **Weights:** each source is weighted by 1 / uncertainty². If the two differ by
  more than 0.5 s, the GPS is ignored.

## Accuracy

GPS time arrives over USB with a delay. Until calibrated, the program assumes
60 ms, give or take 40 ms, so MSL normally gets most of the weight. Calibrating
reduces that uncertainty, but the GPS is then no longer an independent check on MSL.

## GPS signal

Use the receiver outside or at a window with open sky. Around 35 dB-Hz or more is
good. A first fix can take several minutes, plus up to 12.5 minutes for
leap-second data.

## Log files

- `comparison_log.csv`: offsets, weights and GPS status at each sync
- `satellite_log.csv`: satellites in view at each sync

The satellite log includes sky positions, which can hint at your rough location.
Git ignores both files.

## Status

Tested on Windows 10 with MSL and a live u-blox 7 that had no fix. GPS time
handling has so far been tested only with simulated data, and Linux is untested.

## Credits

Satellite names come from [CelesTrak](https://celestrak.org/). This project is not
affiliated with MSL, u-blox or CelesTrak.

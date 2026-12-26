# Magnetometer calibration (`magcal`)

Stratux can use the magnetometer in its AHRS board only after it has been calibrated. Every board is different, and so is every installation, so `magcal` measures them: you turn the Stratux once on each of its six sides, and it works out the magnetometer's offsets and gains (hard and soft iron). From the same turns it also measures the accelerometer's offsets.

## When to run it

- On a new installation.
- After replacing the AHRS board, even with the same type. Stratux refuses a calibration whose factory values don't match the magnetometer, which catches a different type of board and usually a different MPU9250 board. A replacement ICM20948 has no factory values, so it can't be told apart: run `magcal` again anyway.
- After running an older Stratux version. Older versions rewrite stratux.conf without the calibration.

## Before you start

- Put the Stratux in a cardboard box, or tape it to something that has flat sides, so each side can sit flat.
- Work on a wooden table, away from metal, magnets, speakers, power supplies and phones.
- Keep the fan running. A stopped fan's magnet distorts the field differently depending on where its rotor comes to rest.
- Start it with Stratux running: it takes the position for the expected field from Stratux's GPS. Without a GPS fix, give your position with `-lat` and `-lon` (west is negative); otherwise it uses the place of the last calibration.

## Running it

```
sudo /opt/stratux/bin/magcal
sudo /opt/stratux/bin/magcal -lat=45.49 -lon=-122.80   # without a GPS fix
```

`magcal` stops Stratux while it runs and starts it again at the end.

1. Leave the unit still when asked, and press Enter. This measures the gyro drift and how much the readings jitter.
2. Turn it slowly through one full circle, like a record on a turntable.
3. Tip it onto another side and do the same, until all six sides show "done". Any order and any speed are fine, and you may stop and start.

At the end it shows the offsets, the gains, how well they fit, and the inclination of the earth's field compared with the World Magnetic Model. If the result is **GOOD**, the calibration is saved in stratux.conf (`MagCal`, plus the accelerometer offsets in `AccelCal`). If it isn't, it says why, and leaves the saved calibration alone.

The readings are saved as `magcal_<date>_<time>.csv` in the current folder.

## Checking the result

The Stratux log reports the magnetometer as **good**, **doubtful** (with the reason, such as not calibrated, or a field strength or dip that doesn't match the model) or **off-line**.

## Options

| Option | What it does |
|---|---|
| `-lat`, `-lon` | Position, when there is no GPS fix |
| `-cal=<file>` | Save the calibration to this file instead of stratux.conf, for a trial run |
| `-install=<file>` | Put a calibration from such a file into stratux.conf |
| `-replay=<csv>` | Solve a saved CSV file again; saves nothing |
| `-offset` | Find new offsets from one turn, keeping the rest of the last calibration |
| `-out=<csv>` | Where to save the readings |
| `-conf=<file>` | The Stratux settings file, if it isn't `/boot/firmware/stratux.conf` |

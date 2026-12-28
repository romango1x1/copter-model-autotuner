# Repeating the comparison with AUTOTUNE

[Українською](README.uk.md)

The standard ArduPilot simulator has motors that respond instantly. Real motors do not, and this is what makes
tuning hard. The 5", 10" and 22" frames therefore need a small change in the simulator.

| Frame | Mass | Motor lag | Signal delay |
|---|---|---|---|
| `standard` | as in SITL | none | none |
| `5in` | 0.8 kg | 18 ms | 2 ms |
| `10in` | 1.8 kg | 35 ms | 4 ms |
| `22in` | 6.5 kg | 80 ms | 6 ms |

These are typical values that we chose, not measurements of particular vehicles.

## 1. Build the simulator

Linux or WSL. The measurements used ArduPilot commit `29a4b5d` (4.8.0-dev). Replace `/path/to/this/repo` with your path.

```
git clone https://github.com/ArduPilot/ardupilot ~/ardupilot
cd ~/ardupilot
git checkout 29a4b5d
git submodule update --init --recursive
git apply /path/to/this/repo/sim/motor_lag.patch
./waf configure --board sitl
./waf copter
```

If a package is missing, run `Tools/environment_install/install-prereqs-ubuntu.sh -y` from the ArduPilot folder.

## 2. Tune with this tuner

First terminal, from this folder:

```
./run.sh 10in
```

Second terminal, from the main folder of this repository:

```
python3 autotune.py --connect tcp:127.0.0.1:5760 --setup
python3 autotune.py --connect tcp:127.0.0.1:5760 --demo --condition unloaded
```

The found gains are saved to `pid_table.json`.

## 3. Run AUTOTUNE and compare

Stop the simulator with Ctrl+C and start it again five times faster: `./run.sh 10in 5`. Then:

```
python3 autotune.py --connect tcp:127.0.0.1:5760 --benchmark --run-autotune --repeats 4
```

At the end the program prints the score of the defaults, this tuner and AUTOTUNE for each axis.

Before another frame or another repeat, delete the `run_*` folder of the frame and `pid_table.json`.
Results differ a little from run to run, so we made three pairs on every frame.

## What the files are

- `motor_lag.patch`: adds motor lag and signal delay to `SIM_Motor`. Without the `RIG_TAU` variable the simulator works as usual.
- `*.json`: mass, size, inertia and propellers of a frame, in the standard SITL format.
- `*.parm`: initial parameters of a frame. The tuners start from them.
- `noise.parm`: gyro noise and 3 m/s wind with gusts, the same as in our measurements.
- `run.sh`: starts the simulator with a frame.

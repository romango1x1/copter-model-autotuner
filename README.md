# PID autotuner for ArduCopter

[Українською](README.ua.md) · [Documentation (PDF)](docs/documentation.en.pdf)

The vehicle flies a short maneuver, the computer builds a model of it and finds the best gains on that model.
Roll, pitch and yaw are tuned together in about 2 minutes.

> [!WARNING]
> **Tested in a simulator only (ArduPilot SITL). It has never flown on a real vehicle.**
> Do not copy gains found in the simulator to a real vehicle.

## Results against AUTOTUNE

Four simulated frames, three tunings with each tuner on every frame, 3 m/s wind with gusts.
The score combines the error on a step, resistance to pushes and motor jitter. Defaults = 1, lower is better.

| Frame | Roll: this / AUTOTUNE | Pitch: this / AUTOTUNE | Yaw: this / AUTOTUNE | Time: this / AUTOTUNE |
|---|---|---|---|---|
| Standard SITL | 0.709 / 0.700 | 0.704 / 0.690 | **0.629** / 0.987 | **132** / 721 s |
| 5" | 0.736 / 0.747 | **0.737** / 0.755 | **0.619** / 0.685 | **112** / 369 s |
| 10" | **0.753** / 0.820 | **0.749** / 0.815 | **0.603** / 0.646 | **130** / 494 s |
| 22" | **0.697** / 0.893 | **0.695** / 0.894 | **0.646** / 0.819 | **138** / 967 s |

Bold: better in all three pairs. Of 36 comparisons, 28 are wins, 6 ties and 2 losses.

![Score on each frame and axis](docs/img/score_en.png)

**About these numbers.** The score is close to what this tuner optimises, which gives it an advantage.
The tuner was improved and tested on the same four frames. The 5", 10" and 22" frames need a simulator patched
with slow motors: the patch, the frames and the steps to repeat the comparison are in [sim/](sim/README.md).

## Quick start in the simulator

You need Python 3 and an ArduCopter simulator, for example from Mission Planner (Simulation -> Multirotor).

```
pip3 install -r requirements.txt
python3 autotune.py --setup
python3 autotune.py --demo
```

On Ubuntu 24.04 add `--break-system-packages` to `pip3` or use a virtual environment.

- `--setup` finds the vehicle, asks before changing anything, uploads the Lua script and checks readiness.
  After the first run, press Connect in Mission Planner again.
- `--demo` takes off, tunes, tests the new gains, lands and restores the original ones. It takes about 4 minutes.

## Commands

| Command | What it does |
|---|---|
| `--setup` | Prepare the vehicle: parameters, `xtune.lua`, script start, check |
| `--check` | Show what is ready and what is not |
| `--demo` | Show the whole tuning in the simulator, no transmitter needed |
| `--assist` | Tune from a transmitter switch |
| `--restore` | Bring back the gains from before tuning |
| `--benchmark --run-autotune` | Compare the defaults, this tuner and AUTOTUNE in the simulator |
| `--from-log FILE.bin` | Suggest one small step from a System ID log, without connecting |

The payload mode (`pid_guard.lua`), the Raspberry Pi setup and all options are described in the
[documentation](docs/documentation.en.pdf).

## How it works

1. **Maneuver.** The vehicle hovers and swings on all three axes for 18.5 s. The autopilot records it.
2. **Model.** The computer finds the motor lag and the strength of the vehicle that reproduce this record.
3. **Search.** Hundreds of gain sets are tried on the model with a limit on the stability margin.
4. **Check.** The best set flies the same maneuver. It is kept only if it is really better.
5. Steps 2-4 are repeated up to three times, and up to four for yaw.

In `--assist` mode the computer never controls the vehicle: only `xtune.lua` on the autopilot does.
Moving the sticks pauses the tuning and putting the switch down stops it; the old gains come back at once.
New gains are saved only if you land and disarm with the switch up.

## Requirements

- ArduCopter with Lua support. Tested in SITL with 4.6.3, 4.7.3 and 4.8.0-dev.
- Python 3 with the packages from `requirements.txt`.
- For `--assist`: a computer connected during tuning.

## Files

| File | Purpose |
|---|---|
| `autotune.py` | Main program |
| `xtune.lua` | Runs on the autopilot, flies the maneuvers and protects the vehicle |
| `pid_guard.lua` | Runs on the autopilot, switches gains after a payload drop |
| `xtune.service` | Autostart on a Raspberry Pi |
| `test_autotune.py` | Checks without flying: `pip3 install lupa`, then `python3 test_autotune.py` |
| `sim/` | Simulator patch, frames and steps to repeat the comparison with AUTOTUNE |
| `docs/` | Documentation in English and Ukrainian |

## License

GPL-3.0, see [LICENSE](LICENSE). The model reproduces controller algorithms of
[ArduPilot](https://github.com/ArduPilot/ardupilot), which is distributed under the same license.
This project is not affiliated with ArduPilot.

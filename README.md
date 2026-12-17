# I2C IMU Driver (MPU-6050, Linux i2c-dev)

A userspace C++20 driver that polls an MPU-6050 (GY-521) 6-axis IMU over I2C
using the Linux `i2c-dev` interface — register-level programming, no
higher-level sensor library. Built for an applied "C++ for Military Tech"
course, shared publicly with the course's permission.

## What it does

- Verifies the sensor via its `WHO_AM_I` register before doing anything else
- Writes `PWR_MGMT_1` / `GYRO_CONFIG` / `ACCEL_CONFIG` / `SMPLRT_DIV` /
  `CONFIG` at startup to wake and configure the sensor
- Performs two-phase register reads (write register address, then read),
  assembling 16-bit signed values from the datasheet's high/low byte pairs
- Converts raw counts to physical units (g, °/s, °C — plus m/s² alongside g)
  and prints continuous, human-readable output with light moving-average
  smoothing
- Handles Ctrl+C cleanly and distinguishes real error conditions (`EACCES`,
  `ENOENT`, a failed `WHO_AM_I` check, a failed register write) with
  specific exit codes instead of one generic failure

## Usage

```bash
./i2c_checker <i2c-device> <hex-address>
# e.g.
./i2c_checker /dev/i2c-1 0x68
```

## Two ways to run it

**Against the provided simulator** (`sim/libi2csim.so`, emulates an
MPU-6050 at `0x68`) — no hardware required:

```bash
LD_PRELOAD=./sim/libi2csim.so ./i2c_checker /dev/i2c-1 0x68
```

**Against real hardware** — an MPU-6050 breakout wired to a Raspberry Pi's
I2C1 bus (VCC/GND/SCL/SDA) — run the exact same binary without
`LD_PRELOAD`:

```bash
./i2c_checker /dev/i2c-1 0x68
```

The same code and binary run unmodified in both cases; only the
`LD_PRELOAD` shim differs. This was verified end-to-end: gyroscope readings
changed coherently while physically rotating the board.

## Build

```bash
cmake -S . -B build
cmake --build build
```

## License

MIT - see [LICENSE](LICENSE). `sim/libi2csim.so` is the course-provided
simulator library, included so the driver can be exercised without real
hardware; it is not my own work.

## Note on commit history

This repository was migrated from a private repository. The commit dates
approximate the period of the actual work on the project (June-September 2026,
as part of the "C++ for Military Tech" course) and are not exact timestamps.

# Build K1 BLE Controller

## Requirements

- Git
- Python environment required by the selected ESP-IDF version
- CMake and Ninja
- ESP-IDF toolchain for the K1 BLE controller target
- K1 board configuration maintained in the private BSP when not yet publicly released

The exact ESP-IDF version and toolchain must be pinned before the first public Developer Preview.

## Build

```bash
idf.py build
```

## Flash

```bash
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with the local serial port. The final public build document must list the supported target, flash size, serial port parameters and recovery procedure.

## Current status

The repository has not yet been validated in the final target toolchain. Do not treat this repository as a production build until the release checklist and test record are committed.

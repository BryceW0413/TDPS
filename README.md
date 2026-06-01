# TDPS Car Firmware

This repository contains the organized TDPS car firmware projects.

## Versions

- `version1/`: previous organized PlatformIO project.
- `version2/`: current organized PlatformIO project used by the car.

Each version can be opened directly in VS Code with PlatformIO.

## Version 2 Build

```bash
cd version2
pio run -e car_main
pio run -e car_main -t upload
```

Datasheets, generated build folders, document files, and binary archives are intentionally ignored.


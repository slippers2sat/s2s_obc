# S2S Onboard Computer

NuttX RTOS firmware and custom applications for the S2S satellite onboard computer (OBC). This repository contains board support configurations, mission applications, communication software, sensor interfaces, and flash-storage management for the Cubus satellite platform.

## Overview

The S2S OBC repository provides the software stack used to operate the satellite onboard computer. It combines Apache NuttX RTOS with project-specific board definitions and custom applications for mission control, subsystem communication, telemetry, sensors, GPIO control, and nonvolatile storage.

The project addresses:

- Running mission and subsystem applications on NuttX RTOS.
- Communicating with the communications, ADCS, camera, and EPDM subsystems.
- Reading onboard sensors and publishing their data through uORB topics.
- Maintaining critical satellite health and mission data on MFM and SFM flash storage.
- Uploading stored telemetry in packetized form.
- Providing board-specific configurations for multiple Cubus hardware variants.

## Features

- Apache NuttX RTOS board and application configuration
- Cubus mission application with ADC, GPIO, watchdog, file, and communication support
- COM subsystem communication through UART
- ADCS, camera, and EPDM subsystem handshaking and control
- Satellite-health, magnetometer, and ADC sensor processing
- uORB-based inter-process communication
- Main and mission flash storage management
- Reservation-command storage and scheduling support
- Packetized flash-data download and seek-pointer tracking
- MFM and SFM data-consistency maintenance
- Custom board support for Cubus board variants
- NSH startup and RAM filesystem configuration templates

## Technologies Used

- C
- Apache NuttX RTOS
- uORB
- Make
- CMake
- Kconfig
- Bash and shell scripts
- UART, SPI, GPIO, ADC, and flash storage interfaces
- MTD and FAT filesystem support

## Repository Submodules

The repository includes the following external components:

- `nuttx` — Apache NuttX RTOS source
- `nuttx-apps` — NuttX application package

## Installation

### Prerequisites

- Linux development environment
- NuttX build dependencies
- ARM cross-compilation toolchain appropriate for the target Cubus board
- CMake or the NuttX Make/Kconfig build environment
- ST-Link, J-Link, or another supported board programmer

### Clone the Repository

Initialize the repository and its submodules:

```bash
git clone --recurse-submodules https://github.com/slippers2sat/s2s_obc.git
cd s2s_obc
```

If the repository was already cloned:

```bash
git submodule update --init --recursive
```

## Board and Application Setup

Board configurations are available under `APN_BOARDS/`:

- `cubus-v1`
- `cubus_bbm`
- `cubus_em`
- `cubus_em11`

Custom applications are located under `custom_apps/`, including:

- `cubus_app` — main Cubus mission application
- `com_app` — communication subsystem application
- `storage_manager` — storage and flash-data management
- `adc`, `ads7953`, `mpu6500`, and `mag_main` — sensor applications
- `gpio_control` — GPIO testing and control
- `downloader` — data-downloading support
- `spi_driver_test` and `spi_adc_test` — SPI test applications

Configure and build the target using the NuttX configuration process. The exact board, architecture, and menuconfig options depend on the selected Cubus hardware variant.

A typical board-build workflow is:

```bash
cd nuttx
tools/configure.sh cubus_em:nsh
make menuconfig
make
```

The custom applications are registered through the `Kconfig`, `Makefile`, `CMakeLists.txt`, and `Make.defs` files in `custom_apps/`.

## Usage

After flashing the image onto the target board, applications can be launched from the NuttX Shell (NSH).

The startup template `rcS.template` currently lists applications to run:

```text
hello
custom_uart
Cubus
spi_driver_test
```

The system startup template `rc.sysinit.template` also demonstrates creating and mounting a RAM disk and FAT filesystem.

Example application commands include:

```text
Cubus
com com
com adcs
com cam
com epdm
```

Available behavior depends on the enabled Kconfig options and target board hardware.

## Project Structure

```text
.
├── APN_BOARDS/              # Cubus board support configurations
│   ├── cubus-v1/
│   ├── cubus_bbm/
│   ├── cubus_em/
│   └── cubus_em11/
├── custom_apps/             # Project-specific NuttX applications
│   ├── cubus_app/           # Main mission application
│   ├── com_app/             # Communications subsystem application
│   ├── storage_manager/     # Flash-storage and packet-download management
│   ├── adc/                 # ADC test application
│   ├── ads7953/             # ADS7953 interface and tests
│   ├── mag_main/            # Magnetometer application
│   ├── mpu6500/            # MPU6500 gyroscope/accelerometer application
│   ├── gpio_control/        # GPIO control utility
│   ├── downloader/          # Data-downloading utility
│   └── spi_*_test/          # SPI and ADC testing applications
├── nuttx/                   # NuttX RTOS submodule
├── nuttx-apps/              # NuttX apps submodule
├── rc.sysinit.template      # System initialization template
├── rcS.template             # NSH startup application template
└── umsg_gen.egg-info/       # Message-generation package metadata
```

## Important Components

- `custom_apps/cubus_app/cubus_app_main.c` — main Cubus mission and communication logic
- `custom_apps/com_app/com_app_main.c` — COM, beacon, handshake, UART, and EPDM communication
- `custom_apps/storage_manager/storage_manager.c` — flash storage, seek pointers, uORB publication, and data consistency
- `custom_apps/cubus_app/adc.c` — ADC acquisition support
- `custom_apps/cubus_app/common_functions.c` — shared mission and device helpers
- `custom_apps/cubus_app/file_operations.c` — file-operation helpers
- `custom_apps/cubus_app/mission_operations.c` — mission-operation helpers
- `rcS.template` — sample NuttX startup application list
- `rc.sysinit.template` — sample RAM disk and FAT filesystem setup

## Contributing

Contributions are welcome. Please:

1. Fork the repository.
2. Create a branch for your feature or fix.
3. Use the existing NuttX application structure and coding conventions.
4. Update Kconfig, Make, or CMake registration when adding applications or options.
5. Test changes on the target Cubus board.
6. Submit a pull request with hardware and test details.

When modifying board support or peripherals, document new GPIO pins, UART devices, flash paths, and uORB topics.

## License

This repository contains Apache-licensed NuttX application sources and project-specific code. Refer to individual source headers and the upstream NuttX licensing terms for applicable license information.

## Acknowledgements

- Antarikchya Pratisthan Nepal
- Apache NuttX RTOS and NuttX Apps projects
- Satellite and CubeSat contributors involved in the S2S program
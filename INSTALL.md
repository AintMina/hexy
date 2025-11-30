# Installation Guide

## Prerequisites

Install required tools:

```bash
pip install west pyserial pyocd
```

Additional build tools (CMake >= 3.20.0, Ninja, dtc) are provided by the Zephyr SDK.

## Project Structure

```
zephyr/
├── sdk/                    # Zephyr source code
├── zephyr-sdk-0.17.4/      # Zephyr SDK installation
├── servo2350/              # This project
└── env.sh                  # Environment setup script
```

## Setup

### 1. Clone Zephyr SDK

```bash
cd zephyr
git clone https://github.com/zephyrproject-rtos/zephyr.git sdk
```

### 2. Install Zephyr SDK

```bash
cd zephyr
wget https://github.com/zephyrproject-rtos/sdk-ng/releases/download/v0.17.4/zephyr-sdk-0.17.4_linux-x86_64.tar.xz
tar xf zephyr-sdk-0.17.4_linux-x86_64.tar.xz
```

### 3. Initialize West

```bash
cd zephyr/sdk
west init -l .
west update
```

### 4. Create env.sh

Create `zephyr/env.sh` with the following content:

```bash
#!/bin/bash

SCRIPT_DIR=$(dirname "$(readlink -f "$0")")

export ZEPHYR_BASE="${SCRIPT_DIR}/sdk/zephyr"

echo "export ZEPHYR_BASE=\"${SCRIPT_DIR}/sdk/zephyr\""

export ZEPHYR_SDK_INSTALL_DIR="${SCRIPT_DIR}/zephyr-sdk-0.17.4"

echo "export ZEPHYR_SDK_INSTALL_DIR=\"${SCRIPT_DIR}/zephyr-sdk-0.17.4\""
```

## Building and Flashing

```bash
cd zephyr/servo2350
source ../env.sh
west build -p -b servo2350/rp2350b/m33
pyocd load build/zephyr/zephyr.elf --target rp2350
```

To fully clean the build:

```bash
rm -rf build
```


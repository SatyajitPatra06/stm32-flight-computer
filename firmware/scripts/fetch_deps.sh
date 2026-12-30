#!/usr/bin/env bash
# Fetch pinned third-party firmware sources into firmware/third_party/.
# Shallow clones of the official repositories only; safe to re-run.
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$HERE/third_party"
mkdir -p "$DEST"

fetch() { # name url tag
  local name="$1" url="$2" tag="$3"
  if [ -d "$DEST/$name/.git" ]; then
    echo "[deps] $name already present"
    return
  fi
  echo "[deps] $name @ $tag"
  git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$tag" "$url" "$DEST/$name"
}

fetch stm32f4xx-hal-driver https://github.com/STMicroelectronics/stm32f4xx-hal-driver.git v1.8.6
fetch cmsis-device-f4      https://github.com/STMicroelectronics/cmsis-device-f4.git      v2.6.12
fetch CMSIS_6              https://github.com/ARM-software/CMSIS_6.git                    v6.4.0
fetch FreeRTOS-Kernel      https://github.com/FreeRTOS/FreeRTOS-Kernel.git                V11.3.3
fetch fatfs                https://github.com/STMicroelectronics/stm32-mw-fatfs.git       r0.16_stm32cube_20261120

echo "[deps] done"

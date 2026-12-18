#!/usr/bin/env bash
# 在主机上编译真实的两个模块，以模拟接口注入状态帧和油门电压。
set -euo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp"/{AP_HAL,AP_Param,AP_Math,GCS_MAVLink,AP_CANManager}
for file in AP_HAL/AP_HAL AP_Param/AP_Param AP_Math/AP_Math GCS_MAVLink/GCS AP_CANManager/AP_CANManager AP_CANManager/AP_CANDriver; do
    touch "$tmp/$file.h"
done
g++ -std=c++14 -Wall -Wextra -Werror -I"$tmp" -I. tests/preview.cpp -o "$tmp/check"
"$tmp/check"
g++ -std=c++14 -Wall -Wextra -Werror -I. tests/speed.cpp -o "$tmp/speed"
"$tmp/speed"
for flags in "-DGVCP_FAKE_CAN_TEST" "-DGVCP_FAKE_CAN_TEST -DCONFIG_HAL_BOARD=1"; do
    g++ -std=c++14 -Wall -Wextra -Werror -I"$tmp" -I. $flags tests/preview.cpp -o "$tmp/transport"
    "$tmp/transport"
done
g++ -std=c++14 -Wall -Wextra -Werror -I. tests/permit.cpp -o "$tmp/permit"
"$tmp/permit"

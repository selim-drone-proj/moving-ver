#!/usr/bin/env bash
# 가상 Pixhawk(ArduPilot SITL) 실행 파일을 받는다. 직접 빌드할 필요 없음. x86_64 리눅스(또는 WSL2) PC 용.
#
#   bash tools/get_sitl.sh                  # 최신 안정판
#   bash tools/get_sitl.sh stable-4.6.3     # 실제 Pixhawk 와 같은 버전 (Mission Planner 접속 화면에 나오는 버전)
#
# 받는 곳: ArduPilot 공식 배포 서버 (https://firmware.ardupilot.org/Copter/)
set -euo pipefail
ver="${1:-stable}"
dir="${ODOR_SIM_DIR:-$HOME/.odor_sim}"
url="https://firmware.ardupilot.org/Copter/$ver/SITL_x86_64_linux_gnu"

[ "$(uname -m)" = x86_64 ] || { echo "x86_64 PC 에서만 된다 (지금: $(uname -m))" >&2; exit 1; }
mkdir -p "$dir"
curl -fL --retry 3 -o "$dir/arducopter.part" "$url/arducopter"
curl -fsL "$url/firmware-version.txt" -o "$dir/version.txt" || echo "$ver" > "$dir/version.txt"
chmod +x "$dir/arducopter.part"
mv "$dir/arducopter.part" "$dir/arducopter"
echo "설치됨: $dir/arducopter ($(cat "$dir/version.txt"))"

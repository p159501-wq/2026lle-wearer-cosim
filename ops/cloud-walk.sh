#!/usr/bin/env bash
# Launch one process from an Ubuntu 22.04 remote desktop terminal.
set -eo pipefail

mode=${1:-}
case "$mode" in
    gazebo|matlab|check) ;;
    *) echo '用法：bash ops/cloud-walk.sh {gazebo|matlab|check}' >&2; exit 2 ;;
esac

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
package=${LLE_PACKAGE_DIR:-"$root/level-walk"}
model=${LLE_MODEL_DIR:-"$root/2026lle/lle"}
workspace=${LLE_CLOUD_WORKSPACE:-"${XDG_DATA_HOME:-$HOME/.local/share}/2026lle-wearer"}
if [[ "$mode" != check && -z "${DISPLAY:-}" ]]; then
    echo '请在已经登录的云电脑图形桌面终端中运行，DISPLAY 应指向该桌面。' >&2
    exit 1
fi
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=43
if [[ "$mode" == matlab ]]; then
    matlab=${MATLAB_BIN:-matlab}
    if [[ -z "$(command -v "$matlab" || true)" && -x /usr/local/MATLAB/R2023b/bin/matlab ]]; then
        matlab=/usr/local/MATLAB/R2023b/bin/matlab
    fi
    command -v "$matlab" >/dev/null || { echo '请安装 MATLAB 和 ROS Toolbox，或通过 MATLAB_BIN 指定 matlab 可执行文件。' >&2; exit 1; }
    cd "$package/matlab"
    exec "$matlab" -desktop -sd "$PWD" -r 'wearer_walk_panel(43)'
fi

if [[ ! -r /opt/ros/humble/setup.bash || ! -f "$package/package.xml" || ! -f "$model/urdf/lle.urdf.xacro" ]]; then
    echo '请检查 ROS 2 Humble、level-walk/package.xml 以及 2026lle/lle/urdf/lle.urdf.xacro。' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
mkdir -p "$workspace"
cd "$workspace"
colcon build --base-paths "$package" --packages-select lle_level_walk
source install/setup.bash
export LLE_WALK_DESKTOP=0
if [[ "$mode" == gazebo ]]; then
    exec ros2 launch lle_level_walk level_walk.launch.py "source:=$model" "runs:=$workspace/runs" \
        domain:=43 partition:=lle_wearer_level_walk
fi

mkdir -p "$workspace/checks"
test_run=$(mktemp -d "$workspace/checks/trial-XXXXXXXX")
export ROS_DOMAIN_ID=44
ros2 launch lle_level_walk level_walk.launch.py gui:=false iterations:=22000 \
    "source:=$model" "runs:=$test_run" domain:=44 "partition:=lle_wearer_check_$$"
trials=("$test_run"/*/contact.csv)
if (( ${#trials[@]} != 1 )) || [[ ! -f ${trials[0]} ]]; then
    echo "未找到本次运行的唯一足底接触日志：$test_run" >&2
    exit 1
fi
trial=$(dirname -- "${trials[0]}")
python3 "$package/scripts/verify_walk.py" "$trial/contact.csv" --control "$trial/control.csv" \
    --start 4 --duration 8 --output "$trial/report.json"
printf '云机动力学试验报告：%s\n' "$trial/report.json"

#!/usr/bin/env bash
# 通过 DAPLink 的 SWD 读路线进度，不用插串口线。
#   用法：Test/read_state.sh [elf]
set -euo pipefail

ELF=${1:-build/Test/Test/nailong_move_test.elf}

if [ ! -f "$ELF" ]; then
    echo "找不到 $ELF —— 先 cmake --build build/Test --target nailong_move_test" >&2
    exit 1
fi

nm_addr() {
    env -u LD_LIBRARY_PATH arm-none-eabi-nm "$ELF" | awk -v s="$1" '$3 == s { print $1; exit }'
}

A_STEP=$(nm_addr g_test_step)
A_STATE=$(nm_addr g_test_state)
A_YAWARR=$(nm_addr fAngle)
if [ -z "$A_STEP" ] || [ -z "$A_STATE" ] || [ -z "$A_YAWARR" ]; then
    echo "elf 里缺 g_test_step / g_test_state / fAngle" >&2
    exit 1
fi
# fAngle 是 float[3] = {roll, pitch, yaw}，yaw 在 +8 字节
A_YAW=$(printf '0x%x' $((0x$A_YAWARR + 8)))

CMDS=(-c "init" -c "halt" -c "mdw 0x$A_STEP 1" -c "mdw 0x$A_STATE 1" -c "mdw $A_YAW 1"
      -c "resume" -c "shutdown")

if ! OUT=$(env -u LD_LIBRARY_PATH openocd -s /usr/share/openocd/scripts \
        -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg "${CMDS[@]}" 2>&1); then
    printf '%s\n' "$OUT" | tail -5 >&2
    echo "openocd 失败：探针没插 / 被别的 openocd 占着（pgrep -a openocd）" >&2
    exit 1
fi

VALS=($(printf '%s\n' "$OUT" | awk '/^0x[0-9a-fA-F]+:/ { print $2 }'))
STEP=$((16#${VALS[0]:-0}))
STATE=$((16#${VALS[1]:-0}))

# mdw 打印的是数值，内存里是小端，翻转字节序再按 IEEE754 解析
YAWHEX=${VALS[2]:-00000000}
REV=$(printf '%s' "$YAWHEX" | sed 's/\(..\)\(..\)\(..\)\(..\)/\4\3\2\1/')
YAW=$(python3 -c "import struct,sys;print('%.2f' % struct.unpack('<f',bytes.fromhex(sys.argv[1]))[0])" "$REV")

# 和 Test/test_move.c 的 ROUTE[] 一一对应，改了那里这里也要改
NAMES=("未开始" "倒车500扫二维码" "转90朝左" "前进1050+转90" "前进1200")

if [ "$STEP" -eq 0 ]; then
    NAME="未开始（等第 1 段）"
elif [ "$STEP" -lt "${#NAMES[@]}" ]; then
    NAME=${NAMES[$STEP]}
else
    NAME="段号越界($STEP)"
fi

case "$STATE" in
    0) STEXT="等按键（车静止，读数安全）" ;;
    1) STEXT="全程跑动中" ;;
    2) STEXT="全程跑完，等下一次按键" ;;
    *) STEXT="未知($STATE)" ;;
esac

printf 'step  %s/%s  %s\n' "$STEP" "$(( ${#NAMES[@]} - 1 ))" "$NAME"
printf 'state %s     %s\n' "$STATE" "$STEXT"
printf 'yaw   %s deg  当前航向（IMU 零点起算）\n' "$YAW"

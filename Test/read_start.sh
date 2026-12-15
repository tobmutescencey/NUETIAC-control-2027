#!/usr/bin/env bash
# 通过 DAPLink(SWD) 读 Test/start.c 里的 g_start_log，打印累计的按键结果（0=短按 1=长按）。
#   用法：Test/read_start.sh [--clear] [elf]     按一次键后跑一次；不用接 UART
#   --clear 只把 count/results 写 0（保留 magic），等价于不清固件、不按复位键清计数
#   注意：openocd 读/写 RAM 要 halt 一下，halt 期间 SysTick 停，别在按住键的同时跑本脚本。
set -euo pipefail

CLEAR=0
if [ "${1:-}" = "--clear" ]; then
    CLEAR=1
    shift
fi
ELF=${1:-build/Test/Test/nailong_start_test.elf}

if [ ! -f "$ELF" ]; then
    echo "找不到 $ELF —— 先 cmake --build build/Test --target nailong_start_test" >&2
    exit 1
fi

A_LOG=$(env -u LD_LIBRARY_PATH arm-none-eabi-nm "$ELF" | awk '$3 == "g_start_log" { print $1; exit }')
if [ -z "$A_LOG" ]; then
    echo "elf 里缺 g_start_log" >&2
    exit 1
fi
A_COUNT=$(printf '0x%x' $((0x$A_LOG + 4)))
A_RES=$(printf '0x%x' $((0x$A_LOG + 8)))

if [ "$CLEAR" -eq 1 ]; then
    CMDS=(-c "init" -c "halt" -c "mww $A_COUNT 0" -c "mww $A_RES 0 16" -c "resume" -c "shutdown")
    if ! OUT=$(env -u LD_LIBRARY_PATH openocd -s /usr/share/openocd/scripts \
            -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg "${CMDS[@]}" 2>&1); then
        printf '%s\n' "$OUT" | tail -5 >&2
        echo "openocd 失败：探针没插 / 被别的 openocd 占着（pgrep -a openocd）" >&2
        exit 1
    fi
    echo "已清零 g_start_log.count 和 results"
    exit 0
fi

CMDS=(-c "init" -c "halt" -c "mdw 0x$A_LOG 18" -c "resume" -c "shutdown")

if ! OUT=$(env -u LD_LIBRARY_PATH openocd -s /usr/share/openocd/scripts \
        -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg "${CMDS[@]}" 2>&1); then
    printf '%s\n' "$OUT" | tail -5 >&2
    echo "openocd 失败：探针没插 / 被别的 openocd 占着（pgrep -a openocd）" >&2
    exit 1
fi

VALS=($(printf '%s\n' "$OUT" | awk '/^0x[0-9a-fA-F]+:/ { for (i = 2; i <= NF; i++) print $i }'))
MAGIC=$((16#${VALS[0]:-0}))
COUNT=$((16#${VALS[1]:-0}))

if [ "$((MAGIC))" -ne $((0x53544152)) ]; then
    echo "magic=$MAGIC 不是 STAR：板子没跑 start 固件或还在初始化" >&2
    exit 1
fi

printf 'count %d\n' "$COUNT"
if [ "$COUNT" -eq 0 ]; then
    echo "还没有结果（按一下键，松手 >=50ms 后再跑）"
    exit 0
fi

START=0
if [ "$COUNT" -gt 16 ]; then
    START=$((COUNT - 16))
fi
for ((k = START; k < COUNT; k++)); do
    IDX=$((k % 16))
    V=$((16#${VALS[$((2 + IDX))]:-0}))
    if [ "$V" -eq 1 ]; then
        printf '#%d 长按(1)\n' "$k"
    else
        printf '#%d 短按(0)\n' "$k"
    fi
done

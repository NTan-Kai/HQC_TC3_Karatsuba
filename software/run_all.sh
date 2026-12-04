#!/bin/sh
# ============================================================================
# run_all.sh - Chay ca 3 muc HQC tren KR260 hoac ZCU102, tu nhan dien board
#
#   sudo sh run_all.sh               # tu chon HQCx.bit (KR260) hoac ZCUx.bit (ZCU102)
#   sudo sh run_all.sh --warn-only   # buffer DDR nam trong System RAM chi canh bao
#   sudo sh run_all.sh ZCU           # ep dung bo ZCUx.bit (hoac HQC)
#   sudo sh run_all.sh ZCU --clk 250 # dat pl_clk0 = 250 MHz (pl_clk) truoc khi chay
#
# Thu muc can co: run_hqc_zynqmp.sh, hqc1/2/3_zynqmp.c, HQC1..3.bit, ZCU1..3.bit
# ============================================================================
cd "$(dirname "$0")"
[ "$(id -u)" -eq 0 ] || { echo "Can chay voi sudo"; exit 1; }

PREFIX=""; CLK=""; NEXT_IS_CLK=0
for a in "$@"; do
    if [ $NEXT_IS_CLK -eq 1 ]; then CLK=$a; NEXT_IS_CLK=0; continue; fi
    case "$a" in
        --warn-only) export CFLAGS="-DMEMCHECK_WARN_ONLY" ;;
        --clk)       NEXT_IS_CLK=1 ;;
        HQC|ZCU)     PREFIX=$a ;;
    esac
done

MODEL=$(tr -d '\0' < /proc/device-tree/model 2>/dev/null)
echo "Board: $MODEL"
if [ -z "$PREFIX" ]; then
    case "$MODEL" in
        *ZCU102*|*zcu102*)                      PREFIX=ZCU ;;
        *K26*|*KR260*|*KV260*|*Kria*|*SMK*)     PREFIX=HQC ;;
        *) echo "Khong nhan dien duoc board, chay: sudo sh run_all.sh HQC|ZCU"; exit 1 ;;
    esac
fi

# KR260: go app mac dinh cua dfx-mgr (neu co) de giai phong PL
if [ "$PREFIX" = HQC ] && command -v xmutil >/dev/null 2>&1; then
    xmutil unloadapp >/dev/null 2>&1 || true
fi

# Dat tan so pl_clk0 (truoc khi nap bitstream)
if [ -n "$CLK" ]; then
    [ -x ./pl_clk ] || gcc -O2 -o pl_clk pl_clk.c
    ./pl_clk "$CLK" || { echo "Khong dat duoc clock, dung lai"; exit 1; }
fi

rm -f hqc1 hqc2 hqc3                      # bien dich lai voi CFLAGS hien tai
for L in 1 2 3; do
    echo "================ HQC level $L : ${PREFIX}${L}.bit ================"
    sh run_hqc_zynqmp.sh "$L" "${PREFIX}${L}.bit" "A${L}.hex" "B${L}.hex" "C${L}.hex" \
        || echo ">>> HQC level $L: LOI"
done

echo "================ TONG HOP ================"
grep -H -E "Board|HQC-|Check|PL clock|Cycles|HW time|Measured" hqc1.log hqc2.log hqc3.log 2>/dev/null

#!/bin/sh
# ============================================================================
# run_all_v2.sh - Chay ca 3 muc HQC tren KR260 hoac ZCU102, tu nhan dien board
#
#   sudo sh run_all_v2.sh               # tu chon HQCx.bit (KR260) hoac ZCUx.bit (ZCU102)
#   sudo sh run_all_v2.sh --warn-only   # buffer DDR nam trong System RAM chi canh bao
#   sudo sh run_all_v2.sh ZCU           # ep dung bo ZCUx.bit (hoac HQC)
#   sudo sh run_all_v2.sh ZCU --clk 250 # dat pl_clk0 = 250 MHz (pl_clk) truoc khi chay
#   sudo sh run_all_v2.sh --repeat 200  # so lan lap de do clock (mac dinh 100)
#
# Thu muc can co: run_hqc_zynqmp_v2.sh, hqc1/2/3_zynqmp_v2.c, HQC1..3.bit, ZCU1..3.bit
# ============================================================================
cd "$(dirname "$0")"
[ "$(id -u)" -eq 0 ] || { echo "Can chay voi sudo"; exit 1; }

PREFIX=""; CLK=""; REPEAT=100; NEXT=""
for a in "$@"; do
    case "$NEXT" in
        clk)    CLK=$a; NEXT=""; continue ;;
        repeat) REPEAT=$a; NEXT=""; continue ;;
    esac
    case "$a" in
        --warn-only) export CFLAGS="-DMEMCHECK_WARN_ONLY" ;;
        --clk)       NEXT=clk ;;
        --repeat)    NEXT=repeat ;;
        HQC|ZCU)     PREFIX=$a ;;
    esac
done

MODEL=$(tr -d '\0' < /proc/device-tree/model 2>/dev/null)
echo "Board: $MODEL"
if [ -z "$PREFIX" ]; then
    case "$MODEL" in
        *ZCU102*|*zcu102*)                      PREFIX=ZCU ;;
        *K26*|*KR260*|*KV260*|*Kria*|*SMK*)     PREFIX=HQC ;;
        *) echo "Khong nhan dien duoc board, chay: sudo sh run_all_v2.sh HQC|ZCU"; exit 1 ;;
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

rm -f hqc1_v2 hqc2_v2 hqc3_v2                      # bien dich lai voi CFLAGS hien tai
for L in 1 2 3; do
    echo "================ HQC level $L : ${PREFIX}${L}.bit ================"
    sh run_hqc_zynqmp_v2.sh "$L" "${PREFIX}${L}.bit" "A${L}.hex" "B${L}.hex" "C${L}.hex" "$REPEAT" \
        || echo ">>> HQC level $L: LOI"
done

echo "================ TONG HOP ================"
grep -H -E "Board|HQC-|Check|PL clock|Cycles|HW time|Measured|Clock check" hqc1_v2.log hqc2_v2.log hqc3_v2.log 2>/dev/null

# Hoi quy tuyen tinh qua 3 muc: t_min = cycles / f + overhead  ->  f thuc te, overhead poll
echo "================ DO CLOCK THUC TE (hoi quy qua cac muc) ================"
awk '/^FIT / { n++; x[n] = $2; y[n] = $3 }
     END {
       if (n < 2) { print "Can it nhat 2 muc de hoi quy"; exit }
       for (i = 1; i <= n; i++) { sx += x[i]; sy += y[i]; sxx += x[i]*x[i]; sxy += x[i]*y[i] }
       b = (n*sxy - sx*sy) / (n*sxx - sx*sx); a = (sy - b*sx) / n
       printf "Clock PL thuc te = %.3f MHz | overhead poll = %.2f us | %d muc\n", 1/b, a, n
     }' hqc1_v2.log hqc2_v2.log hqc3_v2.log

#!/bin/sh
# ============================================================================
# clk_sweep_v2.sh - Tang dan pl_clk0 de tim tan so lon nhat ma ban build van PASS
#
#   sudo sh clk_sweep_v2.sh <1|2|3> <bitstream> [danh sach MHz]
#   Vi du: sudo sh clk_sweep_v2.sh 3 ZCU3.bit "250 300 375"
#
# PS chi tao duoc tan so roi rac ~1500/n MHz (250, 300, 375, 500...).
# Vuot qua timing thi ket qua co the SAI hoac bus AXI TREO (phai khoi dong lai board).
# Ket qua chi dung cho con chip nay o nhiet do phong, KHONG phai Fmax dam bao.
# ============================================================================
cd "$(dirname "$0")"
[ "$(id -u)" -eq 0 ] || { echo "Can chay voi sudo"; exit 1; }
[ $# -ge 2 ] || { echo "Dung: sudo sh $0 <1|2|3> <bitstream> [\"250 300 375\"]"; exit 1; }
LVL=$1; BIT=$2; LIST=${3:-"250 300 375"}

[ -x ./pl_clk ] || gcc -O2 -o pl_clk pl_clk.c
rm -f "hqc${LVL}_v2"
OUT=sweep_hqc${LVL}.txt
echo "f_dat(MHz) | Check | Measured clk" | tee "$OUT"
for F in $LIST; do
    ./pl_clk "$F" > /dev/null || { echo "Khong dat duoc $F MHz"; break; }
    LOG=sweep_hqc${LVL}_${F}.log
    timeout 60 sh run_hqc_zynqmp_v2.sh "$LVL" "$BIT" "A${LVL}.hex" "B${LVL}.hex" "C${LVL}_${F}.hex" 20 > "$LOG" 2>&1
    CHK=$(grep "^Check" "$LOG" | awk '{print $3}')
    MCLK=$(grep "^Measured clk" "$LOG" | awk '{print $4}')
    echo "$F | ${CHK:-LOI/TREO} | ${MCLK:--}" | tee -a "$OUT"
    [ "$CHK" = "PASS" ] || { echo "Dung o $F MHz"; break; }
done
./pl_clk restore > /dev/null
echo "Da tra clock ve gia tri luc boot. Ket qua: $OUT"

#!/bin/sh
# ============================================================================
# run_hqc_zynqmp_v2.sh - Nap bitstream va chay chuong trinh HQC tren ZCU102 (PetaLinux) hoac KR260 (Ubuntu)
#
#   sudo sh run_hqc_zynqmp_v2.sh <1|2|3> <hqcN.bit> [A.hex] [B.hex] [C.hex]
#
#   Vi du: sudo sh run_hqc_zynqmp_v2.sh 1 hqc1.bit
# ============================================================================
set -e
if [ $# -lt 2 ]; then
    echo "Dung: sudo sh $0 <1|2|3> <bitstream.bit|.bin> [A.hex] [B.hex] [C.hex]"; exit 1
fi
LVL=$1; BIT=$2; shift 2
PROG=./hqc${LVL}_v2

[ "$(id -u)" -eq 0 ] || { echo "Can chay voi sudo"; exit 1; }
[ -f "$BIT" ] || { echo "Khong thay $BIT"; exit 1; }

# 1. Bien dich neu chua co
if [ ! -x "$PROG" ]; then
    gcc -O2 ${CFLAGS} -o "$PROG" "hqc${LVL}_zynqmp_v2.c"
fi

# 2. Nap bitstream: fpgautil (co san tren PetaLinux) hoac FPGA Manager
if command -v fpgautil >/dev/null 2>&1; then
    fpgautil -b "$BIT"
else
    mkdir -p /lib/firmware
    cp "$BIT" /lib/firmware/
    echo 0 > /sys/class/fpga_manager/fpga0/flags
    basename "$BIT" > /sys/class/fpga_manager/fpga0/firmware
fi
echo "FPGA state: $(cat /sys/class/fpga_manager/fpga0/state)"   # phai la 'operating'

# 3. debugfs de chuong trinh doc duoc tan so pl_clk0
mountpoint -q /sys/kernel/debug || mount -t debugfs none /sys/kernel/debug 2>/dev/null || true

# 4. Chay va luu log
"$PROG" "$@" | tee "hqc${LVL}_v2.log"

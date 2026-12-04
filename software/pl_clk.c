/* ============================================================================
 * pl_clk.c - Xem / dat tan so pl_clk0 (PL0_REF_CTRL) tren Zynq UltraScale+
 *
 *   Build : gcc -O2 -o pl_clk pl_clk.c
 *   Xem   : sudo ./pl_clk
 *   Dat   : sudo ./pl_clk 250        (MHz, chon bo chia gan nhat, khong vuot qua)
 *   Tra lai gia tri luc boot : sudo ./pl_clk restore
 *
 * PL0_REF_CTRL (CRL_APB 0xFF5E_00C0):
 *   [2:0] SRCSEL (0 IOPLL, 2 RPLL, 3 DPLL)  [13:8] DIVISOR0  [21:16] DIVISOR1  [24] CLKACT
 *
 * Tan so nguon (PLL) = tan so hien tai x DIVISOR0 x DIVISOR1.
 * Linux khong biet thay doi nay (debugfs van in gia tri cu), nen chuong trinh
 * luu "<gia tri thanh ghi> <MHz>" vao /run/hqc_pl_clk; hqcN_zynqmp doc file nay.
 * Nen dat clock TRUOC khi nap bitstream (run_all.sh nap lai bitstream moi muc).
 * ========================================================================== */
#define _POSIX_C_SOURCE 200809L
#define _FILE_OFFSET_BITS 64
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define CRL_APB_BASE   0xFF5E0000u
#define PL0_REF_CTRL   0xC0u
#define STATE_FILE     "/run/hqc_pl_clk"
#define ORIG_FILE      "/run/hqc_pl_clk_orig"
#define PL0_RATE_PATH  "/sys/kernel/debug/clk/pl0_ref/clk_rate"

#define DIV0(r)  (((r) >> 8)  & 0x3Fu)
#define DIV1(r)  (((r) >> 16) & 0x3Fu)
#define SRC(r)   ((r) & 0x7u)

static int read_pair(const char *path, uint32_t *reg, double *mhz)
{
    FILE *fp = fopen(path, "r");
    int ok;
    if (fp == NULL) return 0;
    ok = (fscanf(fp, "%x %lf", reg, mhz) == 2);
    fclose(fp);
    return ok;
}

static void write_pair(const char *path, uint32_t reg, double mhz)
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL) { perror(path); return; }
    fprintf(fp, "0x%08x %.6f\n", reg, mhz);
    fclose(fp);
}

static double debugfs_mhz(void)
{
    unsigned long long hz = 0;
    FILE *fp = fopen(PL0_RATE_PATH, "r");
    if (fp == NULL) {
        if (system("mountpoint -q /sys/kernel/debug || mount -t debugfs none /sys/kernel/debug") == 0)
            fp = fopen(PL0_RATE_PATH, "r");
        if (fp == NULL) return 0.0;
    }
    if (fscanf(fp, "%llu", &hz) != 1) hz = 0;
    fclose(fp);
    return (double)hz / 1.0e6;
}

/* Tan so hien tai: tu STATE_FILE neu khop thanh ghi, neu khong thi tu debugfs. */
static double current_mhz(uint32_t reg, const char **from)
{
    uint32_t r; double m;
    if (read_pair(STATE_FILE, &r, &m) && r == reg) { *from = "pl_clk"; return m; }
    *from = "debugfs";
    return debugfs_mhz();
}

static void show(const char *title, uint32_t reg, double mhz, const char *from)
{
    static const char *src_name[8] = {"IOPLL", "?", "RPLL", "DPLL", "?", "?", "?", "?"};
    printf("%s PL0_REF_CTRL = 0x%08x  (src %s, div0 %u, div1 %u, clkact %u)  ->  %.3f MHz [%s]\n",
           title, reg, src_name[SRC(reg)], DIV0(reg), DIV1(reg), (reg >> 24) & 1u, mhz, from);
}

int main(int argc, char **argv)
{
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem (chay voi sudo)"); return 1; }
    volatile uint32_t *crl = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, CRL_APB_BASE);
    close(fd);
    if (crl == MAP_FAILED) { perror("mmap CRL_APB"); return 1; }

    uint32_t reg = crl[PL0_REF_CTRL / 4];
    const char *from;
    double cur = current_mhz(reg, &from);
    show("Hien tai :", reg, cur, from);
    if (argc < 2) return 0;

    uint32_t new_reg;
    double new_mhz;

    if (strcmp(argv[1], "restore") == 0) {
        if (!read_pair(ORIG_FILE, &new_reg, &new_mhz)) {
            printf("Chua co gia tri goc (%s): clock chua bi thay doi.\n", ORIG_FILE);
            return 0;
        }
    } else {
        double target = atof(argv[1]);
        unsigned d0 = DIV0(reg) ? DIV0(reg) : 1, d1 = DIV1(reg) ? DIV1(reg) : 1;
        if (target <= 0.0 || target > 400.0) { fprintf(stderr, "Tan so khong hop le: %s\n", argv[1]); return 1; }
        if (cur <= 0.0) { fprintf(stderr, "Khong biet tan so hien tai (debugfs)\n"); return 1; }

        double src = cur * d0 * d1;                       /* tan so PLL nguon */
        unsigned best0 = 0, best1 = 0; double best = 0.0;
        for (unsigned a = 1; a < 64; ++a)
            for (unsigned b = 1; b < 64; ++b) {
                double f = src / (a * b);
                if (f <= target * 1.0005 && f > best) { best = f; best0 = a; best1 = b; }
            }
        if (best0 == 0) { fprintf(stderr, "Khong tim duoc bo chia\n"); return 1; }
        printf("Nguon PLL ~ %.3f MHz -> div0 %u, div1 %u\n", src, best0, best1);

        new_reg = (reg & ~((0x3Fu << 8) | (0x3Fu << 16))) | (best0 << 8) | (best1 << 16) | (1u << 24);
        new_mhz = best;
        uint32_t r0; double m0;
        if (!read_pair(ORIG_FILE, &r0, &m0)) write_pair(ORIG_FILE, reg, cur);   /* luu gia tri luc boot */
    }

    crl[PL0_REF_CTRL / 4] = new_reg;
    __sync_synchronize();
    uint32_t back = crl[PL0_REF_CTRL / 4];
    if (back != new_reg) {
        fprintf(stderr, "[LOI] Ghi 0x%08x nhung doc lai 0x%08x: firmware chan ghi thanh ghi clock.\n"
                        "      Dung device-tree overlay (xlnx,fclk) hoac image PetaLinux tu XSA.\n", new_reg, back);
        return 1;
    }
    if (strcmp(argv[1], "restore") == 0) { remove(STATE_FILE); remove(ORIG_FILE); }
    else write_pair(STATE_FILE, new_reg, new_mhz);
    show("Moi     :", new_reg, new_mhz, "pl_clk");
    printf("-> Nap lai bitstream roi chay (run_all.sh tu nap lai moi muc).\n");
    return 0;
}

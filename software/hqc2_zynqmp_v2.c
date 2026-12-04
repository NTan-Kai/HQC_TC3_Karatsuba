#define _POSIX_C_SOURCE 200809L
#define _FILE_OFFSET_BITS 64

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

typedef uint32_t U32;
typedef uint64_t U64;

/* ================================================================
 * HQC-192 polynomial multiplier (VectMul) on Zynq UltraScale+ boards
 *   KR260 (K26, Ubuntu) and ZCU102 (XCZU9EG, PetaLinux): same program
 *
 *   Input  : A.hex, B.hex   (561 words of 64 bit, word 0 = lowest degree)
 *   Output : C.hex          C = A * B mod (x^n - 1),  n = 35851
 *
 *   Control and status : PIO through /dev/mem
 *   A, B, C            : PS ZDMA, DDR <-> VectMul AXI slave (MY_IP)
 *
 * Build : gcc -O2 -o hqc2_v2 hqc2_zynqmp_v2.c
 *         (buffer inside System RAM only warns: add -DMEMCHECK_WARN_ONLY)
 *         (other GDMA channel: add -DZDMA_CH=7)
 * Run   : sudo ./hqc2_v2 [A.hex] [B.hex] [C.hex] [N]
 *         N = number of repeated runs for the clock check (default 100)
 *         If A.hex or B.hex does not exist, a random polynomial is
 *         generated and saved to that file.
 *
 * HEX file format: one 64-bit word per token (up to 16 hex digits),
 * separated by spaces or new lines, word 0 first.
 * Word i holds coefficients x^(64i) .. x^(64i+63).
 *
 * All IP offsets in this file are BYTE offsets.
 *
 * Board checks (same RTL, same address map on both boards):
 *   - checks that the DDR buffer is not used by Linux
 *     (device tree should have a reserved-memory node with no-map)
 *   - reads the real PL clock (pl0_ref) and the HPM0 FPD width
 *   - GDMA channel can be chosen at build time (ZDMA_CH)
 * ================================================================ */


/* ================================================================
 * 1. HQC parameters (fixed for this program)
 * ================================================================ */

#define HQC_NAME              "HQC-192"
#define N_BITS                35851
#define SIZE                  ((N_BITS + 63) / 64)          /* 561 words  */
#define REM                   (N_BITS % 64)                 /* 11 bits    */
#define LAST_MASK             (REM ? ((UINT64_C(1) << REM) - 1) : ~UINT64_C(0))
#define BYTES                 (((SIZE + 1) / 2) * 16)       /* bytes per bank (128-bit beats) */


/* ================================================================
 * 2. Physical address map
 * ================================================================ */

#ifndef ZDMA_CH
#define ZDMA_CH               0                             /* GDMA channel 0..7      */
#endif
#define ZDMA_BASE             (UINT64_C(0xFD500000) + UINT64_C(0x10000) * ZDMA_CH)
#define ZDMA_MAP_SIZE         0x1000u

#define VECTMUL_BASE          UINT64_C(0xA0000000)          /* MY_IP in the PL        */
#define VECTMUL_MAP_SIZE      0x1000000u                    /* 16 MiB                 */

#define DDR_INPUT_PHYS        UINT64_C(0x800010000)         /* reserved DDR buffer, must
                                                               match reserved-memory   */
#define DDR_MAP_SIZE          0x10000u                      /* 64 KiB                 */
#define DDR_OFF_A             0x0000u
#define DDR_OFF_B             0x4000u
#define DDR_OFF_C             0x8000u

#define PL_CLK_MHZ_DEFAULT    250.0                         /* used if pl0_ref unknown */
#define PL0_RATE_PATH         "/sys/kernel/debug/clk/pl0_ref/clk_rate"
#define AFI_FS_PHYS           UINT64_C(0xFD615000)          /* FPD_SLCR AFI_FS        */
#define CRL_APB_PHYS          UINT64_C(0xFF5E0000)          /* clock control (LPD)    */
#define PL0_REF_CTRL_OFF      0xC0u
#define PL_CLK_STATE_FILE     "/run/hqc_pl_clk"             /* written by pl_clk      */
#define TIMEOUT_SECONDS       2.0


/* ================================================================
 * 3. VectMul register and memory offsets
 * ================================================================ */

#define MEM_BANK_A            0x000000u
#define MEM_BANK_B            0x100000u
#define MEM_BANK_O            0x200000u

#define REG_W_START           0x400000u
#define REG_R_STATUS          0x400000u      /* [0] busy, [1] done */
#define REG_R_SIZE            0x400010u
#define REG_R_REM             0x400014u
#define REG_R_CYC_TOTAL_LO    0x400020u
#define REG_R_CYC_TOTAL_HI    0x400030u
#define REG_R_CYC_CORE_LO     0x400040u
#define REG_R_CYC_CORE_HI     0x400050u
#define REG_R_CYC_RED_LO      0x400060u
#define REG_R_CYC_RED_HI      0x400070u

#define STATUS_BUSY           0x01u
#define STATUS_DONE           0x02u


/* ================================================================
 * 4. ZDMA register offsets
 * ================================================================ */

#define ZDMA_CH_ISR           0x100u
#define ZDMA_CH_IDS           0x10Cu
#define ZDMA_CH_CTRL0         0x110u
#define ZDMA_CH_CTRL1         0x114u
#define ZDMA_CH_FCI           0x118u
#define ZDMA_CH_STATUS        0x11Cu
#define ZDMA_CH_DATA_ATTR     0x120u
#define ZDMA_CH_DSCR_ATTR     0x124u
#define ZDMA_SRC_LSB          0x128u
#define ZDMA_SRC_MSB          0x12Cu
#define ZDMA_SRC_LENGTH       0x130u
#define ZDMA_DST_LSB          0x138u
#define ZDMA_DST_MSB          0x13Cu
#define ZDMA_DST_LENGTH       0x140u
#define ZDMA_CH_CTRL2         0x200u

#define ZDMA_ALL_FLAGS        0xFFFu
#define ZDMA_DONE_FLAG        0x400u
#define ZDMA_ERROR_FLAGS      0xBF9u


/* ================================================================
 * 5. Hardware context, helpers
 * ================================================================ */

struct hw_context {
    volatile U32 *dma;
    volatile U32 *pio;
    volatile U64 *ddr;
};

struct run_stats {
    U64 cyc_total, cyc_core, cyc_reduce;
    double t_in_us, t_comp_us, t_out_us;
};

static void fail(const char *message)
{
    fprintf(stderr, "[ERROR] %s\n", message);
    exit(EXIT_FAILURE);
}

static double time_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1.0e-9;
}

static void barrier(void)
{
    __sync_synchronize();
}


/* ================================================================
 * 6. Open and close hardware
 * ================================================================ */

static void *map_region(int fd, U64 phys_addr, size_t size)
{
    void *ptr = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)phys_addr);
    if (ptr == MAP_FAILED) {
        fprintf(stderr, "Cannot map 0x%" PRIx64 ": ", phys_addr);
        perror("mmap");
        exit(EXIT_FAILURE);
    }
    return ptr;
}

/* 1 = buffer not in "System RAM" (reserved), 0 = Linux owns it, -1 = unknown */
static int ddr_buffer_reserved(void)
{
    char line[256];
    int found_ram = 0, overlap = 0;
    FILE *fp = fopen("/proc/iomem", "r");
    if (fp == NULL) return -1;
    while (fgets(line, sizeof line, fp)) {
        unsigned long long lo, hi;
        if (line[0] == ' ') continue;                       /* top level only */
        if (strstr(line, "System RAM") == NULL) continue;
        if (sscanf(line, "%llx-%llx", &lo, &hi) != 2) continue;
        if (hi == 0) continue;                              /* hidden (not root) */
        found_ram = 1;
        if (DDR_INPUT_PHYS <= hi && DDR_INPUT_PHYS + DDR_MAP_SIZE - 1 >= lo)
            overlap = 1;
    }
    fclose(fp);
    if (!found_ram) return -1;
    return overlap ? 0 : 1;
}

/* Clock set by the pl_clk tool: valid only if PL0_REF_CTRL still holds the saved value. */
static int pl_clock_from_tool(double *mhz)
{
    unsigned int saved;
    double m;
    int ok;
    FILE *fp = fopen(PL_CLK_STATE_FILE, "r");
    if (fp == NULL) return 0;
    ok = (fscanf(fp, "%x %lf", &saved, &m) == 2);
    fclose(fp);
    if (!ok) return 0;

    int fd = open("/dev/mem", O_RDONLY | O_SYNC);
    if (fd < 0) return 0;
    volatile U32 *crl = mmap(NULL, 0x1000, PROT_READ, MAP_SHARED, fd, (off_t)CRL_APB_PHYS);
    close(fd);
    if (crl == MAP_FAILED) return 0;
    U32 now = crl[PL0_REF_CTRL_OFF / 4u];
    munmap((void *)crl, 0x1000);
    if (now != saved) return 0;
    *mhz = m;
    return 1;
}

/* Real PL clock: 2 = set by pl_clk, 1 = clock framework (debugfs), 0 = default. */
static double pl_clock_mhz(int *measured)
{
    unsigned long long hz = 0;
    double mhz;
    if (pl_clock_from_tool(&mhz)) { *measured = 2; return mhz; }
    FILE *fp = fopen(PL0_RATE_PATH, "r");
    *measured = 0;
    if (fp != NULL) {
        if (fscanf(fp, "%llu", &hz) == 1 && hz > 0) *measured = 1;
        fclose(fp);
    }
    return *measured ? (double)hz / 1.0e6 : PL_CLK_MHZ_DEFAULT;
}

/* AFI_FS[9:8]: width of M_AXI_HPM0_FPD (0 = 32, 1 = 64, 2 = 128 bit). */
static int hpm0_width_bits(int fd)
{
    volatile U32 *afi = map_region(fd, AFI_FS_PHYS, 0x1000u);
    U32 sel = (afi[0] >> 8) & 0x3u;
    munmap((void *)afi, 0x1000u);
    return (sel == 0u) ? 32 : (sel == 1u) ? 64 : (sel == 2u) ? 128 : -1;
}

static void board_model(char *buf, size_t len)
{
    FILE *fp = fopen("/proc/device-tree/model", "r");
    snprintf(buf, len, "unknown");
    if (fp != NULL) {
        size_t n = fread(buf, 1, len - 1, fp);
        buf[n] = '\0';
        fclose(fp);
    }
}

static void hw_open(struct hw_context *hw)
{
    int r = ddr_buffer_reserved();
    if (r == 0) {
        fprintf(stderr, "[%s] DDR buffer 0x%" PRIx64 " is inside Linux System RAM.\n"
                        "        Add a reserved-memory node (no-map) for it in the device tree.\n",
#ifdef MEMCHECK_WARN_ONLY
                "WARN", DDR_INPUT_PHYS);
#else
                "ERROR", DDR_INPUT_PHYS);
        exit(EXIT_FAILURE);
#endif
    }
    if (r < 0)
        fprintf(stderr, "[WARN] Cannot read /proc/iomem: DDR buffer not checked\n");

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem (run with sudo)");
        exit(EXIT_FAILURE);
    }
    int w = hpm0_width_bits(fd);
    if (w != 128)
        fprintf(stderr, "[WARN] HPM0 FPD width = %d bit (design uses 128). "
                        "Boot image (FSBL/XSA) must set 128 bit.\n", w);

    hw->dma = map_region(fd, ZDMA_BASE,      ZDMA_MAP_SIZE);
    hw->pio = map_region(fd, VECTMUL_BASE,   VECTMUL_MAP_SIZE);
    hw->ddr = map_region(fd, DDR_INPUT_PHYS, DDR_MAP_SIZE);
    close(fd);
}

static void hw_close(struct hw_context *hw)
{
    munmap((void *)hw->ddr, DDR_MAP_SIZE);
    munmap((void *)hw->pio, VECTMUL_MAP_SIZE);
    munmap((void *)hw->dma, ZDMA_MAP_SIZE);
}


/* ================================================================
 * 7. Register access
 * ================================================================ */

static void reg_write32(volatile U32 *base, U32 byte_offset, U32 value)
{
    barrier();
    base[byte_offset / 4u] = value;
    barrier();
}

static U32 reg_read32(volatile U32 *base, U32 byte_offset)
{
    U32 value = base[byte_offset / 4u];
    barrier();
    return value;
}

static U64 read_cycles(struct hw_context *hw, U32 lo, U32 hi)
{
    return (U64)reg_read32(hw->pio, lo) | ((U64)reg_read32(hw->pio, hi) << 32);
}


/* ================================================================
 * 8. HEX files: read A, B and write C
 * ================================================================ */

/* Returns 0 on success, 1 if the file does not exist. Exits on format error. */
static int read_poly(const char *path, U64 p[SIZE])
{
    char token[64];
    FILE *fp = fopen(path, "r");

    if (fp == NULL) {
        if (errno == ENOENT) return 1;
        perror(path);
        exit(EXIT_FAILURE);
    }
    for (int i = 0; i < SIZE; ++i) {
        char *end;
        if (fscanf(fp, "%63s", token) != 1) {
            fprintf(stderr, "[ERROR] %s: missing word %d (need %d words)\n", path, i, SIZE);
            exit(EXIT_FAILURE);
        }
        errno = 0;
        p[i] = strtoull(token, &end, 16);
        if (*end != '\0' || strlen(token) > 16 || errno) {
            fprintf(stderr, "[ERROR] %s: invalid HEX word '%s'\n", path, token);
            exit(EXIT_FAILURE);
        }
    }
    if (fscanf(fp, "%63s", token) != EOF) {
        fprintf(stderr, "[ERROR] %s: more than %d words\n", path, SIZE);
        exit(EXIT_FAILURE);
    }
    fclose(fp);

    if (p[SIZE - 1] & ~LAST_MASK) {
        fprintf(stderr, "[WARN] %s: bits at degree >= %d cleared\n", path, N_BITS);
        p[SIZE - 1] &= LAST_MASK;
    }
    return 0;
}

static void write_poly(const char *path, const U64 p[SIZE])
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        perror(path);
        exit(EXIT_FAILURE);
    }
    for (int i = 0; i < SIZE; ++i)
        fprintf(fp, "%016" PRIx64 "%s", p[i], (i % 4 == 3 || i == SIZE - 1) ? "\n" : " ");
    fclose(fp);
}

static void random_poly(U64 p[SIZE])
{
    for (int i = 0; i < SIZE; ++i)
        p[i] = ((U64)rand() << 62) ^ ((U64)rand() << 31) ^ (U64)rand();
    p[SIZE - 1] &= LAST_MASK;
}

static void print_poly(const char *name, const U64 p[SIZE])
{
    printf("%s (%d words, word 0 = lowest degree):\n", name, SIZE);
    for (int i = 0; i < SIZE; ++i)
        printf("%s%016" PRIx64 "%s", (i % 4 == 0) ? "  " : " ", p[i],
               (i % 4 == 3 || i == SIZE - 1) ? "\n" : "");
}


/* ================================================================
 * 9. ZDMA: init, wait, transfer (settings from the lab template)
 * ================================================================ */

static void dma_init(volatile U32 *dma)
{
    U32 state = reg_read32(dma, ZDMA_CH_STATUS) & 0x3u;
    if (state != 0u && state != 3u)
        fail("GDMA channel is paused or busy (try another channel: -DZDMA_CH=7)");

    reg_write32(dma, ZDMA_CH_IDS, ZDMA_ALL_FLAGS);
    reg_write32(dma, ZDMA_CH_ISR, ZDMA_ALL_FLAGS);
    reg_write32(dma, ZDMA_CH_CTRL0,     0x00000080u);
    reg_write32(dma, ZDMA_CH_CTRL1,     0x000003FFu);
    reg_write32(dma, ZDMA_CH_FCI,       0x00000000u);
    reg_write32(dma, ZDMA_CH_DATA_ATTR, 0x04C3D30Fu);
    reg_write32(dma, ZDMA_CH_DSCR_ATTR, 0x00000000u);
}

static int dma_wait_done(volatile U32 *dma)
{
    double deadline = time_seconds() + TIMEOUT_SECONDS;
    for (;;) {
        U32 isr    = reg_read32(dma, ZDMA_CH_ISR);
        U32 status = reg_read32(dma, ZDMA_CH_STATUS);
        if (isr & ZDMA_ERROR_FLAGS) {
            fprintf(stderr, "[DMA ERROR] ISR=0x%08x STATUS=0x%08x\n", isr, status);
            return -1;
        }
        if ((isr & ZDMA_DONE_FLAG) && ((status & 0x3u) == 0u))
            return 0;
        if (time_seconds() >= deadline) {
            fprintf(stderr, "[DMA TIMEOUT] ISR=0x%08x STATUS=0x%08x\n", isr, status);
            return -1;
        }
    }
}

static int dma_transfer(volatile U32 *dma, U64 src_phys, U64 dst_phys, U32 length_bytes)
{
    reg_write32(dma, ZDMA_CH_ISR, ZDMA_ALL_FLAGS);
    reg_write32(dma, ZDMA_SRC_LSB,    (U32)src_phys);
    reg_write32(dma, ZDMA_SRC_MSB,    (U32)(src_phys >> 32));
    reg_write32(dma, ZDMA_SRC_LENGTH, length_bytes);
    reg_write32(dma, ZDMA_DST_LSB,    (U32)dst_phys);
    reg_write32(dma, ZDMA_DST_MSB,    (U32)(dst_phys >> 32));
    reg_write32(dma, ZDMA_DST_LENGTH, length_bytes);
    reg_write32(dma, ZDMA_CH_CTRL2, 1u);
    return dma_wait_done(dma);
}


/* ================================================================
 * 10. Hardware multiplication: C = A * B mod (x^n - 1)
 * ================================================================ */

static void vectmul_multiply(struct hw_context *hw, const U64 a[SIZE], const U64 b[SIZE],
                             U64 c[SIZE], struct run_stats *st)
{
    const U32 words = BYTES / 8u;

    /* A, B -> DDR (padding word = 0) */
    for (U32 i = 0; i < words; ++i) {
        hw->ddr[DDR_OFF_A / 8u + i] = (i < SIZE) ? a[i] : 0;
        hw->ddr[DDR_OFF_B / 8u + i] = (i < SIZE) ? b[i] : 0;
    }
    barrier();

    /* DDR -> bank A, bank B */
    double t0 = time_seconds();
    if (dma_transfer(hw->dma, DDR_INPUT_PHYS + DDR_OFF_A, VECTMUL_BASE + MEM_BANK_A, BYTES) ||
        dma_transfer(hw->dma, DDR_INPUT_PHYS + DDR_OFF_B, VECTMUL_BASE + MEM_BANK_B, BYTES))
        fail("DMA A/B -> VectMul failed");
    double t1 = time_seconds();

    /* start and wait for done */
    reg_write32(hw->pio, REG_W_START, 1u);
    for (;;) {
        U32 s = reg_read32(hw->pio, REG_R_STATUS);
        if ((s & (STATUS_BUSY | STATUS_DONE)) == STATUS_DONE) break;
        if (time_seconds() - t1 > TIMEOUT_SECONDS) fail("VectMul did not finish");
    }
    double t2 = time_seconds();

    /* bank O -> DDR -> C */
    if (dma_transfer(hw->dma, VECTMUL_BASE + MEM_BANK_O, DDR_INPUT_PHYS + DDR_OFF_C, BYTES))
        fail("DMA VectMul -> C failed");
    double t3 = time_seconds();

    for (int i = 0; i < SIZE; ++i)
        c[i] = hw->ddr[DDR_OFF_C / 8u + i];

    st->cyc_total  = read_cycles(hw, REG_R_CYC_TOTAL_LO, REG_R_CYC_TOTAL_HI);
    st->cyc_core   = read_cycles(hw, REG_R_CYC_CORE_LO,  REG_R_CYC_CORE_HI);
    st->cyc_reduce = read_cycles(hw, REG_R_CYC_RED_LO,   REG_R_CYC_RED_HI);
    st->t_in_us    = (t1 - t0) * 1e6;
    st->t_comp_us  = (t2 - t1) * 1e6;
    st->t_out_us   = (t3 - t2) * 1e6;
}


/* ================================================================
 * 11. Software check (same formula, computed on the CPU)
 * ================================================================ */

static void ref_mul(const U64 a[SIZE], const U64 b[SIZE], U64 out[SIZE])
{
    static U64 c[2 * SIZE + 1];
    memset(c, 0, sizeof c);
    for (int i = 0; i < SIZE; i++)
        for (int j = 0; j < SIZE; j++)
            for (int k = 0; k < 64; k++)
                if ((b[j] >> k) & 1u) {
                    c[i + j] ^= a[i] << k;
                    if (k) c[i + j + 1] ^= a[i] >> (64 - k);
                }
    const int q = N_BITS / 64, r = N_BITS % 64;
    for (int i = 0; i < SIZE; i++)
        out[i] = c[i] ^ (r ? ((c[i + q] >> r) | (c[i + q + 1] << (64 - r))) : c[i + q]);
    out[SIZE - 1] &= LAST_MASK;
}


/* ================================================================
 * 12. Main program
 * ================================================================ */

/* Repeat START/DONE n times on the data already in bank A/B (same result in bank O).
 * Returns the shortest and the median compute time in us (shortest = least OS noise). */
static int cmp_double(const void *x, const void *y)
{
    double a = *(const double *)x, b = *(const double *)y;
    return (a > b) - (a < b);
}

static void repeat_compute(struct hw_context *hw, int n, double *t_min_us, double *t_med_us)
{
    double *t = malloc((size_t)n * sizeof *t);
    if (t == NULL) fail("out of memory");
    for (int k = 0; k < n; ++k) {
        double t0 = time_seconds();
        reg_write32(hw->pio, REG_W_START, 1u);
        for (;;) {
            U32 s = reg_read32(hw->pio, REG_R_STATUS);
            if ((s & (STATUS_BUSY | STATUS_DONE)) == STATUS_DONE) break;
            if (time_seconds() - t0 > TIMEOUT_SECONDS) fail("VectMul did not finish (repeat)");
        }
        t[k] = (time_seconds() - t0) * 1e6;
    }
    qsort(t, (size_t)n, sizeof *t, cmp_double);
    *t_min_us = t[0];
    *t_med_us = t[n / 2];
    free(t);
}

int main(int argc, char **argv)
{
    static U64 a[SIZE], b[SIZE], c[SIZE], ref[SIZE];
    const char *file_a = (argc > 1) ? argv[1] : "A.hex";
    const char *file_b = (argc > 2) ? argv[2] : "B.hex";
    const char *file_c = (argc > 3) ? argv[3] : "C.hex";
    int repeat = (argc > 4) ? atoi(argv[4]) : 100;            /* runs for the clock check */
    if (repeat < 1) repeat = 1;
    struct hw_context hw;
    struct run_stats st;

    int clk_measured;
    double clk_mhz = pl_clock_mhz(&clk_measured);

    char model[128];
    board_model(model, sizeof model);
    printf("Board         : %s\n", model);
    printf("%s: n = %d, SIZE = %d words, REM = %d bits, GDMA ch%d\n",
           HQC_NAME, N_BITS, SIZE, REM, ZDMA_CH);
    if (clk_measured && (clk_mhz < PL_CLK_MHZ_DEFAULT - 1.0 || clk_mhz > PL_CLK_MHZ_DEFAULT + 1.0))
        fprintf(stderr, "[WARN] pl_clk0 = %.3f MHz (design built for %.0f MHz)\n",
                clk_mhz, PL_CLK_MHZ_DEFAULT);

    /* 1. Input A, B (generate random if the file does not exist). */
    srand((unsigned)time(NULL));
    if (read_poly(file_a, a)) { random_poly(a); write_poly(file_a, a); printf("[INFO] %s not found: random A saved\n", file_a); }
    if (read_poly(file_b, b)) { random_poly(b); write_poly(file_b, b); printf("[INFO] %s not found: random B saved\n", file_b); }

    /* 2. Open hardware and check that the bitstream is this HQC level. */
    hw_open(&hw);
    U32 hw_size = reg_read32(hw.pio, REG_R_SIZE);
    U32 hw_rem  = reg_read32(hw.pio, REG_R_REM);
    if (hw_size != SIZE || hw_rem != REM) {
        fprintf(stderr, "[ERROR] Bitstream: SIZE = %u, REM = %u. Load the %s bitstream.\n",
                hw_size, hw_rem, HQC_NAME);
        hw_close(&hw);
        return EXIT_FAILURE;
    }
    if (reg_read32(hw.pio, REG_R_STATUS) & STATUS_BUSY)
        fail("VectMul is busy");

    /* 3. Compute C on the hardware. */
    dma_init(hw.dma);
    vectmul_multiply(&hw, a, b, c, &st);

    /* 4. Output C. */
    write_poly(file_c, c);
    print_poly("A", a);
    print_poly("B", b);
    print_poly("C = A * B mod (x^n - 1)", c);

    /* 5. Check with the CPU and report. */
    ref_mul(a, b, ref);
    int errors = 0;
    for (int i = 0; i < SIZE; ++i)
        if (c[i] != ref[i]) errors++;

    printf("\nInput         : %s, %s\n", file_a, file_b);
    printf("Output        : %s\n", file_c);
    printf("Check         : %s (%d wrong words)\n", errors ? "FAIL" : "PASS", errors);
    printf("PL clock      : %.3f MHz (%s)\n", clk_mhz,
           clk_measured == 2 ? "set by pl_clk" :
           clk_measured == 1 ? "read from pl0_ref" : "default, pl0_ref not readable");
    printf("Cycles        : total %" PRIu64 ", core %" PRIu64 ", reduce %" PRIu64 "\n",
           st.cyc_total, st.cyc_core, st.cyc_reduce);
    printf("HW time       : %.2f us (cycles / clock)\n", st.cyc_total / clk_mhz);
    printf("Measured time : DMA in %.2f us | compute %.2f us | DMA out %.2f us | total %.2f us\n",
           st.t_in_us, st.t_comp_us, st.t_out_us, st.t_in_us + st.t_comp_us + st.t_out_us);

    /* 6. Clock check: cycles counted by the PL / time measured by the CPU. */
    double t_min, t_med;
    repeat_compute(&hw, repeat, &t_min, &t_med);
    U64 cyc_rep = read_cycles(&hw, REG_R_CYC_TOTAL_LO, REG_R_CYC_TOTAL_HI);
    printf("Clock check   : %d runs, compute min %.2f us, median %.2f us\n", repeat, t_min, t_med);
    printf("Measured clk  : %.2f MHz (cycles / min time, lower bound: includes poll overhead)\n",
           (double)cyc_rep / t_min);
    printf("FIT %" PRIu64 " %.3f\n", cyc_rep, t_min);          /* parsed by run_all.sh */
    if (cyc_rep != st.cyc_total)
        printf("[WARN] cycles changed between runs: %" PRIu64 " vs %" PRIu64 "\n", cyc_rep, st.cyc_total);

    hw_close(&hw);
    return errors ? EXIT_FAILURE : EXIT_SUCCESS;
}

/*
 * HP 63 / 302 / 123 / 803 Cartridge Waveform Generator for DIYPrinter (ESP32-S3)
 *
 * Nozzle lookup tables and waveform templates are based on Spritetm/printercart_simple:
 * ----------------------------------------------------------------------------
 * "THE BEER-WARE LICENSE" (Revision 42):
 * Jeroen Domburg <jeroen@spritesmods.com> wrote the original waveform generator.
 * ----------------------------------------------------------------------------
 */

#include "hp63_waveform.h"
#include <string.h>

// Template bit definitions (Spritetm original bit order)
#define TP_BIT_TOGGLE1  (1U << 0)
#define TP_BIT_TOGGLE2  (1U << 1)
#define TP_S2           (1U << 4)
#define TP_S4           (1U << 5)
#define TP_S1           (1U << 6)
#define TP_S5           (1U << 7)
#define TP_DCLK         (1U << 8)
#define TP_S3           (1U << 9)
#define TP_F3           (1U << 10)
#define TP_F5           (1U << 11)
#define TP_CSYNC_LAST   (1U << 14)
#define TP_CSYNC_NORM   (1U << 15)

#define RAW_D1          (1U << 0)
#define RAW_D2          (1U << 1)
#define RAW_D3          (1U << 2)
#define RAW_CSYNC       (1U << 3)
#define RAW_S2          (1U << 4)
#define RAW_S4          (1U << 5)
#define RAW_S1          (1U << 6)
#define RAW_S5          (1U << 7)
#define RAW_DCLK        (1U << 8)
#define RAW_S3          (1U << 9)
#define RAW_F3          (1U << 10)
#define RAW_F5          (1U << 11)

static const uint16_t kTplColorA[HP63_TEMPLATE_LEN] = {
    0x0000, 0xc001, 0xc101, 0xc142, 0x0042, 0x4001, 0x4101, 0x4112, 0x0012,
    0x4001, 0x4101, 0x4302, 0x0602, 0x4401, 0x4501, 0x4522, 0x0422, 0x0402,
    0x4000, 0x4000, 0x4080, 0x0880, 0x0800, 0x0800, 0x0800, 0x0800, 0x0800
};

static const uint16_t kTplColorB[HP63_TEMPLATE_LEN] = {
    0x0000, 0xc000, 0xc101, 0xc141, 0x0042, 0x0002, 0x4101, 0x4111, 0x0012,
    0x4002, 0x4101, 0x4301, 0x0602, 0x4402, 0x4501, 0x4521, 0x0422, 0x0402,
    0x4000, 0x4000, 0x4080, 0x0880, 0x0800, 0x0800, 0x0800, 0x0800, 0x0800
};

static const uint16_t kTplBlackA[HP63_TEMPLATE_LEN] = {
    0x0000, 0xc001, 0xc101, 0xc142, 0x0042, 0xc001, 0xc101, 0xc112, 0x0012,
    0x4001, 0x4101, 0x4302, 0x0602, 0x0401, 0x0501, 0x0522, 0x0422, 0x0402,
    0x4000, 0x4000, 0x4080, 0x0880, 0x0800, 0x0800, 0x0800, 0x0800, 0x0800
};

static const uint16_t kTplBlackB[HP63_TEMPLATE_LEN] = {
    0x0000, 0xc000, 0xc101, 0xc141, 0x0042, 0x0002, 0xc101, 0xc111, 0x0012,
    0x4002, 0x4101, 0x4301, 0x0602, 0x0402, 0x0501, 0x0521, 0x0422, 0x0402,
    0x4002, 0x4000, 0x4080, 0x0880, 0x0800, 0x0800, 0x0800, 0x0800, 0x0800
};

typedef struct {
    int c;
    int bit;
    int order;
} bw_nozinfo_t;

static const bw_nozinfo_t kBlackNozInfo[24] = {
    {2, 0, 1}, {2, 1, 1}, {1, 0, 1}, {1, 1, 1},
    {0, 0, 1}, {0, 1, 1}, {2, 4, 1}, {2, 5, 1},
    {1, 4, 1}, {1, 5, 1}, {0, 4, 1}, {0, 5, 1},
    {2, 2, 0}, {2, 3, 0}, {1, 2, 0}, {1, 3, 0},
    {0, 2, 0}, {0, 3, 0}, {2, 6, 0}, {2, 7, 0},
    {1, 6, 0}, {1, 7, 0}, {0, 6, 0}, {0, 7, 0}
};

static inline uint16_t remap_to_gpio_bus(uint16_t raw) {
    uint16_t out = 0;
    if (raw & RAW_D1)    out |= BUS_BIT_D1;
    if (raw & RAW_D2)    out |= BUS_BIT_D2;
    if (raw & RAW_D3)    out |= BUS_BIT_D3;
    if (raw & RAW_CSYNC) out |= BUS_BIT_CSYNC;
    if (raw & RAW_S1)    out |= BUS_BIT_S1;
    if (raw & RAW_S2)    out |= BUS_BIT_S2;
    if (raw & RAW_S3)    out |= BUS_BIT_S3;
    if (raw & RAW_S4)    out |= BUS_BIT_S4;
    if (raw & RAW_S5)    out |= BUS_BIT_S5;
    if (raw & RAW_DCLK)  out |= BUS_BIT_DCLK;
    if (raw & RAW_F3)    out |= BUS_BIT_F3;
    if (raw & RAW_F5)    out |= BUS_BIT_F5;
    return out;
}

void hp63_clear_nozzles(uint8_t *nozdata) {
    memset(nozdata, 0, HP63_NOZDATA_SZ);
}

void hp63_fire_nozzle_color(uint8_t *nozdata, int p, int color) {
    static const int bo[3][14] = {
        { 8, 13,  4,  9,  0,  5, 10,  1,  6, 11,  2,  7, 12,  3},
        {11,  2,  7, 12,  3,  8, 13,  4,  9,  0,  5, 10,  1,  6},
        { 0,  5, 10,  1,  6, 11,  2,  7, 12,  3,  8, 13,  4,  9}
    };
    if (color < 0 || color > 2) return;
    if (p < 0 || p >= (8 * 14)) return;
    int byteno = bo[color][p % 14];
    int bitno  = p / 14;
    nozdata[byteno + (14 * color)] |= (uint8_t)(1U << bitno);
}

void hp63_fire_nozzle_black(uint8_t *nozdata, int p, int row) {
    if (p < 0 || p >= HP63_BLACK_NOZZLES_PER_ROW) return;
    if (row) p += HP63_BLACK_NOZZLES_PER_ROW;
    int j = p / 14;
    int k = 13 - (p % 14);
    if (j < 0 || j >= 24) return;

    static const int bo[2][14] = {
        { 4, 12, 10,  2,  8,  0,  6, 13,  7,  1,  9,  3, 11,  5},
        {13,  7,  1,  9,  3, 11,  5,  4, 12, 10,  2,  8,  0,  6}
    };
    nozdata[kBlackNozInfo[j].c * 14 + bo[kBlackNozInfo[j].order][k]] |= (uint8_t)(1U << kBlackNozInfo[j].bit);
}

int hp63_generate_frame(uint16_t *out_words, hp63_waveform_mode_t mode, const uint8_t *nozdata) {
    const uint16_t *tp = kTplBlackB;
    switch (mode) {
        case HP63_MODE_BLACK_A: tp = kTplBlackA; break;
        case HP63_MODE_BLACK_B: tp = kTplBlackB; break;
        case HP63_MODE_COLOR_A: tp = kTplColorA; break;
        case HP63_MODE_COLOR_B: tp = kTplColorB; break;
    }

    const uint8_t *d1data = &nozdata[0];
    const uint8_t *d2data = &nozdata[14];
    const uint8_t *d3data = &nozdata[28];

    bool is_empty = true;
    for (int i = 0; i < HP63_NOZDATA_SZ; i++) {
        if (nozdata[i] != 0) {
            is_empty = false;
            break;
        }
    }

    int p = 0;
    for (int j = 0; j < HP63_PACKETS; j++) {
        uint8_t bit = 0;
        uint16_t ov = 0;

        uint16_t mask = 0xFFFF;
        mask &= ~(RAW_CSYNC | RAW_D1 | RAW_D2 | RAW_D3);

        uint8_t power = (uint8_t)(d1data[j] | d2data[j] | d3data[j]);
        if ((power & 0x0F) == 0x00) mask &= ~RAW_F3;
        if ((power & 0xF0) == 0x00) mask &= ~RAW_F5;

        uint16_t csync_sel = (j == (HP63_PACKETS - 1)) ? TP_CSYNC_LAST : TP_CSYNC_NORM;

        for (int i = 0; i < HP63_TEMPLATE_LEN; i++) {
            if (is_empty) {
                out_words[p++] = 0;
                continue;
            }
            uint16_t v = tp[i];
            uint16_t toggle = v & (TP_BIT_TOGGLE1 | TP_BIT_TOGGLE2);
            if (toggle != ov) {
                bit = (bit == 0) ? 1 : (uint8_t)(bit << 1);
                ov = toggle;
            }

            v &= mask;
            if (toggle) {
                // Active-LOW data lines on HP 63/302/123 (0V = fire, 9V = off)
                if (!(d1data[j] & bit)) v |= RAW_D1;
                if (!(d2data[j] & bit)) v |= RAW_D2;
                if (!(d3data[j] & bit)) v |= RAW_D3;
            }
            if (tp[i] & csync_sel) {
                v |= RAW_CSYNC;
            }
            out_words[p++] = remap_to_gpio_bus(v);
        }

        // Explicitly drive all lines LOW during inter-packet idle gap
        for (int k = 0; k < HP63_IDLE_TICKS; k++) {
            out_words[p++] = 0;
        }
    }
    return p;
}

const char *hp63_mode_name(hp63_waveform_mode_t mode) {
    switch (mode) {
        case HP63_MODE_BLACK_A: return "BLACK_A";
        case HP63_MODE_BLACK_B: return "BLACK_B";
        case HP63_MODE_COLOR_A: return "COLOR_A";
        case HP63_MODE_COLOR_B: return "COLOR_B";
        default: return "UNKNOWN";
    }
}

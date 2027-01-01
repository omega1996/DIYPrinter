#pragma once

#include <stdint.h>
#include <stddef.h>

// HP 63 / 302 / 123 / 803 Cartridge Waveform Generator
// Waveform tables & nozzle mapping derived from Spritetm/printercart_simple
// (Jeroen Domburg, BEER-WARE License rev 42) and PrintSpiderLib (Apache 2.0).

#define HP63_NOZDATA_SZ            (14 * 3)
#define HP63_PACKETS               14
#define HP63_TEMPLATE_LEN          27
#define HP63_IDLE_TICKS            8
#define HP63_FRAME_WORDS           (HP63_PACKETS * (HP63_TEMPLATE_LEN + HP63_IDLE_TICKS)) // 490 words

#define HP63_COLOR_C               0
#define HP63_COLOR_M               1
#define HP63_COLOR_Y               2

#define HP63_COLOR_NOZZLES_PER_ROW 84
#define HP63_BLACK_NOZZLES_PER_ROW 168

// Bit positions in our GPIO-aligned 12-bit bus (shifted left by 4 onto GPIO4..GPIO15)
#define BUS_BIT_D1                 (1U << 0)   // GPIO4  (9V)
#define BUS_BIT_D2                 (1U << 1)   // GPIO5  (9V)
#define BUS_BIT_D3                 (1U << 2)   // GPIO6  (9V)
#define BUS_BIT_CSYNC              (1U << 3)   // GPIO7  (9V)
#define BUS_BIT_S1                 (1U << 4)   // GPIO8  (16V)
#define BUS_BIT_S2                 (1U << 5)   // GPIO9  (16V)
#define BUS_BIT_S3                 (1U << 6)   // GPIO10 (16V)
#define BUS_BIT_S4                 (1U << 7)   // GPIO11 (16V)
#define BUS_BIT_S5                 (1U << 8)   // GPIO12 (16V)
#define BUS_BIT_DCLK               (1U << 9)   // GPIO13 (16V)
#define BUS_BIT_F3                 (1U << 10)  // GPIO14 (16V PWRA)
#define BUS_BIT_F5                 (1U << 11)  // GPIO15 (16V PWRB)

enum hp63_waveform_mode_t {
    HP63_MODE_BLACK_B = 0, // Recommended default for newer HP 63/302/123 black cartridges
    HP63_MODE_BLACK_A,     // Older black cartridge variant
    HP63_MODE_COLOR_B,     // Recommended default for HP 63/302/123 tri-color cartridges
    HP63_MODE_COLOR_A      // Older tri-color cartridge variant
};

void hp63_clear_nozzles(uint8_t *nozdata);
void hp63_fire_nozzle_black(uint8_t *nozdata, int nozzle_idx, int row);
void hp63_fire_nozzle_color(uint8_t *nozdata, int nozzle_idx, int color);

// Generates a 490-word GPIO-aligned frame (bits 0..11 map directly to GPIO4..GPIO15).
// Returns number of words written (always HP63_FRAME_WORDS).
int hp63_generate_frame(uint16_t *out_words, hp63_waveform_mode_t mode, const uint8_t *nozdata);
const char *hp63_mode_name(hp63_waveform_mode_t mode);

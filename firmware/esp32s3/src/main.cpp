/*
 * DIYPrinter — Stage 0 Benchtop Oscilloscope & HP 123/302/63 Cartridge Tester
 * Target: ESP32-S3-WROOM-1 (N16R8 / 4d_systems_esp32s3_gen4_r8n16)
 *
 * SAFETY:
 * - On boot, ALL cartridge pins (GPIO4..15) and PWR_16V_EN (GPIO16) are driven LOW.
 * - Step tick is hard-clamped to 250..1200 ns (firing pulse F3/F5 = 6 ticks = 1.5..7.2 us).
 * - Always verify 9V / 16V levels and pulse widths on an oscilloscope BEFORE inserting a cartridge!
 */

#include <Arduino.h>
#include <soc/gpio_struct.h>
#include "hp63_waveform.h"

static constexpr int PIN_BUS_BASE   = 4;   // GPIO4..GPIO15 (12 contiguous pins in GPIO.out)
static constexpr int PIN_PWR_16V_EN = 16;  // Master 16V rail enable (HIGH = armed)
static constexpr uint32_t CART_BUS_MASK = (0x0FFFUL << PIN_BUS_BASE);

static constexpr uint32_t MIN_TICK_NS = 250;
static constexpr uint32_t MAX_TICK_NS = 1200; // Hard safety cap: 6 * 1200 ns = 7.2 us (< 10 us limit)

static hp63_waveform_mode_t g_mode = HP63_MODE_BLACK_B;
static uint32_t g_tick_ns = 300; // Default 300 ns (3.33 MHz -> 1.8 us F3/F5 firing pulse)
static bool g_armed = false;

static uint8_t g_nozdata[HP63_NOZDATA_SZ];
static uint16_t g_frame[HP63_FRAME_WORDS];
static portMUX_TYPE g_tx_mux = portMUX_INITIALIZER_UNLOCKED;

static inline void bus_all_low() {
    GPIO.out_w1tc = CART_BUS_MASK;
}

static void set_armed(bool arm) {
    bus_all_low();
    g_armed = arm;
    digitalWrite(PIN_PWR_16V_EN, arm ? HIGH : LOW);
    Serial.printf("[SAFETY] PWR_16V_EN (GPIO%d) = %s\n", PIN_PWR_16V_EN, arm ? "ARMED (HIGH)" : "DISARMED (LOW)");
}

// Cycle-accurate parallel 12-bit frame output on GPIO4..GPIO15 (~147 us at 300 ns/tick)
static void IRAM_ATTR transmit_frame_atomic(const uint16_t *words, int count, uint32_t tick_ns) {
    const uint32_t cpu_mhz = getCpuFrequencyMhz(); // 240 MHz on ESP32-S3
    uint32_t cycles_per_tick = (tick_ns * cpu_mhz) / 1000U;
    if (cycles_per_tick < 20) cycles_per_tick = 20;

    portENTER_CRITICAL(&g_tx_mux);
    uint32_t base_out = GPIO.out & ~CART_BUS_MASK;
    uint32_t target = ESP.getCycleCount();

    for (int i = 0; i < count; i++) {
        GPIO.out = base_out | (((uint32_t)(words[i] & 0x0FFFU)) << PIN_BUS_BASE);
        target += cycles_per_tick;
        while ((int32_t)(ESP.getCycleCount() - target) < 0) {
            // busy-wait for exact sub-microsecond tick
        }
    }

    // Guarantee all lines return LOW before leaving critical section
    GPIO.out = base_out;
    portEXIT_CRITICAL(&g_tx_mux);
}

static void build_test_pattern(const String &pattern, uint32_t step_idx) {
    hp63_clear_nozzles(g_nozdata);
    bool is_color = (g_mode == HP63_MODE_COLOR_A || g_mode == HP63_MODE_COLOR_B);

    if (is_color) {
        for (int n = 0; n < HP63_COLOR_NOZZLES_PER_ROW; n++) {
            bool fire = false;
            if (pattern == "all") {
                fire = ((n + step_idx) % 2 == 0); // 50% dither to avoid 16V rail droop
            } else if (pattern == "stripes") {
                fire = ((n / 8) % 2 == 0);
            } else if (pattern == "checker") {
                fire = (((n / 6) + (step_idx / 8)) % 2 == 0);
            } else if (pattern == "bars") {
                fire = ((step_idx % 20) < 10) && (n % 2 == 0);
            }
            if (fire) {
                hp63_fire_nozzle_color(g_nozdata, n, HP63_COLOR_C);
                hp63_fire_nozzle_color(g_nozdata, n, HP63_COLOR_M);
                hp63_fire_nozzle_color(g_nozdata, n, HP63_COLOR_Y);
            }
        }
    } else {
        for (int n = 2; n < HP63_BLACK_NOZZLES_PER_ROW - 2; n++) {
            bool fire = false;
            if (pattern == "all") {
                fire = ((n + step_idx) % 2 == 0);
            } else if (pattern == "stripes") {
                fire = ((n / 12) % 2 == 0) && ((n + step_idx) % 2 == 0);
            } else if (pattern == "checker") {
                fire = (((n / 12) + (step_idx / 12)) % 2 == 0) && ((n + step_idx) % 2 == 0);
            } else if (pattern == "bars") {
                fire = ((step_idx % 24) < 12) && ((n % 3) == 0);
            }
            if (fire) {
                hp63_fire_nozzle_black(g_nozdata, n, 0);
                hp63_fire_nozzle_black(g_nozdata, n, 1);
            }
        }
    }
}

static void print_status() {
    float f_pulse_us = (6.0f * g_tick_ns) / 1000.0f;
    float frame_us   = (HP63_FRAME_WORDS * g_tick_ns) / 1000.0f;
    Serial.println(F("\n=== DIYPrinter Stage 0 — HP 123/302/63 Tester ==="));
    Serial.printf("Board CPU: %u MHz | Mode: %s | Armed: %s\n",
                  getCpuFrequencyMhz(), hp63_mode_name(g_mode), g_armed ? "YES" : "NO (SAFE)");
    Serial.printf("Tick: %lu ns | F3/F5 Pulse Width: %.2f us | Frame Duration: %.1f us\n",
                  (unsigned long)g_tick_ns, f_pulse_us, frame_us);
    Serial.println(F("Pinout (ESP32-S3 -> Cartridge Driver v0.1):"));
    Serial.println(F("  GPIO4=D1(9V)   GPIO5=D2(9V)    GPIO6=D3(9V)   GPIO7=CSYNC(9V)"));
    Serial.println(F("  GPIO8=S1(16V)  GPIO9=S2(16V)   GPIO10=S3(16V) GPIO11=S4(16V)"));
    Serial.println(F("  GPIO12=S5(16V) GPIO13=DCLK(16V) GPIO14=F3(16V) GPIO15=F5(16V)"));
    Serial.println(F("  GPIO16=PWR_16V_EN"));
}

static void print_help() {
    Serial.println(F("\nCommands:"));
    Serial.println(F("  status                         - Show current config & pinout"));
    Serial.println(F("  mode <black_b|black_a|color_b|color_a> - Select cartridge waveform"));
    Serial.println(F("  tick <250..1200>               - Set step tick in ns (default 300 -> 1.8us fire)"));
    Serial.println(F("  pin <d1|d2|d3|csync|s1..s5|dclk|f3|f5> - Safe single-pin scope test (any key stops)"));
    Serial.println(F("  scope [ms_period]              - Continuous test frames for oscilloscope (default 5ms)"));
    Serial.println(F("  arm / disarm                   - Enable/disable PWR_16V_EN (GPIO16)"));
    Serial.println(F("  swipe <stripes|checker|bars|all> [ms] - Hand-swipe ink test (requires arm!)"));
}

static int pin_name_to_bit(const String &name, bool &is_power_pin) {
    is_power_pin = false;
    if (name == "d1")    return 0;
    if (name == "d2")    return 1;
    if (name == "d3")    return 2;
    if (name == "csync") return 3;
    if (name == "s1")    return 4;
    if (name == "s2")    return 5;
    if (name == "s3")    return 6;
    if (name == "s4")    return 7;
    if (name == "s5")    return 8;
    if (name == "dclk")  return 9;
    if (name == "f3" || name == "pwra") { is_power_pin = true; return 10; }
    if (name == "f5" || name == "pwrb") { is_power_pin = true; return 11; }
    return -1;
}

static void run_single_pin_test(const String &name) {
    bool is_power = false;
    int bit = pin_name_to_bit(name, is_power);
    if (bit < 0) {
        Serial.println(F("[ERR] Unknown pin. Use: d1,d2,d3,csync,s1,s2,s3,s4,s5,dclk,f3,f5"));
        return;
    }

    int gpio = PIN_BUS_BASE + bit;
    uint32_t mask = (1UL << gpio);
    bus_all_low();

    if (is_power) {
        Serial.printf("[SCOPE] Pulsing %s (GPIO%d): SAFE 2.0 us pulse every 1000 us (1 kHz). Press any key to stop.\n",
                      name.c_str(), gpio);
        const uint32_t pulse_cycles = 2U * getCpuFrequencyMhz(); // exactly 2.0 us
        while (!Serial.available()) {
            portENTER_CRITICAL(&g_tx_mux);
            GPIO.out_w1ts = mask;
            uint32_t start = ESP.getCycleCount();
            while ((uint32_t)(ESP.getCycleCount() - start) < pulse_cycles) {}
            GPIO.out_w1tc = mask;
            portEXIT_CRITICAL(&g_tx_mux);
            delayMicroseconds(1000);
        }
    } else {
        Serial.printf("[SCOPE] Toggling %s (GPIO%d) at 10 kHz (50%% duty). Press any key to stop.\n",
                      name.c_str(), gpio);
        while (!Serial.available()) {
            GPIO.out_w1ts = mask;
            delayMicroseconds(50);
            GPIO.out_w1tc = mask;
            delayMicroseconds(50);
        }
    }

    bus_all_low();
    while (Serial.available()) Serial.read();
    Serial.println(F("[SCOPE] Stopped. All lines LOW."));
}

static void run_scope_frames(uint32_t period_ms) {
    if (period_ms < 2) period_ms = 2;
    build_test_pattern("stripes", 0);
    int nwords = hp63_generate_frame(g_frame, g_mode, g_nozdata);

    Serial.printf("[SCOPE] Sending %s frame (%d words, tick=%lu ns, F3/F5=%.2f us) every %lu ms.\n",
                  hp63_mode_name(g_mode), nwords, (unsigned long)g_tick_ns,
                  (6.0f * g_tick_ns) / 1000.0f, (unsigned long)period_ms);
    Serial.println(F("        Trigger oscilloscope on CSYNC (GPIO7) or F3 (GPIO14). Press any key to stop."));

    while (!Serial.available()) {
        transmit_frame_atomic(g_frame, nwords, g_tick_ns);
        delay(period_ms);
    }

    bus_all_low();
    while (Serial.available()) Serial.read();
    Serial.println(F("[SCOPE] Stopped. All lines LOW."));
}

static void run_swipe_test(const String &pattern, uint32_t duration_ms) {
    if (!g_armed) {
        Serial.println(F("[BLOCKED] Not armed! Verify waveforms on scope first, then type 'arm'."));
        return;
    }
    if (duration_ms > 10000) duration_ms = 10000;
    Serial.printf("[SWIPE] Firing pattern '%s' (%s) for %lu ms at 500 Hz (~2 ms/row)...\n",
                  pattern.c_str(), hp63_mode_name(g_mode), (unsigned long)duration_ms);

    uint32_t t0 = millis();
    uint32_t step = 0;
    while ((millis() - t0) < duration_ms && !Serial.available()) {
        build_test_pattern(pattern, step++);
        int nwords = hp63_generate_frame(g_frame, g_mode, g_nozdata);
        transmit_frame_atomic(g_frame, nwords, g_tick_ns);
        delay(2);
    }

    bus_all_low();
    while (Serial.available()) Serial.read();
    Serial.printf("[SWIPE] Done (%lu rows fired). All lines LOW.\n", (unsigned long)step);
}

static void handle_command(String line) {
    line.trim();
    line.toLowerCase();
    if (line.isEmpty()) return;

    int sp1 = line.indexOf(' ');
    String cmd = (sp1 < 0) ? line : line.substring(0, sp1);
    String rest = (sp1 < 0) ? "" : line.substring(sp1 + 1);
    rest.trim();

    if (cmd == "help" || cmd == "?") {
        print_help();
    } else if (cmd == "status") {
        print_status();
    } else if (cmd == "mode") {
        if (rest == "black_b")      g_mode = HP63_MODE_BLACK_B;
        else if (rest == "black_a") g_mode = HP63_MODE_BLACK_A;
        else if (rest == "color_b") g_mode = HP63_MODE_COLOR_B;
        else if (rest == "color_a") g_mode = HP63_MODE_COLOR_A;
        else { Serial.println(F("[ERR] Use: black_b | black_a | color_b | color_a")); return; }
        Serial.printf("[OK] Mode = %s\n", hp63_mode_name(g_mode));
    } else if (cmd == "tick") {
        long val = rest.toInt();
        if (val < (long)MIN_TICK_NS || val > (long)MAX_TICK_NS) {
            Serial.printf("[ERR] Tick must be %lu..%lu ns (safety clamp)\n",
                          (unsigned long)MIN_TICK_NS, (unsigned long)MAX_TICK_NS);
            return;
        }
        g_tick_ns = (uint32_t)val;
        Serial.printf("[OK] Tick = %lu ns -> F3/F5 firing pulse = %.2f us\n",
                      (unsigned long)g_tick_ns, (6.0f * g_tick_ns) / 1000.0f);
    } else if (cmd == "pin") {
        run_single_pin_test(rest);
    } else if (cmd == "scope") {
        uint32_t period = rest.isEmpty() ? 5 : (uint32_t)rest.toInt();
        run_scope_frames(period);
    } else if (cmd == "arm") {
        set_armed(true);
    } else if (cmd == "disarm") {
        set_armed(false);
    } else if (cmd == "swipe") {
        int sp2 = rest.indexOf(' ');
        String pat = (sp2 < 0) ? rest : rest.substring(0, sp2);
        uint32_t ms = (sp2 < 0) ? 2000 : (uint32_t)rest.substring(sp2 + 1).toInt();
        if (pat.isEmpty()) pat = "stripes";
        if (ms == 0) ms = 2000;
        run_swipe_test(pat, ms);
    } else {
        Serial.printf("[ERR] Unknown command '%s'. Type 'help'.\n", cmd.c_str());
    }
}

void setup() {
    // 1. Force ALL outputs LOW immediately before anything else!
    pinMode(PIN_PWR_16V_EN, OUTPUT);
    digitalWrite(PIN_PWR_16V_EN, LOW);

    for (int i = 0; i < 12; i++) {
        pinMode(PIN_BUS_BASE + i, OUTPUT);
        digitalWrite(PIN_BUS_BASE + i, LOW);
    }
    bus_all_low();

    Serial.begin(115200);
    delay(600);
    print_status();
    print_help();
    Serial.print(F("\n> "));
}

void loop() {
    static String input_buf;
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (!input_buf.isEmpty()) {
                Serial.println();
                handle_command(input_buf);
                input_buf = "";
                Serial.print(F("\n> "));
            }
        } else {
            Serial.print(c);
            input_buf += c;
        }
    }
}

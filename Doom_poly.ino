#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

// F_CPU = 9.6 МГц (LFUSE = 0x7A), выход PB0 (OC0A)
// Fast PWM ~37.5 кГц, DDS ~18.75 кГц (деление на 2)

const uint16_t steps_tab[] PROGMEM = {
    0,
    288, 305, 323, 343, 363, 385, 408, 432, 457, 485, 513, 544, // 1..12: E2..D#3
    576, 610, 647, 685, 726, 769, 815, 863, 915, 969, 1027, 1088 // 13..24: E3..D#4
};

volatile uint16_t acc[3];
volatile uint16_t step[3];
volatile uint8_t  vol[4];
volatile uint8_t  noise_on;
volatile uint16_t lfsr = 0xACE1;

volatile uint8_t  div2;
volatile uint8_t  env_cnt;
volatile uint16_t tempo_cnt;
volatile uint8_t  tick_flag;

ISR(TIM0_OVF_vect) {
    if (++div2 < 2) return;
    div2 = 0;

    acc[0] += step[0];
    acc[1] += step[1];
    acc[2] += step[2];

    int16_t s0 = ((int16_t)(acc[0] >> 12) - 8) * (int16_t)vol[0];
    int16_t s1 = ((acc[1] & 0x8000) ? 4 : -4) * (int16_t)vol[1];
    int16_t s2 = ((acc[2] & 0x8000) ? 4 : -4) * (int16_t)vol[2];

    int16_t s3 = 0;
    if (noise_on && vol[3]) {
        uint8_t lsb = lfsr & 1;
        lfsr >>= 1;
        if (lsb) lfsr ^= 0xB400;
        s3 = ((lfsr & 1) ? 4 : -4) * (int16_t)vol[3];
    }

    OCR0A = (uint8_t)(((s0 + s1 + s2 + s3) >> 2) + 128);

    if (++env_cnt == 0) {
        if (vol[0]) vol[0]--;
        if (vol[1] && (acc[0] & 0x0100)) vol[1]--;
        if (vol[2] && (acc[1] & 0x0100)) vol[2]--;
        if (vol[3]) vol[3]--;
    }

    if (++tempo_cnt >= 1930) {
        tempo_cnt = 0;
        tick_flag = 1;
    }
}

// 32 шага (2 такта по 1/16): {бас, квинта, лид, ударный}
// 0 = пауза/глушение, 0xFF = тянуть, 254 = шум
// Ноты: 1=E2, 4=G2, 6=A2, 8=B2, 11=D3, 13=E3, 15=F#3, 16=G3, 17=G#3, 18=A3, 19=A#3, 20=B3, 21=C4, 23=D4
const uint8_t pattern_e1m1[32][4] PROGMEM = {
    // Такт 1: рубленый пульс E2+B2 и главный нисходящий ход лида
    { 1,  8, 13, 254},
    { 1,  0,  0,   0},
    { 1,  8, 23,   0},
    { 0,  0,  0,   0},
    { 1,  8, 21, 254},
    { 1,  0,  0,   0},
    { 1,  8, 19,   0},
    { 0,  0,  0,   0},
    { 1,  8, 17, 254},
    { 1,  0,  0,   0},
    { 1,  8, 18,   0},
    { 0,  0, 19,   0},
    { 1,  8, 13, 254},
    { 1,  0, 23,   0},
    { 1,  8, 21, 254},
    { 0,  0,  0,   0},

    // Такт 2: плотный подъём с квинтовыми сдвигами и разворот на повтор
    { 1,  8, 19, 254},
    { 1,  0,  0,   0},
    { 1,  8, 18,   0},
    { 0,  0, 16,   0},
    { 4, 11, 18, 254},
    { 4,  0, 19,   0},
    { 6, 13, 20, 254},
    { 0,  0, 19,   0},
    { 1,  8, 18, 254},
    { 1,  0, 16,   0},
    { 1,  8, 15,   0},
    { 0,  0, 16,   0},
    { 1,  8, 13, 254},
    { 0,  0, 16,   0},
    { 1,  8, 18, 254},
    { 0,  0, 19,   0}
};

static const uint8_t init_vol[4] PROGMEM = { 8, 5, 7, 6 };

int main(void) {
    DDRB |= (1 << PB0);
    TCCR0A = (1 << COM0A1) | (1 << WGM01) | (1 << WGM00);
    TCCR0B = (1 << CS00);
    TIMSK0 = (1 << TOIE0);
    sei();

    uint8_t idx = 0;
    while (1) {
        if (tick_flag) {
            tick_flag = 0;
            const uint8_t *p = pattern_e1m1[idx];
 
            for (uint8_t ch = 0; ch < 4; ch++) {
                uint8_t n = pgm_read_byte(p + ch);
                if (n == 0xFF) continue;

                uint8_t v = n ? pgm_read_byte(&init_vol[ch]) : 0;
                cli();
                if (ch < 3) {
                    step[ch] = (n && n != 254) ? pgm_read_word(&steps_tab[n]) : 0;
                } else {
                    noise_on = (n == 254);
                }
                vol[ch] = v;
                sei();
            }

            if (++idx >= 32) idx = 0;
        }
    }
}

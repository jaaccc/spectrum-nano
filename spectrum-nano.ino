#include <arduinoFFT.h>
#include <MD_MAX72xx.h>
#include <SPI.h>

#define COLS 32
#define ROWS 8
#define SAMPLES 64

const uint8_t LEVEL[] = {0, 128, 192, 224, 240, 248, 252, 254, 255};

double vReal[SAMPLES];
double vImag[SAMPLES];

int bands[COLS];
int envelope[COLS];

MD_MAX72XX mm = MD_MAX72XX(MD_MAX72XX::FC16_HW, 10, 4);
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, 40000);

void setup() {
    ADCSRA = 0b11100101;
    ADMUX = 0b00000000;

    mm.begin();
    mm.clear();
}

void loop() {
    for (int i = 0; i < SAMPLES; i++) {
        while (!(ADCSRA & 0x10));
        ADCSRA = 0b11110101;

        int value = ADC - 512;
        vReal[i] = value / 8.0;
        vImag[i] = 0;
    }

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();

    for (int i = 0; i < COLS; i++) {
        bands[i] = vReal[i];
    }

    for (int i = 0; i < COLS; i++) {
        bands[i] = constrain(bands[i], 0, 80);
        bands[i] = map(bands[i], 0, 80, 0, ROWS);

        int height = bands[i];

        envelope[i]--;

        if (envelope[i] < 0) {
            envelope[i] = 0;
        }

        if (height > envelope[i]) {
            envelope[i] = height;
        }

        int col = COLS - 1 - i;
        uint8_t pattern = LEVEL[envelope[i]];

        mm.setColumn(col, pattern);
    }
}
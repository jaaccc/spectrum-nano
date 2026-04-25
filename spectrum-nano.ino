#include <arduinoFFT.h>
#include <MD_MAX72xx.h>
#include <SPI.h>

#define COLS 32
#define ROWS 8
#define SAMPLES 64

const uint8_t LEVEL[] = {0, 128, 192, 224, 240, 248, 252, 254, 255};

double vReal[SAMPLES], vImag[SAMPLES];
int envelope[COLS];

MD_MAX72XX mm(MD_MAX72XX::FC16_HW, 10, 4);
ArduinoFFT<double> FFT(vReal, vImag, SAMPLES, 40000);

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

        vReal[i] = (ADC - 512) / 8.0;
        vImag[i] = 0;
    }

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();

    for (int i = 0; i < COLS; i++) {
        int height = constrain(vReal[i] / 10, 0, ROWS);
        envelope[i] = max(height, envelope[i] - 1);

        mm.setColumn(COLS - 1 - i, LEVEL[envelope[i]]);
    }
}
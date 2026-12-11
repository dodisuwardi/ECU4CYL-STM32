/*
 * TriggerSim_36_1 - Simulator roda trigger crank 36-1 + cam 1 pulsa / 2 putaran
 * Board : Arduino Uno / Nano (ATmega328P, 16 MHz), bare-metal register
 *
 *   D9  (PB1) -> sinyal crank kotak 5V (gigi 35 = hilang)
 *   D10 (PB2) -> sinyal cam (1 pulsa tiap 2 putaran crank)
 *   A0        -> potensiometer 10k, atur RPM 100 .. 7000
 *
 * Sambungkan D9 ke input HALL crank ECU (yang ada divider/clamp ke 3.3V),
 * GND simulator ke GND sensor ECU. Jangan ke input VR (MAX9926) langsung.
 */
#include <avr/io.h>
#include <avr/interrupt.h>

#define RPM_MIN 100UL
#define RPM_MAX 7000UL

volatile uint16_t halfTicks = 16000;   // 1 tick = 0.5 us
volatile uint8_t  tooth = 0, phase = 0, rev = 0;

ISR(TIMER1_COMPA_vect) {
  OCR1A = halfTicks;                   // CTC: TCNT1 baru reset, aman update
  if (phase == 0) {
    if (tooth < 35) PORTB |= _BV(PB1); // gigi 35 tidak pernah HIGH (hilang)
    if (tooth == 5 && rev == 0) PORTB |= _BV(PB2);
    phase = 1;
  } else {
    PORTB &= ~_BV(PB1);
    if (tooth == 7) PORTB &= ~_BV(PB2);
    phase = 0;
    if (++tooth >= 36) { tooth = 0; rev ^= 1; }
  }
}

static uint16_t readA0() {
  ADMUX  = _BV(REFS0);                 // AVcc, channel 0
  ADCSRA = _BV(ADEN) | _BV(ADSC) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
  while (ADCSRA & _BV(ADSC)) {}
  return ADC;
}

int main(void) {
  DDRB  |= _BV(PB1) | _BV(PB2);
  PORTB &= ~(_BV(PB1) | _BV(PB2));

  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11);     // CTC, prescaler 8 -> 2 MHz
  OCR1A  = halfTicks;
  TIMSK1 = _BV(OCIE1A);
  sei();

  for (;;) {
    uint32_t rpm = RPM_MIN + ((uint32_t)readA0() * (RPM_MAX - RPM_MIN)) / 1023UL;
    // periode gigi (us) = 60e6 / (rpm*36); setengah periode dalam tick 0.5us = periode gigi (us)
    uint32_t t = 60000000UL / (rpm * 36UL);
    if (t > 65000UL) t = 65000UL;
    cli(); halfTicks = (uint16_t)t; sei();
    for (volatile uint16_t d = 0; d < 20000; d++) {}
  }
}

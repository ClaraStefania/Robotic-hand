#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdlib.h> 

#define PRAG_MARE     550
#define PRAG_ARATATOR 860
#define PRAG_MIJLOCIU 890
#define PRAG_INELAR   870
#define PRAG_MIC      810

// serial baud rate
#define BAUD 9600
#define BRC ((F_CPU/16/BAUD) - 1)

void serial_init() {
    UBRR0H = (BRC >> 8);
    UBRR0L = BRC;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void serial_print(const char* str) {
    while (*str) {
        while (!(UCSR0A & (1 << UDRE0)));
        UDR0 = *str++;
    }
}

void serial_print_num(uint16_t num) {
    char buffer[10];
    itoa(num, buffer, 10); 
    serial_print(buffer);
}

// ADC Initialization and Reading
void adc_init() {
    ADMUX = (1 << REFS0); // reference voltage = 5v
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // Prescaler 128
}

uint16_t adc_read(uint8_t canal) {
    canal &= 0b00000111;
    ADMUX = (ADMUX & 0xF8) | canal;
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)); 
    return ADC;
}

// pinout for servos: PB0, PB1, PB2, PB3, PB4
#define MASK_TOATE ((1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4))
#define NUM_SERVOS 5

#define SERVO_MIN_US   544U
#define SERVO_MAX_US  2400U
#define SERVO_FRAME_US 20000U 

// the last 2 servos are inverted
const uint8_t invert_map[NUM_SERVOS] = {0, 0, 0, 1, 1};

volatile uint16_t g_pulse_ticks[NUM_SERVOS];
volatile uint16_t g_frame_ticks = (uint16_t)(SERVO_FRAME_US * 2U);
volatile uint8_t curent_servo = 0;
volatile uint16_t frame_ticks_scursi = 0;

static uint16_t angle_to_us(uint8_t angle) {
    if (angle > 180) angle = 180;
    return (uint16_t)(SERVO_MIN_US + (((uint32_t)(SERVO_MAX_US - SERVO_MIN_US) * angle) / 180U));
}

ISR(TIMER1_COMPA_vect) {
    // all servos off
    PORTB &= ~MASK_TOATE;

    if (curent_servo < NUM_SERVOS) {
        // turn on current servo
        PORTB |= (1 << curent_servo);
        uint16_t ticks = g_pulse_ticks[curent_servo];
        OCR1A = ticks;
        frame_ticks_scursi += ticks;
        curent_servo++;
    } else {
        if (g_frame_ticks > frame_ticks_scursi) {
            OCR1A = g_frame_ticks - frame_ticks_scursi;
        } else {
            OCR1A = 2000; 
        }
        frame_ticks_scursi = 0;
        curent_servo = 0;
    }
}

void set_servo_angle(uint8_t servo_index, uint8_t angle) {
    if (servo_index >= NUM_SERVOS) return;
    
    if (invert_map[servo_index]) {
        angle = 180 - angle;
    }
    
    uint16_t us = angle_to_us(angle);
    uint16_t ticks = us * 2; 
    
    cli();
    g_pulse_ticks[servo_index] = ticks;
    sei();
}


int main(void) {
    serial_init();
    adc_init();
    DDRB |= MASK_TOATE;
    
    _delay_ms(1000);
    serial_print("Sistem Bionic Pornit! Citesc senzorii...\r\n");

    // all servos to 0 at start
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) set_servo_angle(i, 0);

    // configure timer1 for interrupts every 2ms (500Hz)
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);
    OCR1A = 1000; 
    TIMSK1 = (1 << OCIE1A); 

    // activate global interrupts
    sei();

    while (1) {
        // read ADC values for each sensor
        uint16_t valMare     = adc_read(0); 
        uint16_t valAratator = adc_read(1); 
        uint16_t valMijlociu = adc_read(2); 
        uint16_t valInelar   = adc_read(3); 
        uint16_t valMic      = adc_read(4); 

        // print values to serial for debugging
        serial_print("Mare:");    serial_print_num(valMare);
        serial_print(" Arat:");   serial_print_num(valAratator);
        serial_print(" Mij:");    serial_print_num(valMijlociu);
        serial_print(" Inel:");   serial_print_num(valInelar);
        serial_print(" Mic:");    serial_print_num(valMic);
        serial_print("\r\n");

        // set servo angles based on thresholds
        set_servo_angle(0, (valMare > PRAG_MARE)         ? 0 : 180);
        set_servo_angle(1, (valAratator > PRAG_ARATATOR) ? 0 : 180);
        set_servo_angle(2, (valMijlociu > PRAG_MIJLOCIU) ? 0 : 180);
        set_servo_angle(3, (valInelar > PRAG_INELAR)     ? 0 : 180);
        set_servo_angle(4, (valMic > PRAG_MIC)           ? 0 : 180);

        // Small delay (100ms) so you can read the text on the screen
        _delay_ms(100);
    }

    return 0;
}
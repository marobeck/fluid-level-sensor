#include <Arduino.h>

/** Reader
 * Uses the ATmega328 IC's timer interrupt mode to measure capacitance charge rate
 * Measures microseconds the capacitor takes to reach a 1.1V bandgap
 */

const uint8_t SEND_PIN = 4;	 // D4
const uint8_t SENSE_PIN = 7; // AIN1

// To be modified by the AIN1 comparitor
volatile uint16_t capTime;
volatile bool captured;

const uint16_t TIMEOUT = 30 * 16000;		   // 30ms timeout at 16MHz
const float US_PER_TICK = 8.0f * 1e6f / F_CPU; // computed once

// On time 1 capture event we assign these values to the timer registers
ISR(TIMER1_CAPT_vect)
{
	capTime = ICR1; // Input Capture Register
	captured = true;
}

void setupComparator()
{
	ACSR = (1 << ACBG) | (1 << ACIC);
	DIDR1 = (1 << AIN1D) | (1 << AIN0D); // Disable digital input buffers on D6/D7

	TCCR1A = 0;
	TCCR1B = (1 << CS11);  // prescaler 8, falling edge capture (ICES1 = 0)
	TIMSK1 = (1 << ICIE1); // Enable capture interrupt
}

uint16_t measureOnce()
{
	// Discharge: breifly drive both ends of the RC low
	pinMode(SENSE_PIN, OUTPUT);
	digitalWrite(SENSE_PIN, LOW);
	digitalWrite(SEND_PIN, LOW);
	delayMicroseconds(200);
	pinMode(SENSE_PIN, INPUT); // release; node is now ~0V

	noInterrupts();					   // Pause ISR
	TCNT1 = 0;						   // Reset timer
	TIFR1 = (1 << ICF1) | (1 << TOV1); // Clear stale flags
	captured = false;				   // Reset capture flag

	// Start charging
	digitalWrite(SEND_PIN, HIGH);
	interrupts(); // Begin ISR

	while (!captured)
	{
		if (TCNT1 > TIMEOUT)
		{
			Serial.println("Error: Timeout");
			return 0; // Timeout
		}
	}

	return capTime;
}

void setup()
{
	Serial.begin(9600);
	pinMode(SEND_PIN, OUTPUT);
	setupComparator();
}

void loop()
{
	// Running average
	uint32_t sum = 0;
	const uint8_t N = 64;
	for (uint8_t i = 0; i < N; i++)
	{
		sum += measureOnce();
	}

	float ticks = sum / (float)N;
	float micros_val = ticks * US_PER_TICK; // Microseconds
	Serial.println(micros_val, 3);
	delay(100);
}
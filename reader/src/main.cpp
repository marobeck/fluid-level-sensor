#include <Arduino.h>
#include <util/atomic.h>
#include "protocol.h"

/** Reader (Pro Mini 3.3V/8MHz)
 * Uses the ATmega328 comparator + Timer1 input capture to measure how long the
 * probe takes to charge to the 1.1V bandgap. Sits idle listening on the RS-485
 * bus; when the logger sends a valid request it measures and replies.
 *
 * NOTE: Serial (D0/D1) is the RS-485 port. Never print debug text on it.
 */

const uint8_t SEND_PIN = 4;	 // D4
const uint8_t SENSE_PIN = 7; // AIN1
const uint8_t DE_PIN = 2;	 // MAX3485 EN (high = transmit)

constexpr uint8_t SAMPLES = 64;
constexpr uint32_t FRAME_GAP_MS = 50; // drop a half-received request after this

// 30ms timeout. Timer1 runs at F_CPU/8, so ticks = (F_CPU/8/1000) * 30 = 30000 at 8MHz
constexpr uint16_t TIMEOUT_TICKS = (F_CPU / 8 / 1000UL) * 30;

// Modified by the capture ISR
volatile uint16_t capTime;
volatile bool captured;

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

// 16-bit timer reads share a temp register with the ISR's ICR1 read, so guard it
static uint16_t readTimer1()
{
	uint16_t v;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		v = TCNT1;
	}
	return v;
}

// Returns false on timeout
bool measureOnce(uint16_t &ticks)
{
	// Discharge: briefly drive both ends of the RC low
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

	bool ok = true;
	while (!captured)
	{
		if (readTimer1() > TIMEOUT_TICKS)
		{
			ok = false;
			break;
		}
	}

	// Park the drive pin low so the probe isn't left biased between measurements
	digitalWrite(SEND_PIN, LOW);

	if (ok)
	{
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
		{
			ticks = capTime;
		}
	}
	return ok;
}

// Takes SAMPLES measurements
uint8_t measureAll(uint32_t &sum, uint8_t &count)
{
	sum = 0;
	count = 0;
	for (uint8_t i = 0; i < SAMPLES; i++)
	{
		uint16_t t;
		if (!measureOnce(t))
		{
			return proto::STATUS_SENSOR_TIMEOUT;
		}
		sum += t;
		count++;
	}
	return proto::STATUS_OK;
}

void sendResponse(uint8_t seq, uint8_t status, uint8_t count, uint32_t sum)
{
	uint8_t resp[proto::RESPONSE_LEN];
	resp[0] = proto::START;
	resp[1] = proto::TYPE_RESPONSE;
	resp[2] = seq;
	resp[3] = status;
	resp[4] = count;
	resp[5] = (uint8_t)(sum);
	resp[6] = (uint8_t)(sum >> 8);
	resp[7] = (uint8_t)(sum >> 16);
	resp[8] = (uint8_t)(sum >> 24);
	resp[9] = proto::crc8(resp, proto::RESPONSE_LEN - 1);

	digitalWrite(DE_PIN, HIGH); // take the bus
	Serial.write(resp, sizeof(resp));
	Serial.flush();			   // wait until the last bit has left
	digitalWrite(DE_PIN, LOW); // back to listening
}

void handleRequest(const uint8_t *req)
{
	// Bad checksum or wrong type: stay silent, the logger will time out and retry
	if (proto::crc8(req, proto::REQUEST_LEN - 1) != req[proto::REQUEST_LEN - 1])
		return;
	if (req[1] != proto::TYPE_REQUEST)
		return;

	uint32_t sum;
	uint8_t count;
	uint8_t status = measureAll(sum, count);
	sendResponse(req[2], status, count, sum);
}

void setup()
{
	pinMode(DE_PIN, OUTPUT);
	digitalWrite(DE_PIN, LOW); // receive by default
	pinMode(SEND_PIN, OUTPUT);
	digitalWrite(SEND_PIN, LOW);

	Serial.begin(9600);
	setupComparator();
}

void loop()
{
	static uint8_t buf[proto::REQUEST_LEN];
	static uint8_t idx = 0;
	static uint32_t lastByteMs = 0;

	while (Serial.available())
	{
		uint8_t b = Serial.read(); // Get byte from serial
		lastByteMs = millis();

		if (idx == 0 && b != proto::START)
			continue; // resync: wait for a start byte

		buf[idx++] = b;
		// Once we gathered all bytes from the  requester we can handle it
		if (idx == proto::REQUEST_LEN)
		{
			idx = 0;
			handleRequest(buf);
		}
	}

	// Partial frame went stale (noise or a cut-off request): start over
	if (idx > 0 && millis() - lastByteMs > FRAME_GAP_MS)
	{
		idx = 0;
	}
}
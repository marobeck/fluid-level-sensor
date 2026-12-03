#include <Arduino.h>
#include <SD.h>
#include <time.h>
#include "protocol.h"

// RTC reading
extern "C"
{
	uint32_t rtc_get();
}

const int chipSelect = BUILTIN_SDCARD; // In built SD card
constexpr int LED_PIN = 13;			   // Teensy 4.1 onboard LED
constexpr int DE_PIN = 2;			   // MAX3485 EN, driven automatically by Serial1

const char *CSV_FILE = "data.csv";
const char *CSV_HEADER = "timestamp_utc,charge_time_us";

constexpr uint32_t LOG_INTERVAL = 5000;
uint32_t previousLogMs = 0;

// Protocol timing
constexpr uint32_t RESPONSE_TIMEOUT_MS = 500; // reader takes 64 samples; tune to your probe
constexpr uint8_t MAX_ATTEMPTS = 3;
uint8_t requestSeq = 0;

bool sdReady = false;

// --- LED Faults ---------------------------------------------------------------------------------
// LED response for chip's current error status

enum class Fault : uint8_t
{
	NONE,
	SD_CARD,	  // 500ms blink
	COMM_TIMEOUT, // double pulse
	GENERAL,	  // 1000ms blink
};

Fault fault = Fault::NONE;

struct Pattern
{
	const uint16_t *steps; // durations in ms, alternating ON, OFF, ON, OFF...
	uint8_t len;		   // must be even
};

static const uint16_t STEPS_SD[] = {500, 500};
static const uint16_t STEPS_COMM[] = {100, 150, 100, 650}; // two quick pulses, then a pause
static const uint16_t STEPS_GENERAL[] = {1000, 1000};

static const Pattern *patternFor(Fault f)
{
	static const Pattern sd = {STEPS_SD, 2};
	static const Pattern comm = {STEPS_COMM, 4};
	static const Pattern general = {STEPS_GENERAL, 2};
	switch (f)
	{
	case Fault::SD_CARD:
		return &sd;
	case Fault::COMM_TIMEOUT:
		return &comm;
	case Fault::GENERAL:
		return &general;
	default:
		return nullptr;
	}
}

void updateLed(uint32_t now)
{
	static Fault shown = Fault::NONE;
	static uint8_t step = 0;
	static uint32_t stepStart = 0;

	if (fault != shown) // new fault: restart the pattern from the top
	{
		shown = fault;
		step = 0;
		stepStart = now;
	}

	const Pattern *p = patternFor(fault);
	if (p == nullptr)
	{
		digitalWrite(LED_PIN, LOW);
		return;
	}

	if (now - stepStart >= p->steps[step])
	{
		step = (step + 1) % p->len;
		stepStart = now;
	}
	digitalWrite(LED_PIN, (step % 2) == 0 ? HIGH : LOW); // even steps = ON
}

// --- Protocol -----------------------------------------------------------------------------------

struct Reading
{
	uint8_t count;
	uint32_t sum; // ticks
};

enum class CommResult
{
	OK,
	COMM_FAILED,  // no reply, bad checksum or wrong sequence on every attempt
	SENSOR_FAULT, // reader replied fine but reports its measurement failed
};

static void flushInput()
{
	while (Serial1.available())
		Serial1.read();
}

static void sendRequest(uint8_t seq)
{
	uint8_t req[proto::REQUEST_LEN];
	req[0] = proto::START;
	req[1] = proto::TYPE_REQUEST;
	req[2] = seq;
	req[3] = proto::crc8(req, proto::REQUEST_LEN - 1);

	flushInput();
	Serial1.write(req, sizeof(req));
	Serial1.flush(); // transmitterEnable releases the bus once this completes
}

// Collects one full frame beginning with START. False on timeout.
static bool readResponse(uint8_t *buf, uint32_t timeoutMs)
{
	uint8_t idx = 0;
	const uint32_t startMs = millis();
	while (millis() - startMs < timeoutMs)
	{
		if (!Serial1.available())
			continue;
		uint8_t b = Serial1.read();
		if (idx == 0 && b != proto::START)
			continue;
		buf[idx++] = b;
		if (idx == proto::RESPONSE_LEN)
			return true;
	}
	return false;
}

CommResult requestReading(Reading &out)
{
	for (uint8_t attempt = 1; attempt <= MAX_ATTEMPTS; attempt++)
	{
		const uint8_t seq = ++requestSeq;
		sendRequest(seq);

		uint8_t resp[proto::RESPONSE_LEN];
		if (!readResponse(resp, RESPONSE_TIMEOUT_MS))
		{
			Serial.printf("Attempt %u: no response\n", attempt);
			continue;
		}
		if (proto::crc8(resp, proto::RESPONSE_LEN - 1) != resp[proto::RESPONSE_LEN - 1])
		{
			Serial.printf("Attempt %u: checksum mismatch\n", attempt);
			continue; // verification failed: send the request again
		}
		if (resp[1] != proto::TYPE_RESPONSE || resp[2] != seq)
		{
			Serial.printf("Attempt %u: unexpected frame\n", attempt);
			continue;
		}

		if (resp[3] != proto::STATUS_OK)
		{
			Serial.println("Reader reported a sensor timeout");
			return CommResult::SENSOR_FAULT;
		}

		out.count = resp[4];
		out.sum = (uint32_t)resp[5] | ((uint32_t)resp[6] << 8) |
				  ((uint32_t)resp[7] << 16) | ((uint32_t)resp[8] << 24);
		if (out.count == 0)
		{
			Serial.println("Reader returned zero samples");
			return CommResult::SENSOR_FAULT;
		}
		return CommResult::OK;
	}
	return CommResult::COMM_FAILED;
}

// --- CSV ----------------------------------------------------------------------------------------

bool initCsv()
{
	if (!SD.begin(chipSelect))
	{
		Serial.println("SD failed! Check that card is inserted and formatted");
		return false;
	}

	// whether we need to generate the csv header
	bool needsHeader = !SD.exists(CSV_FILE);

	// Check if file is valid
	if (!needsHeader)
	{
		File file = SD.open(CSV_FILE, FILE_READ);
		if (!file)
		{
			Serial.println("Could not open data.csv!");
			return false;
		}
		needsHeader = (file.size() == 0);
		file.close();
	}

	if (needsHeader)
	{
		File file = SD.open(CSV_FILE, FILE_WRITE);
		if (!file)
		{
			Serial.println("Could not create data.csv!");
			return false;
		}
		const size_t written = file.println(CSV_HEADER);
		file.flush();
		const bool writeSucceeded = written == strlen(CSV_HEADER) + 2 && file.getWriteError() == 0;
		file.close();
		if (!writeSucceeded)
		{
			Serial.println("Could not write CSV header!");
			return false;
		}
	}

	return true;
}

// Returns the fault to display, or Fault::NONE on success
Fault writeRow(const Reading &r)
{
	time_t epoch = rtc_get();
	struct tm *utc = gmtime(&epoch);
	if (utc == nullptr)
	{
		Serial.println("Could not convert RTC time");
		return Fault::GENERAL;
	}

	char line[64];
	const float chargeUs = ((float)r.sum / (float)r.count) * proto::TICK_US;
	snprintf(line, sizeof(line), "%04d-%02d-%02dT%02d:%02d:%02dZ,%.3f",
			 utc->tm_year + 1900, utc->tm_mon + 1, utc->tm_mday,
			 utc->tm_hour, utc->tm_min, utc->tm_sec,
			 chargeUs);

	File file = SD.open(CSV_FILE, FILE_WRITE);
	if (!file)
	{
		Serial.println("Could not open data.csv for writing!");
		return Fault::SD_CARD;
	}
	const size_t written = file.println(line);
	file.flush();
	const bool writeSucceeded = written == strlen(line) + 2 && file.getWriteError() == 0;
	file.close();
	if (!writeSucceeded)
	{
		Serial.println("Failed to write row to data.csv");
		return Fault::SD_CARD;
	}

	Serial.println(line); //? Debug
	return Fault::NONE;
}

// --- Runtime ------------------------------------------------------------------------------------

// One request + log cycle. Checks the SD card first so a missing card is
// reported before anything else; (re)initialises it if it isn't ready, so a
// card inserted after boot recovers without a reset.
Fault runLogCycle()
{
	if (!sdReady)
	{
		sdReady = initCsv();
		if (!sdReady)
			return Fault::SD_CARD;
	}

	Reading r;
	switch (requestReading(r))
	{
	case CommResult::COMM_FAILED:
		return Fault::COMM_TIMEOUT;
	case CommResult::SENSOR_FAULT:
		return Fault::GENERAL;
	case CommResult::OK:
		break;
	}

	Fault f = writeRow(r);
	if (f == Fault::SD_CARD)
		sdReady = false; // force a re-init next cycle
	return f;
}

void setup()
{
	pinMode(LED_PIN, OUTPUT);
	Serial.begin(9600);
	while (!Serial && millis() < 3000)
	{
	} // await serial, but not too long

	Serial1.begin(9600);
	Serial1.transmitterEnable(DE_PIN); // drives DE/RE high only while transmitting

	fault = runLogCycle();
	previousLogMs = millis();
}

void loop()
{
	const uint32_t now = millis();

	if (now - previousLogMs >= LOG_INTERVAL)
	{
		previousLogMs = now;
		fault = runLogCycle(); // blocks for up to ~1.5s if the reader is silent
	}

	updateLed(millis());
}
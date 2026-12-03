#include <Arduino.h>
#include <SD.h>
#include <EEPROM.h>
#include <time.h>
#include <math.h>
#include <stddef.h>
#include "protocol.h"

/**
 * Capacitive level sensor logger (Teensy 4.1)
 *
 * Serial commands (case sensitive, USB serial, set the monitor to "Newline"):
 *   L        set low point  (measures now and stores it as the low/empty value)
 *   H        set high point (measures now and stores it as the high/full value)
 *   S<mm>    set sensor length in mm, e.g. "S450" or "S 450.5"
 *   l        read low point
 *   h        read high point
 *   m        read sensor length (mm)
 *   R        read most recent raw value (charge time, us)
 *   P        read most recent level as 0-255
 *   M        read most recent level in mm
 *   ?        list commands
 *
 * R, P and M report the most recent LOG_INTERVAL measurement; L and H take a
 * fresh measurement from the reader.
 */

// RTC reading
extern "C"
{
	uint32_t rtc_get();
}

const int chipSelect = BUILTIN_SDCARD; // In built SD card
constexpr int LED_PIN = 13;			   // Teensy 4.1 onboard LED
constexpr int DE_PIN = 2;			   // RS-485 module EN, driven automatically by Serial1

const char *CSV_FILE = "data.csv";
const char *CSV_HEADER = "timestamp,capacitance,water_level,water_level(mm)";

constexpr uint32_t LOG_INTERVAL = 5000;
uint32_t previousLogMs = 0;

// Protocol timing
constexpr uint32_t RESPONSE_TIMEOUT_MS = 500;
constexpr uint8_t MAX_ATTEMPTS = 3;
uint8_t requestSeq = 0;

bool sdReady = false;

// Most recent measurement from the log cycle (raw = average charge time in us)
double lastRawUs = 0.0;
bool lastValid = false;

// --- LED faults ---------------------------------------------------------------------------------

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
static const uint16_t STEPS_COMM[] = {100, 150, 100, 650};
static const uint16_t STEPS_GENERAL[] = {100, 50, 100, 50, 100, 600};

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
	COMM_FAILED,
	SENSOR_FAULT,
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
	Serial1.flush();
}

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
			continue;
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

static double readingToUs(const Reading &r)
{
	return ((double)r.sum / (double)r.count) * proto::TICK_US;
}

// Fresh measurement on demand (used by the L / H commands)
static bool measureUs(double &us)
{
	Reading r;
	CommResult res = requestReading(r);
	if (res == CommResult::COMM_FAILED)
	{
		Serial.println("Error: no valid response from reader");
		return false;
	}
	if (res == CommResult::SENSOR_FAULT)
	{
		Serial.println("Error: reader could not measure the probe");
		return false;
	}
	us = readingToUs(r);
	return true;
}

// --- Calibration --------------------------------------------------------------------------------

constexpr uint32_t CAL_MAGIC = 0x4C564C31; // "LVL1"
constexpr int CAL_ADDR = 0;

enum : uint8_t
{
	CAL_LOW = 1,
	CAL_HIGH = 2,
	CAL_LEN = 4,
	CAL_ALL = CAL_LOW | CAL_HIGH | CAL_LEN,
};

struct Calibration
{
	uint32_t magic;
	double lowUs;	 // charge time at low (empty) water
	double highUs;	 // charge time at high (full) water
	double lengthMm; // active sensor length
	uint8_t flags;	 // which of the three values have been set
	uint8_t crc;	 // CRC-8 of everything before this field
};

Calibration cal;

static uint8_t calCrc(const Calibration &c)
{
	return proto::crc8((const uint8_t *)&c, offsetof(Calibration, crc));
}

static void saveCal()
{
	cal.magic = CAL_MAGIC;
	cal.crc = calCrc(cal);
	EEPROM.put(CAL_ADDR, cal); // only rewrites bytes that changed
}

static void loadCal()
{
	Calibration c;
	EEPROM.get(CAL_ADDR, c);
	if (c.magic == CAL_MAGIC && c.crc == calCrc(c))
	{
		memcpy(&cal, &c, sizeof(cal));
	}
	else
	{
		memset(&cal, 0, sizeof(cal));
		Serial.println("No valid calibration in EEPROM (use L, H and S to set it)");
	}
}

static bool calibrated()
{
	return (cal.flags & CAL_ALL) == CAL_ALL && cal.highUs != cal.lowUs;
}

// 0.0 = at the low point, 1.0 = at the high point, clamped to that range
static double levelFraction(double rawUs)
{
	double f = (rawUs - cal.lowUs) / (cal.highUs - cal.lowUs);
	if (f < 0.0)
		f = 0.0;
	if (f > 1.0)
		f = 1.0;
	return f;
}

bool setLowPoint()
{
	double us;
	if (!measureUs(us))
		return false;
	cal.lowUs = us;
	cal.flags |= CAL_LOW;
	saveCal();
	Serial.printf("Low point set to %.3f us\n", us);
	return true;
}

bool setHighPoint()
{
	double us;
	if (!measureUs(us))
		return false;
	cal.highUs = us;
	cal.flags |= CAL_HIGH;
	saveCal();
	Serial.printf("High point set to %.3f us\n", us);
	return true;
}

bool setSensorLength(double mm)
{
	if (!isfinite(mm) || mm <= 0.0)
	{
		Serial.println("Error: sensor length must be a positive number of mm");
		return false;
	}
	cal.lengthMm = mm;
	cal.flags |= CAL_LEN;
	saveCal();
	Serial.printf("Sensor length set to %.2f mm\n", mm);
	return true;
}

// --- Serial commands ----------------------------------------------------------------------------

static bool latestLevel(double &fraction, double &mm)
{
	if (!lastValid)
	{
		Serial.println("No measurement yet, wait for the next log cycle");
		return false;
	}
	if (!calibrated())
	{
		Serial.println("Not calibrated: set L, H and S first (and make sure H differs from L)");
		return false;
	}
	fraction = levelFraction(lastRawUs);
	mm = fraction * cal.lengthMm;
	return true;
}

void ShowFreeSpace()
{
	if (!sdReady)
	{
		Serial.print("No SD card detected!");
		return;
	}

	// Calculate free space (volume free clusters * blocks per clusters / 2)
	uint64_t lUsedKB = SD.usedSize();
	uint64_t lTotKB = SD.totalSize();
	uint64_t lFreeKB = lTotKB - lUsedKB;

	// Display space remaining as a progress bar
	const int barWidth = 70;
	float progress = (float)lUsedKB / (float)lTotKB; // Percentage of space used

	Serial.print("[");
	int pos = barWidth * progress;
	for (int i = 0; i < barWidth; i++)
	{
		if (i <= pos)
			Serial.print("=");
		else
			Serial.print(" ");
	}
	Serial.printf("] %.2f\n", progress * 100.0); // Percentage

	// Raw data
	Serial.printf("SD Card: %llu KB used, %llu KB free, %llu KB total\n", lUsedKB, lFreeKB, lTotKB);
}

static void printHelp()
{
	Serial.println("Commands: L set low | H set high | S<mm> set length | l h m read low/high/length");
	Serial.println("          R raw | P level 0-255 | M level mm | ? help");
}

static void runCommand(char cmd, const char *arg)
{
	double fraction, mm;
	switch (cmd)
	{
	case 'L':
		setLowPoint();
		break;
	case 'H':
		setHighPoint();
		break;
	case 'S':
	{
		char *end;
		double v = strtod(arg, &end);
		if (end == arg)
			Serial.println("Usage: S<mm>, e.g. S450");
		else
			setSensorLength(v);
		break;
	}
	case 'l':
		if (cal.flags & CAL_LOW)
			Serial.printf("Low point: %.3f us\n", cal.lowUs);
		else
			Serial.println("Low point not set");
		break;
	case 'h':
		if (cal.flags & CAL_HIGH)
			Serial.printf("High point: %.3f us\n", cal.highUs);
		else
			Serial.println("High point not set");
		break;
	case 'm':
		if (cal.flags & CAL_LEN)
			Serial.printf("Sensor length: %.2f mm\n", cal.lengthMm);
		else
			Serial.println("Sensor length not set");
		break;
	case 'R':
		if (lastValid)
			Serial.printf("Raw: %.3f us\n", lastRawUs);
		else
			Serial.println("No measurement yet, wait for the next log cycle");
		break;
	case 'P':
		if (latestLevel(fraction, mm))
			Serial.printf("Level: %d / 255\n", (int)lround(fraction * 255.0));
		break;
	case 'M':
		if (latestLevel(fraction, mm))
			Serial.printf("Level: %.2f mm\n", mm);
		break;
	case 'c': // SD Card storage left
		ShowFreeSpace();
		break;
	case '?':
		printHelp();
		break;
	default:
		Serial.printf("Unknown command '%c' (? for help)\n", cmd);
		break;
	}
}

// Single-letter commands run immediately; S collects the rest of the line
void handleSerial()
{
	static char buf[32];
	static uint8_t len = 0;

	while (Serial.available())
	{
		char c = Serial.read();
		if (c == '\r' || c == '\n')
		{
			if (len > 0)
			{
				buf[len] = '\0';
				runCommand(buf[0], buf + 1);
				len = 0;
			}
			continue;
		}
		if (len == 0 && c != 'S')
		{
			if (c != ' ')
				runCommand(c, "");
			continue;
		}
		if (len < sizeof(buf) - 1)
			buf[len++] = c;
	}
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
Fault writeRow(double rawUs)
{
	time_t epoch = rtc_get();
	struct tm *utc = gmtime(&epoch);
	if (utc == nullptr)
	{
		Serial.println("Could not convert RTC time");
		return Fault::GENERAL;
	}

	char ts[21]; // YYYY-MM-DDTHH:MM:SSZ\0
	snprintf(ts, sizeof(ts), "%04d-%02d-%02dT%02d:%02d:%02dZ",
			 utc->tm_year + 1900, utc->tm_mon + 1, utc->tm_mday,
			 utc->tm_hour, utc->tm_min, utc->tm_sec);

	// Level columns stay empty until the sensor is fully calibrated
	char line[96];
	if (calibrated())
	{
		const double fraction = levelFraction(rawUs);
		snprintf(line, sizeof(line), "%s,%.3f,%.6f,%.2f", ts, rawUs, fraction, fraction * cal.lengthMm);
	}
	else
	{
		snprintf(line, sizeof(line), "%s,%.3f,,", ts, rawUs);
	}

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

	lastRawUs = readingToUs(r);
	lastValid = true;

	Fault f = writeRow(lastRawUs);
	if (f == Fault::SD_CARD)
		sdReady = false; // force a re-init next cycle
	return f;
}

void setup()
{
	pinMode(LED_PIN, OUTPUT);
	Serial.begin(115200);
	while (!Serial && millis() < 3000)
	{
	}

	Serial1.begin(9600);
	Serial1.transmitterEnable(DE_PIN);

	loadCal();
	printHelp();

	fault = runLogCycle();
	previousLogMs = millis();
}

void loop()
{
	handleSerial();

	const uint32_t now = millis();

	if (now - previousLogMs >= LOG_INTERVAL)
	{
		previousLogMs = now;
		fault = runLogCycle();
	}

	updateLed(millis());
}
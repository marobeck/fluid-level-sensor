#include <Arduino.h>
#include <SD.h>
#include <time.h>

// RTC reading
extern "C"
{
	uint32_t rtc_get();
}

const int chipSelect = BUILTIN_SDCARD; // In built SD card
constexpr int LED_PIN = 13;			   // Teensy 4.1 onboard LED
uint32_t previousFlash = 0;			   // For status displaying
bool lit = false;

const char *CSV_FILE = "data.csv"; // Output file
const char *CSV_HEADER = "timestamp_utc";

constexpr uint32_t LOG_INTERVAL = 5000;
uint32_t previousLogMs = 0; // Timer for logging intervals

typedef enum
{
	FAILED = 0,
	SUCCESS = 1,
} ChipStatus;

ChipStatus status = SUCCESS;

bool initCsv()
{
	if (!SD.begin(chipSelect))
	{
		Serial.println("failed! Check that card is inserted and formatted");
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

bool writeTimestamp()
{
	time_t epoch = rtc_get();		 // Get unix time
	struct tm *utc = gmtime(&epoch); // gloabl (UTC) time

	if (utc == nullptr)
	{
		Serial.println("Could not convert RTC time");
		return false;
	}

	char timestamp[21]; // YYYY-MM-DDTHH:MM:SSZ\0
	snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02dT%02d:%02d:%02dZ",
			 utc->tm_year + 1900,
			 utc->tm_mon + 1,
			 utc->tm_mday,
			 utc->tm_hour,
			 utc->tm_min,
			 utc->tm_sec);

	// Write to CSV
	File file = SD.open(CSV_FILE, FILE_WRITE);
	if (!file)
	{
		Serial.println("Could not open data.csv for writing!");
		return false;
	}

	const size_t written = file.println(timestamp);
	file.flush();
	const bool writeSucceeded = written == strlen(timestamp) + 2 && file.getWriteError() == 0;
	file.close();
	if (!writeSucceeded)
	{
		Serial.println("Failed to write timestamp to data.csv");
		return false;
	}

	Serial.println(timestamp); //? Debug
	return true;
}

void setup()
{
	pinMode(LED_PIN, OUTPUT); // Set up status LED
	Serial.begin(115200);
	while (!Serial && millis() < 3000)
	{
	} // await serial, but not too long

	if (!initCsv())
	{
		status = FAILED;
		return;
	}

	// Write first row
	status = writeTimestamp() ? SUCCESS : FAILED;
	previousLogMs = millis();
}

void loop()
{
	uint32_t now = millis();

	if (now - previousLogMs >= LOG_INTERVAL)
	{
		previousLogMs = now;
		status = writeTimestamp() ? SUCCESS : FAILED;
	}

	// Flash if failed
	if (status == FAILED)
	{
		if (now - previousFlash >= 500)
		{
			previousFlash = now;
			lit = !lit;
			digitalWrite(LED_PIN, (uint8_t)lit);
		}
	}
	else
	{
		if (lit)
		{
			lit = false;
			digitalWrite(LED_PIN, LOW);
		}
	}
}

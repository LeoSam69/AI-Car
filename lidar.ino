#include <Arduino.h>
#include <string.h>

// ESP32-P4 Arduino core provides HardwareSerial; no SoftwareSerial is used.
static constexpr int LIDAR_TX_PIN = 37;  // ESP32 -> LiDAR RX
static constexpr int LIDAR_RX_PIN = 38;  // LiDAR TX -> ESP32
static constexpr uint32_t LIDAR_BAUD = 460800;

static constexpr uint8_t CMD_SYNC = 0xA5;
static constexpr uint8_t CMD_GET_INFO = 0x50;
static constexpr uint8_t CMD_GET_HEALTH = 0x52;
static constexpr uint8_t CMD_SCAN = 0x20;

static constexpr uint8_t RESP_INFO = 0x04;
static constexpr uint8_t RESP_HEALTH = 0x06;
static constexpr uint8_t RESP_MEASUREMENT = 0x81;

static constexpr size_t INFO_PAYLOAD_SIZE = 20;
static constexpr size_t HEALTH_PAYLOAD_SIZE = 3;
static constexpr size_t MEASUREMENT_SIZE = 5;

static constexpr uint32_t INFO_TIMEOUT_MS = 1200;
static constexpr uint32_t HEALTH_TIMEOUT_MS = 1200;
static constexpr uint32_t SCAN_DESCRIPTOR_TIMEOUT_MS = 2500;
static constexpr uint16_t MAX_ANGLE_Q6 = 360 * 64;
static constexpr uint32_t STATS_INTERVAL_MS = 1000;
static constexpr uint32_t SAMPLE_PRINT_INTERVAL_MS = 100;

HardwareSerial LidarSerial(1);

struct ResponseDescriptor {
  uint32_t payloadSize;
  uint8_t sendMode;
  uint8_t dataType;
};

struct Measurement {
  uint8_t quality;
  bool startOfScan;
  uint16_t angleQ6;
  uint16_t distanceQ2;
};

static uint8_t syncBuffer[16];
static size_t syncCount = 0;
static bool measurementStreamSynchronized = false;

static uint32_t totalMeasurements = 0;
static uint32_t measurementsThisSecond = 0;
static uint32_t zeroDistanceThisSecond = 0;
static uint32_t malformedBytesThisSecond = 0;
static uint32_t scanStartsThisSecond = 0;

static uint32_t lastScanStartUs = 0;
static float scanFrequencyHz = 0.0f;

static uint32_t lastStatsMs = 0;
static uint32_t lastSamplePrintMs = 0;
static uint32_t lastValidDataMs = 0;
static uint32_t lastNoDataNoticeMs = 0;

static Measurement latestMeasurement;
static bool haveUnprintedMeasurement = false;
static bool scanning = false;

static bool readByteWithTimeout(uint8_t &value, uint32_t timeoutMs)
{
  const uint32_t started = millis();

  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    if (LidarSerial.available() > 0) {
      const int received = LidarSerial.read();
      if (received >= 0) {
        value = static_cast<uint8_t>(received);
        return true;
      }
    }
    delay(1);
  }

  return false;
}

static bool readExact(uint8_t *destination,
                      size_t length,
                      uint32_t timeoutMs)
{
  const uint32_t started = millis();
  size_t received = 0;

  while (received < length &&
         static_cast<uint32_t>(millis() - started) < timeoutMs) {
    if (LidarSerial.available() > 0) {
      const int value = LidarSerial.read();
      if (value >= 0) {
        destination[received++] = static_cast<uint8_t>(value);
      }
    } else {
      delay(1);
    }
  }

  return received == length;
}

static void drainPendingInput()
{
  while (LidarSerial.available() > 0) {
    if (LidarSerial.read() < 0) {
      break;
    }
  }
}

static bool sendCommand(uint8_t command)
{
  const uint8_t packet[2] = {CMD_SYNC, command};
  const size_t written = LidarSerial.write(packet, sizeof(packet));
  LidarSerial.flush();
  return written == sizeof(packet);
}

static bool readResponseDescriptor(ResponseDescriptor &descriptor,
                                   uint32_t timeoutMs)
{
  bool sawFirstSync = false;
  uint8_t headerTail[5];
  uint32_t started = millis();

  while (static_cast<uint32_t>(millis() - started) < timeoutMs) {
    uint8_t value;
    if (!readByteWithTimeout(value, 20)) {
      continue;
    }

    if (!sawFirstSync) {
      sawFirstSync = (value == 0xA5);
      continue;
    }

    if (value != 0x5A) {
      // Retain a possible overlapping first sync byte.
      sawFirstSync = (value == 0xA5);
      continue;
    }

    if (!readExact(headerTail, sizeof(headerTail), timeoutMs)) {
      return false;
    }

    const uint32_t sizeAndMode =
        static_cast<uint32_t>(headerTail[0]) |
        (static_cast<uint32_t>(headerTail[1]) << 8) |
        (static_cast<uint32_t>(headerTail[2]) << 16) |
        (static_cast<uint32_t>(headerTail[3]) << 24);

    descriptor.payloadSize = sizeAndMode & 0x3FFFFFFFUL;
    descriptor.sendMode = static_cast<uint8_t>(sizeAndMode >> 30);
    descriptor.dataType = headerTail[4];
    return true;
  }

  return false;
}

static bool requestResponse(uint8_t command,
                            uint8_t expectedType,
                            uint8_t expectedMode,
                            size_t expectedLength,
                            uint8_t *payload,
                            uint32_t timeoutMs)
{
  drainPendingInput();

  if (!sendCommand(command)) {
    Serial.printf("Command 0x%02X transmit failed\n", command);
    return false;
  }

  ResponseDescriptor descriptor;
  if (!readResponseDescriptor(descriptor, timeoutMs)) {
    Serial.printf("Timeout waiting for response to command 0x%02X\n",
                  command);
    return false;
  }

  if (descriptor.dataType != expectedType ||
      descriptor.sendMode != expectedMode ||
      descriptor.payloadSize != expectedLength) {
    Serial.printf(
        "Unexpected descriptor: type=0x%02X mode=%u length=%lu "
        "(expected type=0x%02X mode=%u length=%u)\n",
        descriptor.dataType,
        descriptor.sendMode,
        static_cast<unsigned long>(descriptor.payloadSize),
        expectedType,
        expectedMode,
        static_cast<unsigned>(expectedLength));
    return false;
  }

  if (!readExact(payload, expectedLength, timeoutMs)) {
    Serial.printf("Timeout reading %u-byte response payload\n",
                  static_cast<unsigned>(expectedLength));
    return false;
  }

  return true;
}

static bool readDeviceInfo()
{
  uint8_t payload[INFO_PAYLOAD_SIZE];

  Serial.println("Requesting GET_INFO...");
  if (!requestResponse(CMD_GET_INFO, RESP_INFO, 0,
                       sizeof(payload), payload, INFO_TIMEOUT_MS)) {
    Serial.println("GET_INFO FAILED");
    return false;
  }

  const uint16_t firmware =
      static_cast<uint16_t>(payload[1]) |
      (static_cast<uint16_t>(payload[2]) << 8);

  Serial.println("GET_INFO SUCCESS");
  Serial.printf("Model: 0x%02X\n", payload[0]);
  Serial.printf("Firmware: %u.%u\n",
                static_cast<unsigned>(firmware >> 8),
                static_cast<unsigned>(firmware & 0xFF));
  Serial.printf("Hardware: %u\n", static_cast<unsigned>(payload[3]));
  Serial.print("Serial number: ");
  for (size_t i = 4; i < INFO_PAYLOAD_SIZE; ++i) {
    Serial.printf("%02X", payload[i]);
  }
  Serial.println();

  return true;
}

static bool readHealth()
{
  uint8_t payload[HEALTH_PAYLOAD_SIZE];

  Serial.println("Requesting GET_HEALTH...");
  if (!requestResponse(CMD_GET_HEALTH, RESP_HEALTH, 0,
                       sizeof(payload), payload, HEALTH_TIMEOUT_MS)) {
    Serial.println("GET_HEALTH FAILED");
    return false;
  }

  const uint16_t errorCode =
      static_cast<uint16_t>(payload[1]) |
      (static_cast<uint16_t>(payload[2]) << 8);

  Serial.printf("GET_HEALTH SUCCESS: status=%u error=0x%04X\n",
                static_cast<unsigned>(payload[0]),
                static_cast<unsigned>(errorCode));

  if (payload[0] == 2) {
    Serial.println("LiDAR reports an error; scan will not be started.");
    return false;
  }

  if (payload[0] == 1) {
    Serial.println("LiDAR health warning reported.");
  }

  return true;
}

static bool decodeMeasurement(const uint8_t *packet, Measurement &out)
{
  const uint8_t start = packet[0] & 0x01;
  const uint8_t invertedStart = (packet[0] >> 1) & 0x01;

  if (start == invertedStart) {
    return false;
  }

  if ((packet[1] & 0x01) == 0) {
    return false;
  }

  const uint16_t angleQ6 =
      static_cast<uint16_t>(packet[1] >> 1) |
      (static_cast<uint16_t>(packet[2]) << 7);

  if (angleQ6 > MAX_ANGLE_Q6) {
    return false;
  }

  out.quality = packet[0] >> 2;
  out.startOfScan = start != 0;
  out.angleQ6 = angleQ6;
  out.distanceQ2 =
      static_cast<uint16_t>(packet[3]) |
      (static_cast<uint16_t>(packet[4]) << 8);

  return true;
}

static void discardSyncBytes(size_t count)
{
  if (count >= syncCount) {
    syncCount = 0;
    return;
  }

  memmove(syncBuffer, syncBuffer + count, syncCount - count);
  syncCount -= count;
}

static void processMeasurement(const Measurement &measurement)
{
  ++measurementsThisSecond;
  ++totalMeasurements;
  lastValidDataMs = millis();

  latestMeasurement = measurement;
  haveUnprintedMeasurement = true;

  if (measurement.distanceQ2 == 0) {
    ++zeroDistanceThisSecond;
  }

  if (measurement.startOfScan) {
    ++scanStartsThisSecond;

    const uint32_t nowUs = micros();
    if (lastScanStartUs != 0) {
      const uint32_t periodUs = nowUs - lastScanStartUs;
      if (periodUs > 0 && periodUs < 1000000UL) {
        scanFrequencyHz = 1000000.0f / periodUs;
      }
    }
    lastScanStartUs = nowUs;
  }
}

static void parseMeasurementBuffer()
{
  while (true) {
    if (measurementStreamSynchronized) {
      if (syncCount < MEASUREMENT_SIZE) {
        return;
      }

      Measurement measurement;
      if (decodeMeasurement(syncBuffer, measurement)) {
        discardSyncBytes(MEASUREMENT_SIZE);
        processMeasurement(measurement);
        continue;
      }

      measurementStreamSynchronized = false;
    }

    // Require two valid adjacent nodes to avoid false alignment.
    if (syncCount < MEASUREMENT_SIZE * 2) {
      return;
    }

    Measurement first;
    Measurement second;
    if (decodeMeasurement(syncBuffer, first) &&
        decodeMeasurement(syncBuffer + MEASUREMENT_SIZE, second)) {
      measurementStreamSynchronized = true;
      discardSyncBytes(MEASUREMENT_SIZE);
      processMeasurement(first);
      continue;
    }

    discardSyncBytes(1);
    ++malformedBytesThisSecond;
  }
}

static void feedMeasurementByte(uint8_t value)
{
  if (syncCount >= sizeof(syncBuffer)) {
    discardSyncBytes(1);
    measurementStreamSynchronized = false;
    ++malformedBytesThisSecond;
  }

  syncBuffer[syncCount++] = value;
  parseMeasurementBuffer();
}

static bool startNormalScan()
{
  drainPendingInput();

  if (!sendCommand(CMD_SCAN)) {
    Serial.println("SCAN command transmit failed");
    return false;
  }

  ResponseDescriptor descriptor;
  if (!readResponseDescriptor(descriptor, SCAN_DESCRIPTOR_TIMEOUT_MS)) {
    Serial.println("Timeout waiting for scan response descriptor");
    return false;
  }

  // Normal scan: multiple-response mode, 5-byte nodes, type 0x81.
  if (descriptor.dataType != RESP_MEASUREMENT ||
      descriptor.sendMode != 1 ||
      descriptor.payloadSize != MEASUREMENT_SIZE) {
    Serial.printf(
        "Unexpected scan descriptor: type=0x%02X mode=%u length=%lu\n",
        descriptor.dataType,
        descriptor.sendMode,
        static_cast<unsigned long>(descriptor.payloadSize));
    Serial.println("This scan mode does not match the 5-byte normal decoder.");
    return false;
  }

  Serial.println("SCANNING STARTED");
  scanning = true;
  lastValidDataMs = millis();
  lastStatsMs = millis();
  lastSamplePrintMs = millis();
  return true;
}

static void printLatestMeasurement()
{
  const float angleDegrees = latestMeasurement.angleQ6 / 64.0f;
  const float distanceMm = latestMeasurement.distanceQ2 / 4.0f;

  Serial.print("Angle: ");
  Serial.print(angleDegrees, 2);
  Serial.print(" deg | Distance: ");
  Serial.print(distanceMm, 2);
  Serial.print(" mm | Quality: ");
  Serial.println(latestMeasurement.quality);

  haveUnprintedMeasurement = false;
}

static void printStatistics(uint32_t nowMs)
{
  const uint32_t elapsedMs = nowMs - lastStatsMs;
  if (elapsedMs < STATS_INTERVAL_MS) {
    return;
  }

  const float measurementRate =
      1000.0f * measurementsThisSecond / elapsedMs;

  Serial.printf(
      "Stats: %.1f measurements/s, scan=%.2f Hz, "
      "zero-distance=%lu, malformed/resync bytes=%lu\n",
      measurementRate,
      scanFrequencyHz,
      static_cast<unsigned long>(zeroDistanceThisSecond),
      static_cast<unsigned long>(malformedBytesThisSecond));

  measurementsThisSecond = 0;
  zeroDistanceThisSecond = 0;
  malformedBytesThisSecond = 0;
  scanStartsThisSecond = 0;
  lastStatsMs = nowMs;
}

void setup()
{
  Serial.begin(115200);
  delay(300);

  Serial.println("\nRPLIDAR C1 TEST");
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1,
                    LIDAR_RX_PIN, LIDAR_TX_PIN);
  Serial.println("ESP32-P4 UART INITIALIZED");
  Serial.println("Waiting for LiDAR...");

  if (!readDeviceInfo()) {
    Serial.println("Check power, UART wiring, baud rate and logic levels.");
    return;
  }

  Serial.println("LIDAR CONNECTED");

  if (!readHealth()) {
    return;
  }

  if (!startNormalScan()) {
    return;
  }
}

void loop()
{
  if (!scanning) {
    delay(10);
    return;
  }

  while (LidarSerial.available() > 0) {
    const int value = LidarSerial.read();
    if (value < 0) {
      break;
    }
    feedMeasurementByte(static_cast<uint8_t>(value));
  }

  const uint32_t nowMs = millis();

  if (haveUnprintedMeasurement &&
      nowMs - lastSamplePrintMs >= SAMPLE_PRINT_INTERVAL_MS) {
    printLatestMeasurement();
    lastSamplePrintMs = nowMs;
  }

  printStatistics(nowMs);

  if (nowMs - lastValidDataMs >= 2000 &&
      nowMs - lastNoDataNoticeMs >= 2000) {
    Serial.println("No valid scan measurements received for 2 seconds.");
    lastNoDataNoticeMs = nowMs;
  }

  delay(1);
}
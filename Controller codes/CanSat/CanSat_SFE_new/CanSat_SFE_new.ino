/*
==========================================================
                  CANSAT MAIN FIRMWARE
==========================================================
Controller:  Raspberry Pi Pico
LoRa:        SX1278 Ra-01 #1 (UPLINK), SX1278 Ra-01 #2 (DOWNLINK)
Sensor:      GY-68 BMP180
Libraries:   RadioLib, SparkFun BMP180 (SFE_BMP180)

Fixes in this version:
  - Both CS pins are forced HIGH before any SPI traffic
    (prevents the two radios fighting on the shared bus).
  - Chip version register check with clear diagnostics.
  - Uplink uses interrupt-driven receive (startReceive)
    instead of a blocking receive() with timeout.
  - BMP180 now uses the SparkFun library.
  - Launch calibration: warm-up + 100-sample average,
    with an optional absolute pressure offset.
==========================================================
*/

#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include <SFE_BMP180.h>


// ========================================================
//                  PIN CONFIGURATION
// ========================================================

// UPLINK SX1278
#define UP_CS       17
#define UP_RST      14
#define UP_DIO0     2

// DOWNLINK SX1278
#define DOWN_CS     20
#define DOWN_RST    15
#define DOWN_DIO0   3

// SPI0
#define SPI_MISO    16
#define SPI_MOSI    19
#define SPI_SCK     18

// BMP180 I2C
#define BMP_SDA     4
#define BMP_SCL     5


// ========================================================
//                  LORA CONFIGURATION
// ========================================================

#define UPLINK_FREQ_MHZ      433.3
#define DOWNLINK_FREQ_MHZ    433.9

#define LORA_BANDWIDTH       125.0
#define LORA_SPREADING       9
#define LORA_CODING_RATE     7
#define LORA_SYNC_WORD       0x12
#define LORA_POWER           10
#define LORA_PREAMBLE        8

#define MAX_PACKET_LENGTH    200


// ========================================================
//                  SENSOR CALIBRATION
// ========================================================

// Launch site altitude above sea level (m)
#define ALTITUDE             23.0

// Offset = expected pressure - measured pressure (Pa).
// Leave at 0 if you have not measured it.
#define PRESSURE_OFFSET_PA   0.0

#define WARMUP_SAMPLES       20
#define CALIBRATION_SAMPLES  100


// ========================================================
//                  TIMING CONFIGURATION
// ========================================================

#define TELEMETRY_INTERVAL   5000

// Telemetry is paused while chat / photo packets are being relayed.
// It resumes this many ms after the LAST chat/photo packet.
#define TRANSFER_HOLD_MS     15000


// ========================================================
//                  STATUS LED (heartbeat)
// ========================================================

#define HEARTBEAT_PERIOD_MS   1000   // one blink every second
#define HEARTBEAT_FADE_MS     700    // how long the fade-out lasts

// Non-blocking: call this as often as possible from loop().
// The LED turns on at full brightness at the start of each second,
// fades smoothly to off, then stays off until the next second.
void updateHeartbeatLED() {

    unsigned long phase = millis() % HEARTBEAT_PERIOD_MS;

    if (phase < HEARTBEAT_FADE_MS) {
        // Squaring the level gives a smoother-looking fade to the eye.
        float level = 1.0 - (float)phase / HEARTBEAT_FADE_MS;
        analogWrite(LED_BUILTIN, (int)(255.0 * level * level));
    } else {
        analogWrite(LED_BUILTIN, 0);
    }
}


// ========================================================
//                  RADIO OBJECTS
// ========================================================

SX1278 uplinkRadio = new Module(
    UP_CS,
    UP_DIO0,
    UP_RST,
    RADIOLIB_NC,
    SPI,
    SPISettings(2000000, MSBFIRST, SPI_MODE0)
);

SX1278 downlinkRadio = new Module(
    DOWN_CS,
    DOWN_DIO0,
    DOWN_RST,
    RADIOLIB_NC,
    SPI,
    SPISettings(2000000, MSBFIRST, SPI_MODE0)
);


// ========================================================
//                  BMP180 OBJECT
// ========================================================

SFE_BMP180 bmp;


// ========================================================
//                  GLOBAL VARIABLES
// ========================================================

float temperatureC = 0;
int32_t pressurePa = 0;
float altitudeM = 0;

float launchPressurePa = 0;
float seaLevelPressurePa = 0;

uint32_t telemetrySequence = 0;
unsigned long lastTelemetryTime = 0;

// Transfer mode (chat / photo relay in progress -> telemetry stopped)
bool transferMode = false;
unsigned long lastAppPacketTime = 0;

uint32_t receivedPackets = 0;
uint32_t forwardedPackets = 0;
uint32_t failedTransmissions = 0;

// Set by interrupt when the uplink radio received a packet
volatile bool uplinkReceivedFlag = false;

void setUplinkFlag() {
    uplinkReceivedFlag = true;
}


// ========================================================
//                  INITIALIZE SENSOR
// ========================================================

bool initializeBMP180() {

    Serial.println();
    Serial.println("Initializing BMP180...");

    Wire.setSDA(BMP_SDA);
    Wire.setSCL(BMP_SCL);

    // begin() calls Wire.begin() and loads the factory coefficients
    if (!bmp.begin()) {
        Serial.println("ERROR: BMP180 not detected!");
        return false;
    }

    Serial.println("BMP180 initialized successfully.");
    return true;
}


// ========================================================
//             BMP180 RAW MEASUREMENT
// ========================================================

// Returns temperature in C and pressure in Pa.
// Returns false if any step fails.
bool readBMP(double &tempC, double &presPa) {

    int wait = bmp.startTemperature();
    if (wait == 0) return false;
    delay(wait);
    if (!bmp.getTemperature(tempC)) return false;

    wait = bmp.startPressure(3);   // 3 = highest resolution
    if (wait == 0) return false;
    delay(wait);

    double hPa;
    if (!bmp.getPressure(hPa, tempC)) return false;

    presPa = hPa * 100.0 + PRESSURE_OFFSET_PA;
    return true;
}


// ========================================================
//             CALIBRATE LAUNCH PRESSURE
// ========================================================

void calibrateLaunchPressure() {

    Serial.println();
    Serial.println("Calibrating launch pressure... keep the CanSat still.");

    double t, p;

    // Discard the first readings while the sensor settles
    for (int i = 0; i < WARMUP_SAMPLES; i++) {
        readBMP(t, p);
        delay(50);
    }

    double pressureSum = 0;
    int validSamples = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {

        if (readBMP(t, p) && p > 30000 && p < 120000) {
            pressureSum += p;
            validSamples++;
        }

        delay(20);
    }

    if (validSamples > 0) {
        launchPressurePa = pressureSum / validSamples;
        Serial.print("Launch Pressure: ");
        Serial.print(launchPressurePa);
        Serial.println(" Pa");
    } else {
        launchPressurePa = 101325;
        Serial.println("WARNING: Using standard atmospheric pressure.");
    }

    // Sea-level pressure, calculated ONCE from the known site altitude
    if (validSamples > 0) {
        seaLevelPressurePa = bmp.sealevel(launchPressurePa, ALTITUDE);
    } else {
        seaLevelPressurePa = 101325;
    }

    Serial.print("Sea-Level Pressure: ");
    Serial.print(seaLevelPressurePa / 100.0);
    Serial.println(" hPa");
}


// ========================================================
//                  READ BMP180
// ========================================================

void readSensorData() {

    double t, p;

    if (readBMP(t, p)) {
        temperatureC = t;
        pressurePa = (int32_t)p;
        altitudeM = bmp.altitude(p, seaLevelPressurePa);
    } else {
        Serial.println("BMP180 read failed, keeping last values.");
    }

    Serial.println();
    Serial.println("========== SENSOR DATA ==========");

    Serial.print("Temperature: ");
    Serial.print(temperatureC);
    Serial.println(" C");

    Serial.print("Pressure: ");
    Serial.print(pressurePa / 100.0);
    Serial.println(" hPa");

    Serial.print("Altitude (above sea level): ");
    Serial.print(altitudeM);
    Serial.println(" m");

    Serial.println("=================================");
}


// ========================================================
//          CHIP CHECK (SX127x version register)
// ========================================================

// Reads register 0x42. An SX1276/77/78/79 returns 0x12.
uint8_t readChipVersion(int cs, int rst) {

    digitalWrite(rst, LOW);
    delay(10);
    digitalWrite(rst, HIGH);
    delay(20);

    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    SPI.transfer(0x42 & 0x7F);
    uint8_t version = SPI.transfer(0x00);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();

    return version;
}

bool checkChip(const char* name, int cs, int rst) {

    uint8_t v = readChipVersion(cs, rst);

    Serial.print(name);
    Serial.print(" version register: 0x");
    Serial.println(v, HEX);

    if (v == 0x12) {
        return true;
    }

    if (v == 0x00 || v == 0xFF) {
        Serial.println("  -> No response. Check 3.3V power, GND, SCK/MOSI/MISO, CS and RESET wiring.");
    } else {
        Serial.println("  -> Unexpected value. This may not be an SX127x chip (Ra-01S is SX1268).");
    }

    return false;
}


// ========================================================
//                  INITIALIZE LORA
// ========================================================

bool initializeLoRa() {

    Serial.println();
    Serial.println("Checking LoRa chips...");

    bool upOk   = checkChip("UPLINK  ", UP_CS, UP_RST);
    bool downOk = checkChip("DOWNLINK", DOWN_CS, DOWN_RST);

    if (!upOk || !downOk) {
        return false;
    }

    Serial.println();
    Serial.println("Initializing UPLINK LoRa...");

    int state = uplinkRadio.begin(
        UPLINK_FREQ_MHZ,
        LORA_BANDWIDTH,
        LORA_SPREADING,
        LORA_CODING_RATE,
        LORA_SYNC_WORD,
        LORA_POWER,
        LORA_PREAMBLE
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("UPLINK initialization failed: ");
        Serial.println(state);
        return false;
    }

    Serial.println("UPLINK initialized successfully.");

    Serial.println();
    Serial.println("Initializing DOWNLINK LoRa...");

    state = downlinkRadio.begin(
        DOWNLINK_FREQ_MHZ,
        LORA_BANDWIDTH,
        LORA_SPREADING,
        LORA_CODING_RATE,
        LORA_SYNC_WORD,
        LORA_POWER,
        LORA_PREAMBLE
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("DOWNLINK initialization failed: ");
        Serial.println(state);
        return false;
    }

    Serial.println("DOWNLINK initialized successfully.");

    // Enable CRC on both radios
    uplinkRadio.setCRC(true);
    downlinkRadio.setCRC(true);

    // Interrupt when the uplink radio receives a packet
    uplinkRadio.setPacketReceivedAction(setUplinkFlag);

    Serial.println();
    Serial.println("Both LoRa modules are ready.");

    return true;
}


// ========================================================
//             UPLINK RECEIVE CONTROL
// ========================================================

void startUplinkReceive() {

    int state = uplinkRadio.startReceive();

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("UPLINK startReceive failed: ");
        Serial.println(state);
    }
}


// ========================================================
//             TRANSMIT THROUGH DOWNLINK
// ========================================================

bool transmitDownlink(const char* packet) {

    // Keep the uplink receiver in standby
    // during downlink transmission.
    uplinkRadio.standby();

    Serial.println();
    Serial.println("DOWNLINK TRANSMISSION:");
    Serial.println(packet);

    int state = downlinkRadio.transmit(packet);

    bool success = (state == RADIOLIB_ERR_NONE);

    if (success) {
        Serial.println("DOWNLINK TX SUCCESS");
    } else {
        Serial.print("DOWNLINK TX FAILED: ");
        Serial.println(state);
        failedTransmissions++;
    }

    // Resume listening on the uplink
    startUplinkReceive();
    uplinkReceivedFlag = false;

    return success;
}


// ========================================================
//                  SEND TELEMETRY
// ========================================================

void sendTelemetry() {

    readSensorData();

    telemetrySequence++;

    char packet[MAX_PACKET_LENGTH];

    snprintf(
        packet,
        sizeof(packet),
        "TEL|ID=CANSAT|SEQ=%lu|UPTIME=%lu|TEMP_C=%.2f|PRESSURE_PA=%ld|ALT_M=%.2f",
        (unsigned long)telemetrySequence,
        (unsigned long)millis(),
        temperatureC,
        (long)pressurePa,
        altitudeM
    );

    Serial.println();
    Serial.println("Sending telemetry...");

    if (transmitDownlink(packet)) {
        Serial.println("Telemetry delivered to RF channel.");
    }
}


// ========================================================
//             RECEIVE GROUND STATION PACKETS
// ========================================================

void receiveUplinkPackets() {

    uplinkReceivedFlag = false;

    String receivedPacket;
    int state = uplinkRadio.readData(receivedPacket);

    if (state == RADIOLIB_ERR_NONE) {

        receivedPackets++;

        Serial.println();
        Serial.println("========== UPLINK RECEIVED ==========");

        Serial.print("Packet: ");
        Serial.println(receivedPacket);

        Serial.print("RSSI: ");
        Serial.print(uplinkRadio.getRSSI());
        Serial.println(" dBm");

        Serial.print("SNR: ");
        Serial.print(uplinkRadio.getSNR());
        Serial.println(" dB");

        Serial.println("=====================================");

        // Forward only application packets
        if (receivedPacket.startsWith("APP|")) {

            // Chat or photo traffic: stop telemetry until it goes quiet
            lastAppPacketTime = millis();
            if (!transferMode) {
                transferMode = true;
                Serial.println("TRANSFER MODE ON: telemetry paused.");
            }

            if (receivedPacket.length() <= MAX_PACKET_LENGTH) {

                Serial.println("Forwarding packet...");

                if (transmitDownlink(receivedPacket.c_str())) {
                    forwardedPackets++;
                    Serial.println("Packet forwarded successfully.");
                }

                // transmitDownlink() already restarted receive
                return;

            } else {
                Serial.println("Packet too large. Rejected.");
            }
        } else {
            Serial.println("Unknown packet type. Ignored.");
        }
    }
    else if (state != RADIOLIB_ERR_RX_TIMEOUT &&
             state != RADIOLIB_ERR_CRC_MISMATCH) {

        Serial.print("UPLINK RX ERROR: ");
        Serial.println(state);
    }

    // Keep listening
    startUplinkReceive();
}


// ========================================================
//                  PRINT STATISTICS
// ========================================================

void printStatistics() {

    Serial.println();
    Serial.println("========== CANSAT STATISTICS ==========");

    Serial.print("Received Packets: ");
    Serial.println(receivedPackets);

    Serial.print("Forwarded Packets: ");
    Serial.println(forwardedPackets);

    Serial.print("Failed Transmissions: ");
    Serial.println(failedTransmissions);

    Serial.println("=======================================");
}


// ========================================================
//                       SETUP
// ========================================================

void setup() {

    Serial.begin(115200);

    // Status LED: solid ON during startup, heartbeat once running
    pinMode(LED_BUILTIN, OUTPUT);
    analogWriteRange(255);
    digitalWrite(LED_BUILTIN, HIGH);

    delay(2000);

    Serial.println();
    Serial.println("===================================");
    Serial.println("       CANSAT SYSTEM STARTUP       ");
    Serial.println("===================================");

    // IMPORTANT: deselect both radios BEFORE any SPI traffic,
    // otherwise they both answer on the shared MISO line.
    pinMode(UP_CS, OUTPUT);
    digitalWrite(UP_CS, HIGH);

    pinMode(DOWN_CS, OUTPUT);
    digitalWrite(DOWN_CS, HIGH);

    pinMode(UP_RST, OUTPUT);
    digitalWrite(UP_RST, HIGH);

    pinMode(DOWN_RST, OUTPUT);
    digitalWrite(DOWN_RST, HIGH);

    // Initialize SPI0
    SPI.setRX(SPI_MISO);
    SPI.setTX(SPI_MOSI);
    SPI.setSCK(SPI_SCK);
    SPI.begin();

    Serial.println("SPI initialized.");

    // Initialize BMP180
    if (!initializeBMP180()) {
        Serial.println("SENSOR ERROR!");
        while (true) {
            delay(1000);
        }
    }

    // Calibrate pressure at launch location
    calibrateLaunchPressure();

    // Initialize both LoRa modules
    if (!initializeLoRa()) {
        Serial.println("LORA ERROR!");
        while (true) {
            delay(1000);
        }
    }

    // Start listening for ground station packets
    startUplinkReceive();

    Serial.println();
    Serial.println("CANSAT INITIALIZATION COMPLETE.");
    Serial.println("System is operational.");
    Serial.println();

    lastTelemetryTime = millis();
}


// ========================================================
//                        LOOP
// ========================================================

void loop() {

    // 0. Heartbeat LED (blink every 1 s, then fade out)
    updateHeartbeatLED();

    // 1. Handle Ground Station packets
    if (uplinkReceivedFlag) {
        receiveUplinkPackets();
    }

    // 2. Leave transfer mode when chat/photo traffic has stopped
    if (transferMode && (millis() - lastAppPacketTime >= TRANSFER_HOLD_MS)) {
        transferMode = false;
        lastTelemetryTime = millis();
        Serial.println("TRANSFER MODE OFF: telemetry resumed.");
    }

    // 3. Send telemetry periodically (never during a transfer)
    if (!transferMode && millis() - lastTelemetryTime >= TELEMETRY_INTERVAL) {
        lastTelemetryTime = millis();
        sendTelemetry();
    }

    // 4. Print statistics every 30 seconds
    static unsigned long lastStatsTime = 0;

    if (millis() - lastStatsTime >= 30000) {
        lastStatsTime = millis();
        printStatistics();
    }
}

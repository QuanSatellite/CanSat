/*
==========================================================
              CANSAT GROUND STATION FIRMWARE
==========================================================
Controller:  ESP32 DevKit V1
LoRa:        SX1268 Ra-01S
Library:     RadioLib

Functions:
    1. Receive CanSat telemetry.
    2. Send messages to the CanSat.
    3. Receive forwarded messages.
    4. Send received data to the laptop.
    5. Switch between uplink and downlink frequencies.
    6. Report RSSI and SNR.
==========================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>


// ========================================================
//              GROUND STATION IDENTIFICATION
// ========================================================

// CHANGE THESE VALUES FOR GROUND STATION 2
#define STATION_ID  "GS1"
#define PEER_ID     "GS2"


// ========================================================
//                  ESP32 PIN CONFIGURATION
// ========================================================

#define LORA_SCK     18
#define LORA_MISO    19
#define LORA_MOSI    23

#define LORA_NSS     27
#define LORA_RST     14
#define LORA_BUSY    26
#define LORA_DIO1    25

#define LORA_RXEN    32
#define LORA_TXEN    33


// ========================================================
//                  LORA CONFIGURATION
// ========================================================

// Frequencies are in MHz (RadioLib expects MHz as float)
#define UPLINK_FREQ      433.3
#define DOWNLINK_FREQ    433.9

#define LORA_BW          125.0   // kHz
#define LORA_SF          9
#define LORA_CR          7       // 4/7
#define LORA_SYNC        0x12
#define LORA_POWER       10      // dBm
#define LORA_PREAMBLE    8

#define MAX_PACKET_SIZE  200


// ========================================================
//                  RADIO OBJECT
// ========================================================

SX1268 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);


// ========================================================
//                  GLOBAL VARIABLES
// ========================================================

volatile bool receivedFlag = false;

uint32_t messageSequence = 0;
String serialBuffer = "";

uint32_t receivedPackets = 0;
uint32_t transmittedPackets = 0;
uint32_t failedPackets = 0;


// ========================================================
//                  RADIO INTERRUPT
// ========================================================

#if defined(ESP32)
void ARDUINO_ISR_ATTR onRadioReceived() {
    receivedFlag = true;
}
#else
void onRadioReceived() {
    receivedFlag = true;
}
#endif


// ========================================================
//                  INITIALIZE RADIO
// ========================================================

bool initializeRadio() {

    Serial.println();
    Serial.println("Initializing SX1268...");

    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

    // External RF switch pins (must be set before begin())
    radio.setRfSwitchPins(LORA_RXEN, LORA_TXEN);

    // begin(freq MHz, bw kHz, sf, cr, syncWord, power dBm, preamble, tcxoVoltage)
    // tcxoVoltage = 0 -> standard crystal (Ai-Thinker Ra-01S), no TCXO
    int state = radio.begin(
        DOWNLINK_FREQ,
        LORA_BW,
        LORA_SF,
        LORA_CR,
        LORA_SYNC,
        LORA_POWER,
        LORA_PREAMBLE,
        0.0
    );

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("Radio initialization failed: ");
        Serial.println(state);
        return false;
    }

    Serial.println("SX1268 initialized successfully.");

    // Use external RXEN/TXEN pins, not DIO2, as RF switch
    state = radio.setDio2AsRfSwitch(false);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("RF switch configuration failed: ");
        Serial.println(state);
        return false;
    }

    // 2-byte CRC
    state = radio.setCRC(2);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("CRC configuration failed: ");
        Serial.println(state);
        return false;
    }

    // Interrupt on DIO1 (RX done)
    radio.setDio1Action(onRadioReceived);

    Serial.println("Radio configuration completed.");
    return true;
}


// ========================================================
//                  START RECEIVING
// ========================================================

void startReceiving() {

    int state = radio.startReceive();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.println("Listening on DOWNLINK frequency.");
    } else {
        Serial.print("RX initialization error: ");
        Serial.println(state);
    }
}


// ========================================================
//              PROCESS RECEIVED PACKETS
// ========================================================

void processReceivedPacket() {

    receivedFlag = false;

    String receivedData;
    int state = radio.readData(receivedData);

    if (state == RADIOLIB_ERR_NONE) {

        receivedPackets++;

        float rssi = radio.getRSSI();
        float snr  = radio.getSNR();

        Serial.println();
        Serial.println("========== PACKET RECEIVED ==========");
        Serial.print("Data: ");
        Serial.println(receivedData);
        Serial.print("RSSI: ");
        Serial.print(rssi);
        Serial.println(" dBm");
        Serial.print("SNR: ");
        Serial.print(snr);
        Serial.println(" dB");
        Serial.println("=====================================");

        bool displayPacket = false;

        // Telemetry packets
        if (receivedData.startsWith("TEL|")) {
            displayPacket = true;
        }

        // Application packets
        else if (receivedData.startsWith("APP|")) {

            String ownSource    = "SRC=" + String(STATION_ID);
            String ownDest      = "DST=" + String(STATION_ID);
            String broadcastDst = "DST=ALL";

            // Ignore packets originally sent by this station
            if (receivedData.indexOf(ownSource) >= 0) {
                displayPacket = false;
            }
            // Packets for this station or broadcast
            else if (receivedData.indexOf(ownDest) >= 0 ||
                     receivedData.indexOf(broadcastDst) >= 0) {
                displayPacket = true;
            }
        }

        // Send to laptop
        if (displayPacket) {
            Serial.print("RX|");
            Serial.print(rssi, 1);
            Serial.print("|");
            Serial.print(snr, 1);
            Serial.print("|");
            Serial.println(receivedData);
        }
    }
    else if (state == RADIOLIB_ERR_CRC_MISMATCH) {
        Serial.println("CRC ERROR: Invalid packet.");
    }
    else {
        Serial.print("Packet reading error: ");
        Serial.println(state);
    }

    // Return to receiving mode
    startReceiving();
}


// ========================================================
//              TRANSMIT THROUGH UPLINK
// ========================================================

bool transmitUplink(String packet) {

    if (packet.length() == 0) {
        return false;
    }

    if (packet.length() > MAX_PACKET_SIZE) {
        Serial.println("ERROR: Packet too large.");
        return false;
    }

    Serial.println();
    Serial.println("========== UPLINK TRANSMISSION ==========");

    // Leave receiving mode
    radio.standby();

    // Switch to UPLINK frequency (MHz)
    int state = radio.setFrequency(UPLINK_FREQ);

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("Frequency switching failed: ");
        Serial.println(state);
        failedPackets++;
        startReceiving();
        return false;
    }

    Serial.print("Sending: ");
    Serial.println(packet);

    // Blocking transmit
    state = radio.transmit(packet);

    bool success = false;

    if (state == RADIOLIB_ERR_NONE) {
        transmittedPackets++;
        success = true;
        Serial.println("UPLINK SUCCESS.");
    } else {
        failedPackets++;
        Serial.print("UPLINK FAILED: ");
        Serial.println(state);
    }

    // Return to DOWNLINK frequency
    radio.standby();

    state = radio.setFrequency(DOWNLINK_FREQ);

    if (state != RADIOLIB_ERR_NONE) {
        Serial.print("ERROR: Cannot restore downlink frequency: ");
        Serial.println(state);
        return success;
    }

    Serial.println("Returning to DOWNLINK...");

    startReceiving();

    // Clear any stale flag caused by the TX-done interrupt
    receivedFlag = false;

    return success;
}


// ========================================================
//                  SEND CHAT MESSAGE
// ========================================================

void sendChatMessage(String message) {

    message.trim();

    if (message.length() == 0) {
        return;
    }

    // Keep packet delimiters intact
    message.replace("|", "/");

    messageSequence++;

    String packet =
        "APP|SRC=" + String(STATION_ID) +
        "|DST=" + String(PEER_ID) +
        "|TYPE=CHAT" +
        "|SEQ=" + String(messageSequence) +
        "|DATA=" + message;

    Serial.println();
    Serial.println("Preparing CHAT packet...");

    transmitUplink(packet);
}


// ========================================================
//                  PROCESS SERIAL COMMANDS
// ========================================================

void processSerialCommand(String command) {

    command.trim();

    if (command.length() == 0) {
        return;
    }

    // STATUS
    if (command == "STATUS") {

        Serial.println();
        Serial.println("========== GROUND STATION STATUS ==========");
        Serial.print("Station: ");
        Serial.println(STATION_ID);
        Serial.print("Peer: ");
        Serial.println(PEER_ID);
        Serial.print("Received: ");
        Serial.println(receivedPackets);
        Serial.print("Transmitted: ");
        Serial.println(transmittedPackets);
        Serial.print("Failed: ");
        Serial.println(failedPackets);
        Serial.println("===========================================");
        return;
    }

    // RAW application packet
    if (command.startsWith("RAW ")) {

        String packet = command.substring(4);

        if (!packet.startsWith("APP|")) {
            Serial.println("RAW packets must start with APP|");
            return;
        }

        transmitUplink(packet);
        return;
    }

    // CHAT message
    if (command.startsWith("CHAT ")) {
        sendChatMessage(command.substring(5));
        return;
    }

    if (command.startsWith("CHAT:")) {
        sendChatMessage(command.substring(5));
        return;
    }

    // Any other text is a chat message
    sendChatMessage(command);
}


// ========================================================
//              READ DATA FROM LAPTOP
// ========================================================

void processSerialInput() {

    while (Serial.available()) {

        char incomingChar = Serial.read();

        if (incomingChar == '\r') {
            continue;
        }

        if (incomingChar == '\n') {

            if (serialBuffer.length() > 0) {
                processSerialCommand(serialBuffer);
                serialBuffer = "";
            }
        }
        else if (serialBuffer.length() < 220) {
            serialBuffer += incomingChar;
        }
        else {
            serialBuffer = "";
            Serial.println("ERROR: Serial command too long.");
        }
    }
}


// ========================================================
//                      SETUP
// ========================================================

void setup() {

    Serial.begin(115200);
    delay(2000);

    Serial.println();
    Serial.println("======================================");
    Serial.println("       CANSAT GROUND STATION          ");
    Serial.println("======================================");

    Serial.print("Station ID: ");
    Serial.println(STATION_ID);
    Serial.print("Peer ID: ");
    Serial.println(PEER_ID);

    if (!initializeRadio()) {
        Serial.println("RADIO INITIALIZATION FAILED.");
        while (true) {
            delay(1000);
        }
    }

    Serial.println();
    Serial.println("Ground Station Ready.");
    Serial.println("Commands:");
    Serial.println("CHAT Hello");
    Serial.println("RAW APP|...");
    Serial.println("STATUS");
    Serial.println();

    startReceiving();
}


// ========================================================
//                       LOOP
// ========================================================

void loop() {

    // 1. Check incoming packets from CanSat
    if (receivedFlag) {
        processReceivedPacket();
    }

    // 2. Check laptop commands
    processSerialInput();
}
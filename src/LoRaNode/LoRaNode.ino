/**
 * @file LoRaNode.ino
 * @brief Main implementation of secure LoRa mesh network node
 *
 * Implements a mesh network node using LoRa radio for communication.
 * Features:
 * - Secure communication using ECC or DH1024 key exchange and AES encryption
 * - Mesh routing with hop limit
 * - Node discovery and timeout management
 * - Optional WiFi gateway functionality with MySQL database logging
 * - Temperature sensor readings
 * - OLED display interface
 *
 * Designed for Heltec WiFi LoRa 32 V3 board using ESP32.
 * Using unofficial Heltec LoRa Library: https://github.com/ropg/Heltec_ESP32_LoRa_v3
 *
 * @author Jacob Biggs
 */

// Turns the 'PRG' button into the power button, long press is off
#define HELTEC_POWER_BUTTON // must be before "#include <heltec_unofficial.h>"

#include <heltec_unofficial.h>
#include <map>
#include <WiFi.h>
#include <MySQL.h>
#include "secrets.h"
#include "ECC.h"
#include "Encryption.h"
#include "profiling.h"

#define KEY_LENGTH 32 //32 for ECC, 128 for DH1024
#define PRIV_KEY_LENGTH 32


bool WifiEnabled = 0; // Disable wifi here, 1 for gateway node 0 for end node,
WiFiClient client;

MySQL sql(&client, dbHost, dbPort);
#define MAX_QUERY_LEN 128
bool SQL_connection_status;

// Pause between transmited packets in seconds.
// Set to zero to only transmit a packet when pressing the user button
// Will not exceed 1% duty cycle, even if you set a lower value.
#define PAUSE 300

// Frequency in MHz. Keep the decimal point to designate float.
// Check your own rules and regulations to see what is legal where you are.
#define FREQUENCY 866.3 // for Europe
// #define FREQUENCY           905.2       // for US

// LoRa bandwidth. Keep the decimal point to designate float.
// Allowed values are 7.8, 10.4, 15.6, 20.8, 31.25, 41.7, 62.5, 125.0, 250.0 and 500.0 kHz.
#define BANDWIDTH 250.0

// Number from 5 to 12. Higher means slower but higher "processor gain",
// meaning (in nutshell) longer range and more robust against interference.
#define SPREADING_FACTOR 9

// Transmit power in dBm. 0 dBm = 1 mW, enough for tabletop-testing. This value can be
// set anywhere between -9 dBm (0.125 mW) to 22 dBm (158 mW). Note that the maximum ERP
// (which is what your antenna maximally radiates) on the EU ISM band is 25 mW, and that
// transmissting without an antenna can damage your hardware.
#define TRANSMIT_POWER 0

#define MAX_LOG_ENTRIES 5
#define FONT_HEIGHT 10 // Guessing at the moment


/**
 * @brief Type of packet being transmitted in the mesh network
 */
enum PacketType {
    BROADCAST,      ///< Broadcast packet to all nodes
    ACK,           ///< Acknowledgment packet for key exchange
    SECURE,        ///< Encrypted packet using shared key
    DIRECT_COMM    ///< Direct communication packet
};

/**
 * @brief Type of data contained in the packet payload
 */
enum DataType {
    FLOAT,          ///< Single precision floating point data
    UINT64,         ///< 64-bit unsigned integer data
    KEY,            ///< Public key data for key exchange
    ENCRYPTED_FLOAT ///< AES-encrypted float data
};

/**
 * @brief Network packet structure for mesh communication
 *
 * Contains routing information, payload data, and packet metadata.
 * Uses a union for different data types to optimize memory usage.
 */
struct Packet {
    uint64_t senderId;      ///< ID of sending node
    uint64_t receiverId;    ///< ID of receiving node
    union {
        float floatData;    ///< Unencrypted float data
        uint64_t uint64Data; ///< Unencrypted integer data
        uint8_t keyData[KEY_LENGTH];       ///< Public key data (128bytes/256 bits)
        uint8_t encryptedData[AES_BLOCK_SIZE]; ///< AES-encrypted data (16 bytes)
    } data;
    int hopCount;          ///< Current hop count for routing
    PacketType packetType; ///< Type of packet
    DataType dataType;     ///< Type of data in payload
};

/**
 * @brief Information about a node in the mesh network
 *
 * Stores node status, connectivity info, and security details
 * for network management and routing.
 */
struct NodeInfo {
    uint64_t nodeId;        ///< Unique identifier of the node
    float rssi;            ///< Signal strength of last communication
    unsigned long lastBroadcastTime; ///< Timestamp of last broadcast
    bool gatewayNode;      ///< Whether node has WiFi gateway capability
    bool secured;          ///< Whether secure communication is established
    std::array<uint8_t, KEY_LENGTH> publicKey; ///< Node's public key
};

/**
 * @brief Operating states of the node
 */
enum State {
    NORMAL,         ///< Regular packet receiving/sending mode
    SELECTING_NODE, ///< UI state for selecting target node
    SLEEP          ///< Power saving mode
};

//uint8_t privateKey[PRIV_KEY_LENGTH];
//uint8_t publicKey[KEY_LENGTH];
std::array<uint8_t, PRIV_KEY_LENGTH> privateKey;
std::array<uint8_t, KEY_LENGTH> publicKey;

// Define routing table
std::map <uint64_t, NodeInfo> nodeList;
const int MAX_HOPS = 1;
unsigned long lastTimeoutCheck = 0;
//unsigned long BROADCAST_TIME = 60000 + random(-5000, 5000); // 1 minute    300000; //5 minutes
unsigned long BROADCAST_TIME = 900000 + random(-30000, 30000); // roughly 15 minutes
unsigned long lastBroadcast = 0;
unsigned long lastSQLBroadcast = 0;
bool firstLoop;

uint64_t chipId = 0;
String rxdata; // Recieved data buffer
size_t rxDataLength = 0;

volatile bool rxFlag = false;
float temp;

uint64_t last_tx = 0;
uint64_t tx_time;
uint64_t minimum_pause;

State current_state = NORMAL;
State prevState = NORMAL;
static bool justSwitched = false;
int currentNodeIndex = 0;
int numNodes = 0;

String logBuffer[MAX_LOG_ENTRIES];
int logStartIndex = 0;
int logEndIndex = 0;
int logEntryCount = 0;
int logScrollOffset = 0;

/**
 * @brief Creates a packet with float data
 * @param senderId ID of sending node
 * @param recvId ID of receiving node
 * @param data Float data to include in packet
 * @param hopCount Current hop count of packet
 * @param type Type of packet (BROADCAST, ACK, etc.)
 * @param dataType Type of data being sent
 * @return Vector containing the serialized packet
 *
 * Serializes packet components into a byte vector for transmission.
 * Handles proper memory allocation and byte ordering.
 */
std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, float data, int hopCount, PacketType type, DataType dataType);

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const std::array<uint8_t, AES_BLOCK_SIZE> &data, int hopCount,
             PacketType type, DataType dataType);

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const uint8_t *data, size_t dataSize, int hopCount, PacketType type,
             DataType dataType);

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const std::vector <uint8_t> &data, int hopCount, PacketType type,
             DataType dataType);

/**
 * @brief Adds a new entry to the circular log buffer on display
 * @param entry The string entry to add to the log
 *
 * Manages a circular buffer of log entries, overwriting oldest entries when full.
 * Updates log indices and count to maintain proper circular buffer operation.
 */
void addLogEntry(const String &entry) {
    logBuffer[logEndIndex] = entry;
    logEndIndex = (logEndIndex + 1) % MAX_LOG_ENTRIES;
    if (logEntryCount < MAX_LOG_ENTRIES) {
        logEntryCount++;
    } else {
        logStartIndex = (logStartIndex + 1) % MAX_LOG_ENTRIES;
    }
}


/**
 * @brief Draws the log entries and temperature on the display
 *
 * Clears the display, draws a header with the current temperature,
 * and displays the most recent log entries in the buffer.
 * Handles scrolling and proper spacing of entries.
 */
void drawLog() {
    display.clear();
    display.setTextAlignment(TEXT_ALIGN_LEFT);
    String header = "Packet Log:           " + String(heltec_temperature()) + "°C";
    display.drawString(0, 0, header);
    display.drawLine(0, FONT_HEIGHT + 1, display.getWidth(), FONT_HEIGHT + 1);

    int y = FONT_HEIGHT + 3; // Use the font height to determine the starting y position
    int index = (logStartIndex + logScrollOffset) % MAX_LOG_ENTRIES;
    for (int i = 0; i < logEntryCount && y < display.getHeight(); i++) {
        display.drawString(0, y, logBuffer[index]);
        y += FONT_HEIGHT; // Use the font height to determine the spacing
        index = (index + 1) % MAX_LOG_ENTRIES;
    }

    display.display();
}

/**
 * @brief Displays a progress bar with a label
 * @param current Current progress value
 * @param total Total progress value
 * @param label Text label to display above progress bar
 *
 * Calculates percentage completion and draws a visual progress bar
 * with the specified label centered above it.
 */
void drawProgressBar(int current, int total, String label) {
    int progress = (current * 100) / total;
    // draw the progress bar
    display.cls();
    display.drawProgressBar(0, 32, 120, 10, progress);

    // draw the percentage as String
    display.setTextAlignment(TEXT_ALIGN_CENTER);
    // display.drawString(64, 15, String(progress) + "%");
    display.drawString(64, 15, label);
    display.display();
}

/**
 * @brief Initializes the LoRa mesh network node
 *
 * Sets up the device hardware and configures:
 * - CPU frequency to 240MHz for optimal performance
 * - Display initialization and configuration
 * - ECC key pair generation
 * - LoRa radio parameters (frequency, bandwidth, spreading factor)
 * - WiFi and MySQL connection (if enabled)
 * - Chip ID retrieval
 * - Temperature sensor
 * - Initial radio receive mode
 *
 * Shows progress using progress bar on display during initialization steps.
 * If running any initial unit tests, they should be called here.
 */
void setup() {

    // Increase stack size for Diffie-Hellman operations (ESP32 specific)
    // Set the Arduino stack size to 16KB (default is 8KB)
    setCpuFrequencyMhz(240); // Run at full speed
    // For progress bar
    int totalSteps = 8;
    if (WifiEnabled) {
        totalSteps += 3;
    }
    int currentStep = 0;
    heltec_setup();
    Serial.println();
    display.init();
    display.flipScreenVertically();
    display.setFont(ArialMT_Plain_10);

    // Generate keys
    Serial.print("Init DH");

    //Traditional Diffie-Hellman Unit Tests. Uncomment if using DH1024, comment for ECC
    //DH::init(); //calculates mu and inits prime and generator
    //profile_diffie_hellman(54);
    //test_division();
    //test_small_mu();
    //test_barrett_reduction();
    //test_dh_consistency();
    //testSmallDH();
    //test_dh_known_values();
    //testFullDH();

    //ECC Unit Tests (kept in ECDH_unit_tests.h -- run on PC/standalone, not at boot)
    //extended_test();
    //local_test();

    Serial.print("Generating Keys");
    auto keys = generate_keys();
    privateKey = keys.first;
    publicKey = keys.second;

    /*
    // Debug: Print the keys
    Serial.println("Private Key:");
    for (const auto &byte : privateKey)
    {
        Serial.printf("%02X", byte);
    }
    Serial.println();

    Serial.println("Public Key:");
    for (const auto &byte : publicKey)
    {
        Serial.printf("%02X", byte);
    }
    Serial.println();
    */


    // Initialise Radio
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "Radio Initialising...");
    // both.println("Radio Initialising...");
    RADIOLIB_OR_HALT(radio.begin());
    // Set the callback function for recieved packets
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "Setting Callback Function...");
    radio.setDio1Action(rx);

    // Set radio parameters
    // both.printf("Frequency: %.2f MHz\n", FREQUENCY);
    RADIOLIB_OR_HALT(radio.setFrequency(FREQUENCY));
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "Frequency: " + String(FREQUENCY) + " MHz");
    // both.printf("Bandwidth: %.1f kHz\n", BANDWIDTH);
    RADIOLIB_OR_HALT(radio.setBandwidth(BANDWIDTH));
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "Bandwidth: " + String(BANDWIDTH) + " kHz");
    // both.printf("Spreading Factor: %i\n", SPREADING_FACTOR);
    RADIOLIB_OR_HALT(radio.setSpreadingFactor(SPREADING_FACTOR));
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "Spreading Factor: " + String(SPREADING_FACTOR));
    // both.printf("TX power: %i dBm\n", TRANSMIT_POWER);
    RADIOLIB_OR_HALT(radio.setOutputPower(TRANSMIT_POWER));
    currentStep++;
    delay(500);
    drawProgressBar(currentStep, totalSteps, "TX power: " + String(TRANSMIT_POWER) + " dBm");
    // display.cls();

    if (WifiEnabled) {
        // Connect to WiFi
        // both.print("Connecting to Wifi...\n");

        WiFi.begin(ssid, password);
        currentStep++;
        delay(500);
        drawProgressBar(currentStep, totalSteps, "Connecting to Wifi...");
        while (WiFi.status() != WL_CONNECTED && millis()) {
            delay(100);
            // both.print(".");
        }

        if (WiFi.status() == WL_CONNECTED) {
            currentStep++;
            delay(500);
            drawProgressBar(currentStep, totalSteps, "Connecting to MySQL...");
            if (sql.connect(user, pass, database)) { // conn.connect(server_addr, 3306, user, pass)) {
                // delay(1000);
                currentStep++;
                drawProgressBar(currentStep, totalSteps, "Connected to MySQL...");
                SQL_connection_status = true;
            } else {
                currentStep++;
                drawProgressBar(currentStep, totalSteps, "Failed to connect to MySQL...");
                SQL_connection_status = false;
                delay(2000);
            }
        }
    }

    // Get chip ID
    currentStep++;
    drawProgressBar(currentStep, totalSteps, "Getting Chip ID...");
    chipId = getChipId();
    delay(500);
    // Initialise Temperature
    temp = heltec_temperature();

    // Set up timed stuff
    unsigned long lastKeyGen = millis();
    unsigned long lastTimeoutCheck = millis();
    unsigned long lastBroadcast = millis();

    // Start receiving
    currentStep++;
    drawProgressBar(currentStep, totalSteps, "Starting Receive...");
    RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
    delay(1000);
    clearDisplay();

    both.printf("Packet Log:\n");
    display.display();
    firstLoop = true;
}


/**
 * @brief Main program loop handling node operations
 *
 * Manages:
 * - Power button state and deep sleep
 * - Initial node broadcast and key exchange
 * - Periodic node broadcasting (every BROADCAST_TIME)
 * - Temperature logging to SQL (if enabled)
 * - State machine for different operating modes:
 *   - NORMAL: Regular packet receiving and handling
 *   - SELECTING_NODE: UI for selecting target node for transmission
 *   - SLEEP: Power saving mode
 *
 * States handle:
 * - Packet reception and decoding
 * - Node timeout management
 * - Secure data transmission with ECDH/DH1024 and AES
 * - Display updates
 */
void loop() {
    // updates the state of the power button and implements long-press power off if used.
    // Functions same as heltec_loop()
    button.update();
#ifdef HELTEC_POWER_BUTTON

    // Power off button checking

    if (button.pressedFor(50000)) {
#ifndef HELTEC_NO_DISPLAY_INSTANCE
        // Visually confirm it's off so user releases button
        display.displayOff();
#endif
        // Deep sleep (has to wait for release so we don't wake up immediately)
        heltec_deep_sleep();
    }
#endif

    if (firstLoop) {
        broadcastNode();
        //Printing the public key
        String pk = "PK:";
        for (const auto &byte: publicKey) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            pk += hex;
        }
        addLogEntry(pk);
        if (WifiEnabled && SQL_connection_status) {
            insertToSQL(chipId, temp);
        }
        firstLoop = false;
    }

    // Broadcast node every 1 minute
    if (millis() - lastBroadcast > BROADCAST_TIME && current_state != SELECTING_NODE) { // 1min
        broadcastNode();
        lastBroadcast = millis();
    }
    // Upload temperature to database every 5 minutes
    if (millis() - lastSQLBroadcast > 300000 && WifiEnabled && current_state != SELECTING_NODE) {
        temp = heltec_temperature();
        insertToSQL(chipId, temp);
        lastSQLBroadcast = millis();
    }

    if (current_state != prevState) {
        // State change
        justSwitched = true;
        prevState = current_state;
    }

    switch (current_state) {
        case NORMAL:
            // Normal operation

            if (justSwitched) {
                radio.setDio1Action(rx);
                RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
                clearDisplay();
                temp = heltec_temperature();
                justSwitched = false;
            }
            if ((button.isDoubleClick())) {
                justSwitched = true;
                current_state = SELECTING_NODE;
            }

            // On packet received
            if (rxFlag) {
                rxFlag = false;
                rxDataLength = radio.getPacketLength();

                //addLogEntry("Reading data...");
                std::vector <uint8_t> rxdata(rxDataLength);
                radio.readData(rxdata.data(), rxDataLength);

                if (_radiolib_status == RADIOLIB_ERR_NONE) {
                    if (!rxdata.empty()) {
                        // both.printf("RCV->%s\n", rxdata.c_str());
                        // both.printf("Decoding Packet...\n");
                        Packet decodedPacket = decodePacket(rxdata);
                        handlePacket(decodedPacket);
                    }
                    RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
                }
            }
            // Remove nodes that have not broadcasted
            if (millis() - lastTimeoutCheck > 120000) {                             // Check every 2 minutes
                removeTimeoutNodes(900000); // Remove nodes that have not broadcasted in 15 minutes
                lastTimeoutCheck = millis();
            }
            drawLog();
            break;
        case SELECTING_NODE:
            // Selecting node to send data to
            if (justSwitched) {
                clearDisplay();
                temp = heltec_temperature();
                both.printf("Select Node:     TMP:%f\n", temp);
                for (const auto &node: nodeList) {
                    both.printf("%s\n", String(node.second.nodeId).c_str());
                }
                justSwitched = false;
                display.display();
            }

            if ((button.isSingleClick())) {
                // Select node
                clearDisplay();
                both.printf("Select Node:     TMP:%f\n", temp);
                if (!nodeList.empty()) {
                    int i = 0;
                    for (const auto &node: nodeList) {
                        if (i == currentNodeIndex) {
                            both.printf("->%s\n ", String(node.first).c_str());
                        } else {
                            both.printf("%s \n", String(node.first).c_str());
                        }
                        i++;
                    }
                    currentNodeIndex = (currentNodeIndex + 1) % nodeList.size();
                } else {
                    both.printf("No nodes in network\n");
                }
                display.display();
            }

            /// TODO: Add maximum duty cycle limits?
            if ((button.isDoubleClick())) {
                // Send data to selected node
                clearDisplay();
                if (!nodeList.empty()) {
                    auto it = nodeList.begin();
                    std::advance(it, currentNodeIndex);
                    both.printf("\nSending Data to: \n[%s]\n", String(it->first).c_str());
                    radio.clearDio1Action();
                    heltec_led(50); // 50% Brightness
                    tx_time = millis();

                    // Create packet
                    std::vector <uint8_t> packet;
                    if (it->second.secured) {
                        // Encrypt the data
                        std::array<uint8_t, KEY_LENGTH> sharedSecret = compute_shared_secret(privateKey, it->second.publicKey); // Corrected function call
                        std::array<uint8_t, PRIV_KEY_LENGTH> sharedSecret32 = KDF(sharedSecret);
                        uint8_t data[AES_BLOCK_SIZE] = {0};
                        floatToBytes(temp, data); // Convert float to byte array

                        // Debug: Print the byte array
                        both.printf("Data to Encrypt: ");
                        for (int i = 0; i < AES_BLOCK_SIZE; i++) {
                            both.printf("%02X ", data[i]);
                        }
                        both.printf("\n");

                        uint8_t encryptedData[AES_BLOCK_SIZE];
                        encryptData(sharedSecret32.data(), data, encryptedData);

                        // Debug: Print the encrypted data
                        both.printf("Encrypted Data: ");
                        for (int i = 0; i < AES_BLOCK_SIZE; i++) {
                            both.printf("%02X ", encryptedData[i]);
                        }
                        both.printf("\n");

                        packet = createPacket(chipId, it->first, encryptedData, AES_BLOCK_SIZE, 0, PacketType::SECURE,
                                              DataType::ENCRYPTED_FLOAT);
                    } else {
                        packet = createPacket(chipId, it->first, temp, 0, PacketType::DIRECT_COMM, DataType::FLOAT);
                    }

                    RADIOLIB(radio.transmit(packet.data(), packet.size()));
                    tx_time = millis() - tx_time;
                    heltec_led(0); // Turn off LED
                    if (_radiolib_status == RADIOLIB_ERR_NONE) {
                        both.printf("->TX OK (%i ms)\n", tx_time);
                    } else {
                        both.printf("\n->TX fail (%i)\n", _radiolib_status);
                    }

                    last_tx = millis();
                    radio.setDio1Action(rx);

                    RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
                }
                both.printf("Returning to Log...\n");
                delay(1000);
                justSwitched = true;
                current_state = NORMAL;
            }
            break;
        case SLEEP:
            // Sleeping
            break;
    }
}

/**
 *  @brief Callback function for received packets
 *  Gets the length of the received packet and sets the rxFlag to true
 */
void rx() {
    rxDataLength = radio.getPacketLength();
    rxFlag = true;
}

/**
 * @brief Creates a packet with float data
 * @param senderId ID of sending node
 * @param recvId ID of receiving node
 * @param data Float data to include in packet
 * @param hopCount Current hop count of packet
 * @param type Type of packet (BROADCAST, ACK, etc.)
 * @param dataType Type of data being sent
 * @return Vector containing the serialized packet
 *
 * Serializes packet components into a byte vector for transmission.
 * Handles proper memory allocation and byte ordering.
 */
std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, float data, int hopCount, PacketType type, DataType dataType) {
    std::vector <uint8_t> packet;
    packet.reserve(32); // Reserve enough space to avoid reallocations

    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&senderId),
                  reinterpret_cast<uint8_t *>(&senderId) + sizeof(senderId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&recvId),
                  reinterpret_cast<uint8_t *>(&recvId) + sizeof(recvId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&hopCount),
                  reinterpret_cast<uint8_t *>(&hopCount) + sizeof(hopCount));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&type), reinterpret_cast<uint8_t *>(&type) + sizeof(type));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&dataType),
                  reinterpret_cast<uint8_t *>(&dataType) + sizeof(dataType));

    if (dataType == DataType::FLOAT) {
        packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&data),
                      reinterpret_cast<uint8_t *>(&data) + sizeof(data));
    } else if (dataType == DataType::UINT64) {
        packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&data),
                      reinterpret_cast<uint8_t *>(&data) + sizeof(uint64_t));
    }

    return packet;
}

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const std::array<uint8_t, AES_BLOCK_SIZE> &data, int hopCount,
             PacketType type, DataType dataType) {
    std::vector <uint8_t> packet;
    packet.reserve(32 + AES_BLOCK_SIZE); // Reserve enough space to avoid reallocations

    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&senderId),
                  reinterpret_cast<uint8_t *>(&senderId) + sizeof(senderId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&recvId),
                  reinterpret_cast<uint8_t *>(&recvId) + sizeof(recvId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&hopCount),
                  reinterpret_cast<uint8_t *>(&hopCount) + sizeof(hopCount));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&type), reinterpret_cast<uint8_t *>(&type) + sizeof(type));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&dataType),
                  reinterpret_cast<uint8_t *>(&dataType) + sizeof(dataType));
    packet.insert(packet.end(), data.begin(), data.end());

    return packet;
}

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const uint8_t *data, size_t dataSize, int hopCount, PacketType type,
             DataType dataType) {
    std::vector <uint8_t> packet;
    packet.reserve(32 + dataSize); // Reserve enough space to avoid reallocations

    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&senderId),
                  reinterpret_cast<uint8_t *>(&senderId) + sizeof(senderId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&recvId),
                  reinterpret_cast<uint8_t *>(&recvId) + sizeof(recvId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&hopCount),
                  reinterpret_cast<uint8_t *>(&hopCount) + sizeof(hopCount));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&type), reinterpret_cast<uint8_t *>(&type) + sizeof(type));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&dataType),
                  reinterpret_cast<uint8_t *>(&dataType) + sizeof(dataType));
    packet.insert(packet.end(), data, data + dataSize);

    return packet;
}

std::vector <uint8_t>
createPacket(uint64_t senderId, uint64_t recvId, const std::vector <uint8_t> &data, int hopCount, PacketType type,
             DataType dataType) {
    std::vector <uint8_t> packet;
    packet.reserve(32 + data.size()); // Reserve enough space to avoid reallocations

    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&senderId),
                  reinterpret_cast<uint8_t *>(&senderId) + sizeof(senderId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&recvId),
                  reinterpret_cast<uint8_t *>(&recvId) + sizeof(recvId));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&hopCount),
                  reinterpret_cast<uint8_t *>(&hopCount) + sizeof(hopCount));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&type), reinterpret_cast<uint8_t *>(&type) + sizeof(type));
    packet.insert(packet.end(), reinterpret_cast<uint8_t *>(&dataType),
                  reinterpret_cast<uint8_t *>(&dataType) + sizeof(dataType));
    packet.insert(packet.end(), data.begin(), data.end());

    return packet;
}

/**
 * @brief Decodes a byte vector into a Packet structure
 * @param packetData Vector containing serialized packet data
 * @return Decoded Packet structure
 *
 * Deserializes packet components including:
 * - Sender and receiver IDs
 * - Hop count
 * - Packet and data types
 * - Payload data (float, uint64, key, or encrypted data)
 *
 * Prints debug information about decoded packet.
 */
Packet decodePacket(const std::vector <uint8_t> &packetData) {
    Packet packet;
    memset(&packet, 0, sizeof(packet));
    int index = 0;

    // Minimum header: senderId(8) + receiverId(8) + hopCount(4) + packetType(4) + dataType(4)
    const int HEADER_SIZE = 28;
    if (packetData.size() < HEADER_SIZE) {
        both.printf("Packet too short (%u bytes), dropping\n", packetData.size());
        return packet;
    }

    memcpy(&packet.senderId, packetData.data() + index, sizeof(packet.senderId));
    index += sizeof(packet.senderId);
    memcpy(&packet.receiverId, packetData.data() + index, sizeof(packet.receiverId));
    index += sizeof(packet.receiverId);
    memcpy(&packet.hopCount, packetData.data() + index, sizeof(packet.hopCount));
    index += sizeof(packet.hopCount);
    memcpy(&packet.packetType, packetData.data() + index, sizeof(packet.packetType));
    index += sizeof(packet.packetType);
    memcpy(&packet.dataType, packetData.data() + index, sizeof(packet.dataType));
    index += sizeof(packet.dataType);

    both.printf("ChipID: %llu\n", chipId);
    both.printf("Decoded packet: senderId [%llu], receiverId [%llu], hopCount [%d], packetType [%d], dataType [%d]\n",
                packet.senderId, packet.receiverId, packet.hopCount, packet.packetType, packet.dataType);

    if (packet.dataType == DataType::FLOAT) {
        if (packetData.size() < index + sizeof(packet.data.floatData)) {
            both.printf("Packet missing float payload, dropping\n");
            return packet;
        }
        memcpy(&packet.data.floatData, packetData.data() + index, sizeof(packet.data.floatData));
    } else if (packet.dataType == DataType::UINT64) {
        if (packetData.size() < index + sizeof(packet.data.uint64Data)) {
            both.printf("Packet missing uint64 payload, dropping\n");
            return packet;
        }
        memcpy(&packet.data.uint64Data, packetData.data() + index, sizeof(packet.data.uint64Data));
    } else if (packet.dataType == DataType::KEY) {
        if (packetData.size() < index + sizeof(packet.data.keyData)) {
            both.printf("Packet missing key payload, dropping\n");
            return packet;
        }
        memcpy(packet.data.keyData, packetData.data() + index, sizeof(packet.data.keyData));
    } else if (packet.dataType == DataType::ENCRYPTED_FLOAT) {
        if (packetData.size() < index + sizeof(packet.data.encryptedData)) {
            both.printf("Packet missing encrypted payload, dropping\n");
            return packet;
        }
        memcpy(packet.data.encryptedData, packetData.data() + index, sizeof(packet.data.encryptedData));
    }

    return packet;
}

/**
 * @brief Broadcasts node's public key to the network
 * @return 0 if successful, -1 if failed
 *
 * Creates and transmits a broadcast packet containing:
 * - Node's public key for key exchange
 * - Gateway node status (if WiFi enabled)
 * Sets up receive mode after transmission.
 */
int broadcastNode() {
    if (WifiEnabled && SQL_connection_status) {
        float data = 1.0f; // Node is a gateway node
    }

    std::vector<uint8_t> publicKeyBytes(publicKey.begin(), publicKey.end());
    std::vector<uint8_t> packet = createPacket(chipId, uint64_t(0), publicKeyBytes.data(), publicKeyBytes.size(), 0,
                                               PacketType::BROADCAST, DataType::KEY);
    RADIOLIB(radio.transmit(packet.data(), packet.size()));
    // both.printf("->Broadcasting To Network...\n");
    if (_radiolib_status == RADIOLIB_ERR_NONE) {
        last_tx = millis();
        lastBroadcast = millis();
        radio.setDio1Action(rx);
        RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
        // both.printf("->Broadcast OK\n");
        return 0;
    } else {
        both.printf("->Broadcast Fail :(\n");
        return -1;
    }
}

/**
 * @brief Executes a SQL query with variable arguments
 * @param data Reference to DataQuery_t to store results
 * @param queryStr SQL query string with format specifiers
 * @param ... Variable arguments for query parameters
 * @return true if query successful, false otherwise
 *
 * Uses variadic arguments to format and execute SQL queries.
 * Requires active SQL connection.
 */
bool queryExecute(DataQuery_t &data, const char *queryStr, ...) {
    if (sql.connected()) {
        char buf[MAX_QUERY_LEN];
        va_list args;
        va_start(args, queryStr);
        vsnprintf(buf, sizeof(buf), queryStr, args);
        va_end(args);

        Serial.printf("Executing SQL query: %s\n", buf);
        // Execute the query
        return sql.query(data, buf);
    }
    return false;
}

/**
 * @brief Inserts node temperature data into SQL database
 * @param NodeId Unique identifier of the node
 * @param temp Temperature value to insert
 * @return DataQuery_t containing query results
 *
 * Creates and executes INSERT query for node temperature data.
 * Displays success/failure message on device screen.
 */
DataQuery_t insertToSQL(uint64_t NodeId, float temp) {
    both.printf("Uploading to Database...\n");
    DataQuery_t data;
    if (queryExecute(data, "INSERT INTO nodeinfo (nodeID, temp) VALUES (%llu, %f);", NodeId, temp)) {
        display.print("Data Inserted to SQL.\n");
        // sql.printResult(data, display);
        return data;
    } else {
        display.print("Data Insert Failed");
        return data;
    }
}

/**
 * @param nodeId
 * @param rssi
 * @param isGatewayNode
 * @param secured
 * @param publicKey
 * @brief Updates the list of nodes in the network. Used for adding Nodes to the nodemap
 */
void updateNodeList(uint64_t nodeId, float rssi, bool isGatewayNode = false, bool secured = false,
                    std::array<uint8_t, KEY_LENGTH> publicKey = {}) {
    // Updates the list of nodes in the network
    NodeInfo node;
    node.nodeId = nodeId;
    node.rssi = rssi;
    node.lastBroadcastTime = millis();
    node.gatewayNode = isGatewayNode;
    node.secured = secured;
    node.publicKey = publicKey;
    // Add node to list or overwrite existing node info
    nodeList[nodeId] = node;
}

/**
 * @brief Searches for a node in the network list by ID
 * @param nodeId Unique identifier of the node to find
 * @return Pointer to NodeInfo if found, nullptr if not found
 *
 * Uses std::map find() to efficiently locate node information.
 */
NodeInfo *findNode(uint64_t nodeId) {
    // Finds a node in the list
    auto it = nodeList.find(nodeId);
    if (it != nodeList.end()) {
        return &(it->second); // Return pointer to node info
    } else {
        return nullptr;
    }
}

/**
 * @brief Processes received packets based on type and destination
 * @param packet The packet structure to handle
 * @return 0 if successful, -1 if failed
 *
 * Handles different packet types:
 * - BROADCAST: Initiates key exchange if needed
 * - ACK: Processes key exchange acknowledgments
 * - SECURE: Decrypts and processes encrypted data
 * - DIRECT_COMM: Handles direct communication packets
 * Also manages packet routing and SQL database updates.
 */
int handlePacket(Packet packet) {
    // Handle received packet
    // Returns 0 if successful, -1 if failed
    both.printf("Handling packet from [%llu] to [%llu], type [%d]\n", packet.senderId, packet.receiverId, packet.packetType);

    // Reject null-sender packets (zeroed decode result or garbage frames)
    if (packet.senderId == 0) {
        return 0;
    }

    if (packet.senderId == chipId && packet.packetType != PacketType::BROADCAST) {
        return 0;
    } else if (packet.senderId == chipId && packet.packetType == PacketType::BROADCAST) {
        return 0;
    }
    if (packet.packetType == PacketType::BROADCAST && packet.senderId != chipId) {

        both.printf("Received broadcast packet from [%llu]\n", packet.senderId);
        NodeInfo *senderNode = findNode(packet.senderId);
        if (senderNode && senderNode->secured) {
            // Key exchange already completed, no need to initiate again
            return 0;
        }

        KeyExchangeRequest(packet.senderId);
        std::array<uint8_t, KEY_LENGTH> otherPublicKey;
        memcpy(otherPublicKey.data(), packet.data.keyData, KEY_LENGTH); // Corrected type

        // Debug: Print the received public key
        String otherPublicKeyStr = "RecievedBPK:";
        for (const auto &byte: otherPublicKey) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            otherPublicKeyStr += hex;
        }
        addLogEntry(otherPublicKeyStr);
        Serial.println(otherPublicKeyStr);

        auto sharedSecret = compute_shared_secret(privateKey, otherPublicKey);
        std::array<uint8_t, 32> sharedSecret32 = KDF(sharedSecret);

        // Debug: Print the shared secret
        String sharedSecretStr = "Shared Secret: ";
        for (const auto &byte: sharedSecret) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            sharedSecretStr += hex;
        }
        addLogEntry(sharedSecretStr);
        Serial.println(sharedSecretStr);

        // Debug: Print the shared secret 32 byte SHA256 hash
        String sharedSecret32Str = "Shared Secret32: ";
        for (const auto &byte: sharedSecret32) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            sharedSecret32Str += hex;
        }
        Serial.println(sharedSecret32Str);

        updateNodeList(packet.senderId, radio.getRSSI(), false, true, otherPublicKey);
        return 0;
    }
    if (packet.packetType == PacketType::ACK) {
        addLogEntry("Received Acknowledgment from [" + String(packet.senderId) + "]");
        std::array<uint8_t, KEY_LENGTH> otherPublicKey;
        memcpy(otherPublicKey.data(), packet.data.keyData, KEY_LENGTH); // Corrected type

        String otherPublicKeyStr = "Other PK: ";
        // Debug: Print the received public key
        Serial.println("Received Public Key:");
        for (const auto &byte: otherPublicKey) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            otherPublicKeyStr += hex;
        }
        Serial.println(otherPublicKeyStr);
        addLogEntry(otherPublicKeyStr);

        auto sharedSecret = compute_shared_secret(privateKey, otherPublicKey);
        std::array<uint8_t, 32> sharedSecret32 = KDF(sharedSecret);

        // Debug: Print the shared secret
        String sharedSecretStr = "Shared Secret: ";
        for (const auto &byte: sharedSecret) {
            char hex[3];
            sprintf(hex, "%02X", byte);
            sharedSecretStr += hex;
        }
        addLogEntry(sharedSecretStr);
        updateNodeList(packet.senderId, radio.getRSSI(), false, true, otherPublicKey);
        return 0;
    }
    if (packet.packetType == PacketType::SECURE) {
        addLogEntry("Received Secure Packet from [" + String(packet.senderId) + "]");

        NodeInfo* senderNode = findNode(packet.senderId);
        if (!senderNode) {
            // No public key for this sender -- cannot decrypt. Drop.
            addLogEntry("Secure packet from unknown node, dropping");
            return 0;
        }

        // Decrypt the data
        std::array<uint8_t, KEY_LENGTH> sharedSecret = compute_shared_secret(privateKey, senderNode->publicKey);
        std::array<uint8_t, PRIV_KEY_LENGTH> sharedSecret32 = KDF(sharedSecret);
        uint8_t encryptedData[AES_BLOCK_SIZE];
        for (int i = 0; i < AES_BLOCK_SIZE; i++) {
            encryptedData[i] = packet.data.encryptedData[i];
        }

        // Debug: Print the encrypted data
        both.printf("Encrypted Data: ");
        for (int i = 0; i < AES_BLOCK_SIZE; i++) {
            both.printf("%02X ", encryptedData[i]);
        }
        both.printf("\n");

        uint8_t decryptedData[AES_BLOCK_SIZE];
        decryptData(sharedSecret32.data(), encryptedData, decryptedData);

        // Debug: Print the decrypted byte array
        both.printf("Decrypted Data: ");
        for (int i = 0; i < AES_BLOCK_SIZE; i++) {
            both.printf("%02X ", decryptedData[i]);
        }
        both.printf("\n");

        float decryptedFloat = bytesToFloat(decryptedData);

        addLogEntry("Decrypted Data: " + String(decryptedFloat) + "°C");
        both.printf("Decrypted Data: %f", decryptedFloat);
        return 0;
    }
    if (packet.receiverId == chipId && packet.packetType == PacketType::DIRECT_COMM) {
        addLogEntry("RX From [" + String(packet.senderId) + "]");
        addLogEntry("Temp received: " + String(packet.data.floatData) + "°C");
        NodeInfo *senderNode = findNode(packet.senderId);

        if (!senderNode) {
            updateNodeList(packet.senderId, radio.getRSSI(), false);
            senderNode = findNode(packet.senderId);
        }

        if (WifiEnabled && SQL_connection_status && !senderNode->gatewayNode) {
            addLogEntry("Inserting To Database...");
            insertToSQL(packet.senderId, packet.data.floatData);
        }

        return 0;
    }
    if (packet.receiverId != chipId && packet.receiverId != 0) {
        addLogEntry("Routing Packet...");

        routePacket(packet);
        return 0;
    }
    return 0;
}
/**
 * @brief Removes inactive nodes from the network list
 * @param timeout Time in milliseconds after which a node is considered inactive
 *
 * Iterates through node list and removes entries that haven't
 * broadcast within the timeout period. Uses safe iterator handling
 * for element removal during iteration.
 */
void removeTimeoutNodes(unsigned long timeout) {
    // Removes nodes from the list that have not broadcasted in a while
    for (auto it = nodeList.begin(); it != nodeList.end();) {
        if (millis() - it->second.lastBroadcastTime > timeout) {
            it = nodeList.erase(it); // Erase node if timeout and increment iterator
        } else {
            it++; // Increment iterator if not erased
        }
    }
}

/**
 * @brief Routes packets to their intended destination nodes
 * @param packet The packet to be routed
 *
 * Forwards packets if:
 * - Destination node exists in network
 * - Maximum hop count not exceeded
 * - Packet type isn't broadcast
 * - Current node isn't the destination
 * Updates hop count and handles radio transmission.
 */
void routePacket(Packet packet) {
    // Routes a packet to the correct node
    if (!nodeList.empty() && packet.packetType != PacketType::BROADCAST && packet.receiverId != chipId &&
        nodeList.find(packet.receiverId) != nodeList.end()) {
        // Node exists in list and needs to be routed
        if (packet.hopCount < MAX_HOPS) {
            // Packet has not reached maximum hops
            packet.hopCount++;
            both.printf("Routing packet to [%s]\n", String(packet.receiverId).c_str());
            std::vector <uint8_t> packetBytes;
            if (packet.dataType == DataType::FLOAT) {
                packetBytes = createPacket(packet.senderId, packet.receiverId, packet.data.floatData, packet.hopCount,
                                           PacketType::DIRECT_COMM, DataType::FLOAT);
            } else if (packet.dataType == DataType::UINT64) {
                packetBytes = createPacket(packet.senderId, packet.receiverId, packet.data.uint64Data, packet.hopCount,
                                           PacketType::DIRECT_COMM, DataType::UINT64);
            }
            RADIOLIB(radio.transmit(packetBytes.data(), packetBytes.size()));
            if (_radiolib_status == RADIOLIB_ERR_NONE) {
                radio.setDio1Action(rx);
                RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
            }
            radio.setDio1Action(rx);
            RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
        } else {
            both.printf("Packet has reached maximum hops, discarding\n");
        }
    }
}

/**
 * @brief Initiates a key exchange request with a node
 * @param NodeId Unique identifier of the target node
 *
 * Sends a key exchange request packet to the target node.
 * Packet contains the sender's public key for shared secret generation.
 */
void KeyExchangeRequest(uint64_t NodeId) {
    std::vector<uint8_t> publicKeyBytes(publicKey.begin(), publicKey.end());
    std::vector<uint8_t> packet = createPacket(chipId, NodeId, publicKeyBytes.data(), publicKeyBytes.size(), 0,
                                               PacketType::ACK, DataType::KEY);
    RADIOLIB(radio.transmit(packet.data(), packet.size()));

    // Debug: Print the public key being sent
    both.println("Sending Public Key:");
    String publicKeyString = "Sending PK: ";
    for (const auto &byte: publicKey) {
        char hex[3];
        sprintf(hex, "%02X", byte);
        publicKeyString += hex;
    }
    addLogEntry(publicKeyString);
    Serial.println(publicKeyString);

    if (_radiolib_status == RADIOLIB_ERR_NONE) {
        radio.setDio1Action(rx);
        RADIOLIB_OR_HALT(radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF));
    }
}

/**
 * @brief Gets the unique chip ID of the ESP32
 * @return String containing the chip ID as a hexadecimal string
 */
String getChipIdStr() {
    uint64_t chipId = ESP.getEfuseMac();   // Unique chip id (essentially mac address)
    char chipIdStr[17];                    // Buffer to hold the chip ID string and null terminator
    sprintf(chipIdStr, "%016llX", chipId); // Convert the chip ID to a string
    //% format specifier
    // 016: minimum field width
    // ll: same as long long int (uint64_t)
    // x: formatted as unsigned hex int
    return String(chipIdStr);
}

/**
 * @brief Gets the unique chip ID of the ESP32
 * @return uint64_t containing the chip ID
 */
uint64_t getChipId() {
    uint64_t chipId = ESP.getEfuseMac();
    return chipId;
}

/**
 * @brief Clears the display buffer and updates screen
 */
void clearDisplay() {
    display.cls();
    display.clear();
    display.display();
}
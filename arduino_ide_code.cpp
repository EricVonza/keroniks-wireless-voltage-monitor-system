// ============================================================
// ESP32 DC VOLTAGE MONITOR
// WIFI + TELEGRAM + WATCHDOG + AUTO RECOVERY
//
// Voltage Sensor:
//   + -> ESP32 3.3V
//   - -> ESP32 GND
//   S -> GPIO34
//
// ============================================================
//
// NORMAL MONITORING:
//   - Sensor check every 10 minutes
//   - Telegram report every 1 hour
//
// CRITICAL MONITORING:
//   - Critical condition confirmed after 2 readings
//   - Critical Telegram alert every 10 minutes
//   - Alerts stop after 2 consecutive recovery readings
//
// TELEGRAM REMOTE CONTROL:
//   - /status
//   - /voltage
//   - /wifi
//   - /restart
//   - /help
//
// SYSTEM PROTECTION:
//   - Hardware/software watchdog
//   - Automatic WiFi reconnection
//   - Telegram retries
//   - Sensor sanity checking
//   - Boot counter
//   - 24-hour heartbeat
//   - Reset reason reporting
//
// ============================================================

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
// lwIP (used for the ARP device scan)
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/ip4_addr.h"
#include "lwip/tcpip.h"

#define VOLTAGE_PIN 34

// ============================================================
// WIFI CONFIGURATION
// ============================================================
//
// KEEP YOUR EXISTING VALUES HERE
//

const char* WIFI_SSID = "iForge";
const char* WIFI_PASSWORD = "iForgeT3AM";

// ============================================================
// TELEGRAM CONFIGURATION
// ============================================================

// Put your existing Telegram bot token here
const char* TELEGRAM_BOT_TOKEN = "/nhcthewT81ph0hRy87WPvwXkLAHl9rY91HrwYOxsxrdnAgjtguqIC2pIqIwGb+S"; //use : https://www.devglan.com/online-tools/text-encryption-decryption

// Put your existing Telegram chat ID here
const char* TELEGRAM_CHAT_ID = "TxO8Pqas3SAzYdRW9ZtDtg==";


// ============================================================
// VOLTAGE THRESHOLDS
// ============================================================

// >>> KEEP YOUR EXISTING #include LINES, WIFI / TELEGRAM CREDENTIALS
// >>> AND VOLTAGE_PIN DEFINITION HERE (above this point)

// ============================================================
// FIRMWARE VERSION  (update manually: YYYY.MM.DD.revision)
// ============================================================

const char* FIRMWARE_VERSION = "2026.12.22.724h";

// ============================================================
// VOLTAGE THRESHOLDS
// ============================================================

const float MAX_VOLTAGE      = 8.4;
const float MEDIUM_VOLTAGE   = 7.4;
const float LOW_VOLTAGE      = 6.6;
const float CRITICAL_VOLTAGE = 6.4;

// Battery must rise to this value to leave the critical state
// (prevents rapid flipping around 6.4V)
const float RECOVERY_VOLTAGE = 6.6;

// ============================================================
// SENSOR / ADC
// ============================================================

const float SENSOR_RATIO = 2.26101; //5.2355;(REVERT BACK TO THIS AFTER TESTING)
const int   NUM_READINGS = 20;

const float MIN_VALID_VOLTAGE = 0.5;
const float MAX_VALID_VOLTAGE = 9.0;

// ============================================================
// TIMING
// ============================================================

const unsigned long MEASUREMENT_INTERVAL      = 600000UL;    // 10 min
const unsigned long NORMAL_REPORT_INTERVAL    = 3600000UL;   // 1 hour
const unsigned long CRITICAL_ALERT_INTERVAL   = 600000UL;    // 10 min
const unsigned long HEARTBEAT_INTERVAL        = 86400000UL;  // 24 hours
const unsigned long WIFI_RECONNECT_INTERVAL   = 30000UL;     // 30 s
const unsigned long TELEGRAM_CHECK_INTERVAL   = 5000UL;      // 5 s

// ============================================================
// CONFIRMATION / RETRY / WATCHDOG
// ============================================================

const int REQUIRED_CRITICAL_READINGS = 2;
const int REQUIRED_RECOVERY_READINGS = 2;

const int           TELEGRAM_MAX_RETRIES = 3;
const unsigned long TELEGRAM_RETRY_DELAY = 2000UL;

const unsigned long WATCHDOG_TIMEOUT_SECONDS = 30;

// ============================================================
// NETWORK DEVICE SCAN (/networks)
// ============================================================
//
// Scans the same subnet as the ESP32 (first three octets are
// taken automatically), e.g. 192.168.0.1 - 192.168.0.254

const int SCAN_FIRST_HOST = 1;
const int SCAN_LAST_HOST  = 254;

// How long to wait for each device to answer (milliseconds)
const unsigned long ARP_REPLY_WAIT_MS = 80;

// ============================================================
// TIMERS AND STATE
// ============================================================

unsigned long lastMeasurementTime    = 0;
unsigned long lastNormalReportTime   = 0;
unsigned long lastCriticalAlertTime  = 0;
unsigned long lastHeartbeatTime      = 0;
unsigned long lastWiFiAttemptTime    = 0;
unsigned long lastTelegramCheckTime  = 0;

long lastTelegramUpdateID = 0;

bool criticalAlertActive = false;
int  consecutiveCriticalReadings = 0;
int  consecutiveRecoveryReadings = 0;

float lastBatteryVoltage = 0.0;
float lastSensorVoltage  = 0.0;
float lastRawADC         = 0.0;

Preferences preferences;
unsigned long bootCount = 0;

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================

void connectToWiFi();
bool sendTelegramMessage(String message);
String urlEncode(String text);
float readBatteryVoltage(float &rawADC, float &sensorVoltage);
String getBatteryStatus(float batteryVoltage);
void sendCriticalAlert(float batteryVoltage, float sensorVoltage, float rawADC);
void sendRecoveryAlert(float batteryVoltage, String status);
void sendHeartbeat();
void sendNormalReport(float batteryVoltage, float sensorVoltage, float rawADC, String status);
void processVoltageReading();
void handleCriticalMonitoring();
void handleWiFi();
void handleTelegramCommands();
void sendStatusCommand();
void sendVoltageCommand();
void sendWiFiCommand();
void sendHelpCommand();
void sendNetworksCommand();
String getResetReason();
void updateBootCounter();
void feedWatchdog();

// ============================================================
// WATCHDOG FEED
// ============================================================

void feedWatchdog() {
  esp_task_wdt_reset();
}

// ============================================================
// RESET REASON
// ============================================================

String getResetReason() {

  switch (esp_reset_reason()) {

    case ESP_RST_POWERON:   return "Power ON";
    case ESP_RST_EXT:       return "External reset";
    case ESP_RST_SW:        return "Software reset";
    case ESP_RST_PANIC:     return "Crash / Panic";
    case ESP_RST_INT_WDT:   return "Interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "Task watchdog";
    case ESP_RST_WDT:       return "Other watchdog";
    case ESP_RST_DEEPSLEEP: return "Deep sleep";
    case ESP_RST_BROWNOUT:  return "Brownout / Low power";
    case ESP_RST_SDIO:      return "SDIO reset";
    default:                return "Unknown";
  }
}

// ============================================================
// BOOT COUNTER
// ============================================================

void updateBootCounter() {

  preferences.begin("voltage", false);

  bootCount = preferences.getULong("bootCount", 0);
  bootCount++;
  preferences.putULong("bootCount", bootCount);

  preferences.end();

  Serial.print("Boot Count: ");
  Serial.println(bootCount);
}

// ============================================================
// WIFI CONNECTION
// ============================================================

void connectToWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.println();
  Serial.println("========================================");
  Serial.println("          WIFI CONNECTION");
  Serial.println("========================================");

  Serial.print("Network: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  lastWiFiAttemptTime = millis();

  Serial.println("WiFi connection attempt started.");
  Serial.println("========================================");
}

// ============================================================
// WIFI HANDLER
// ============================================================

void handleWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (millis() - lastWiFiAttemptTime >= WIFI_RECONNECT_INTERVAL) {

    Serial.println();
    Serial.println("WiFi is disconnected.");
    Serial.println("Attempting automatic reconnection...");

    WiFi.disconnect();
    delay(100);

    connectToWiFi();
  }
}

// ============================================================
// URL ENCODING
// ============================================================

String urlEncode(String text) {

  String encoded = "";

  char c;
  char code0;
  char code1;

  for (int i = 0; i < text.length(); i++) {

    c = text.charAt(i);

    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {

      encoded += c;

    } else {

      code1 = (c & 0xF) + '0';

      if ((c & 0xF) > 9) {
        code1 = (c & 0xF) - 10 + 'A';
      }

      c = (c >> 4) & 0xF;

      code0 = c + '0';

      if (c > 9) {
        code0 = c - 10 + 'A';
      }

      encoded += '%';
      encoded += code0;
      encoded += code1;
    }
  }

  return encoded;
}

// ============================================================
// SEND TELEGRAM MESSAGE
// ============================================================

bool sendTelegramMessage(String message) {

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Telegram: WiFi unavailable.");
    return false;
  }

  for (int attempt = 1; attempt <= TELEGRAM_MAX_RETRIES; attempt++) {

    feedWatchdog();

    Serial.println();
    Serial.print("Telegram attempt ");
    Serial.print(attempt);
    Serial.print("/");
    Serial.println(TELEGRAM_MAX_RETRIES);

    WiFiClientSecure client;
    client.setInsecure();
    client.setHandshakeTimeout(10);   // seconds, stays under the 30 s watchdog

    HTTPClient https;
    https.setConnectTimeout(10000);
    https.setTimeout(10000);

    String url =
      "https://api.telegram.org/bot" +
      String(TELEGRAM_BOT_TOKEN) +
      "/sendMessage";

    String payload =
      "chat_id=" +
      String(TELEGRAM_CHAT_ID) +
      "&text=" +
      urlEncode(message);

    if (!https.begin(client, url)) {

      Serial.println("Telegram HTTPS connection failed.");
      https.end();

    } else {

      https.addHeader("Content-Type", "application/x-www-form-urlencoded");

      int httpResponseCode = https.POST(payload);

      if (httpResponseCode == 200) {

        Serial.println("Telegram message sent successfully!");
        https.end();
        return true;
      }

      Serial.print("Telegram HTTP error: ");
      Serial.println(httpResponseCode);

      https.end();
    }

    if (attempt < TELEGRAM_MAX_RETRIES) {

      Serial.println("Retrying Telegram...");

      delay(TELEGRAM_RETRY_DELAY);
    }
  }

  Serial.println("Telegram failed after all retries.");

  return false;
}

// ============================================================
// TELEGRAM COMMAND HANDLER
// ============================================================

void handleTelegramCommands() {

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (millis() - lastTelegramCheckTime < TELEGRAM_CHECK_INTERVAL) {
    return;
  }

  lastTelegramCheckTime = millis();

  // Diagnostic: watch for free heap steadily dropping before a reboot
  Serial.printf("Free heap: %u  Min: %u\n", ESP.getFreeHeap(), ESP.getMinFreeHeap());

  feedWatchdog();

  WiFiClientSecure client;
  client.setInsecure();
  client.setHandshakeTimeout(10);   // seconds, stays under the 30 s watchdog

  HTTPClient https;

  String url =
    "https://api.telegram.org/bot" +
    String(TELEGRAM_BOT_TOKEN) +
    "/getUpdates?offset=" +
    String(lastTelegramUpdateID + 1) +
    "&limit=1&timeout=0";

  https.setConnectTimeout(5000);
  https.setTimeout(5000);

  if (!https.begin(client, url)) {

    Serial.println("Telegram command connection failed.");
    https.end();
    return;
  }

  int httpResponseCode = https.GET();

  if (httpResponseCode != 200) {
    https.end();
    return;
  }

  String response = https.getString();

  https.end();

  feedWatchdog();

  // ----------------------------------------------------------
  // FIND UPDATE ID
  // ----------------------------------------------------------

  int updateIDPosition = response.indexOf("\"update_id\":");

  if (updateIDPosition < 0) {
    return;
  }

  int updateIDStart = updateIDPosition + 12;
  int updateIDEnd   = response.indexOf(",", updateIDStart);

  if (updateIDEnd < 0) {
    return;
  }

  long updateID = response.substring(updateIDStart, updateIDEnd).toInt();

  if (updateID <= lastTelegramUpdateID) {
    return;
  }

  // Mark this update as processed
  lastTelegramUpdateID = updateID;

  // ----------------------------------------------------------
  // FIND CHAT ID
  // ----------------------------------------------------------

  String chatMarker = "\"chat\":{\"id\":";

  int chatIDPosition = response.indexOf(chatMarker);

  if (chatIDPosition < 0) {
    return;
  }

  int chatIDStart = chatIDPosition + chatMarker.length();
  int chatIDEnd   = response.indexOf(",", chatIDStart);

  if (chatIDEnd < 0) {
    return;
  }

  String incomingChatID = response.substring(chatIDStart, chatIDEnd);
  incomingChatID.trim();

  // ----------------------------------------------------------
  // SECURITY CHECK
  // ----------------------------------------------------------

  if (incomingChatID != String(TELEGRAM_CHAT_ID)) {
    Serial.println("Unauthorized Telegram command ignored.");
    return;
  }

  // ----------------------------------------------------------
  // FIND COMMAND TEXT
  // ----------------------------------------------------------

  int textPosition = response.indexOf("\"text\":\"");

  if (textPosition < 0) {
    return;
  }

  int textStart = textPosition + 8;
  int textEnd   = response.indexOf("\"", textStart);

  if (textEnd < 0) {
    return;
  }

  String command = response.substring(textStart, textEnd);

  command.trim();
  command.toLowerCase();

  Serial.println();
  Serial.println("========================================");
  Serial.println("       TELEGRAM COMMAND RECEIVED");
  Serial.print("Command: ");
  Serial.println(command);
  Serial.println("========================================");

  // ----------------------------------------------------------
  // COMMAND DISPATCH
  // ----------------------------------------------------------

  if (command == "/status") {

    sendStatusCommand();

  } else if (command == "/voltage") {

    sendVoltageCommand();

  } else if (command == "/wifi") {

    sendWiFiCommand();

  } else if (command == "/networks") {

    sendNetworksCommand();

  } else if (command == "/restart") {

    // Acknowledge this update so Telegram doesn't replay it after reboot
    {
      WiFiClientSecure ackClient;
      ackClient.setInsecure();
      ackClient.setHandshakeTimeout(10);

      HTTPClient ack;
      ack.setConnectTimeout(5000);
      ack.setTimeout(5000);

      String ackUrl =
        "https://api.telegram.org/bot" +
        String(TELEGRAM_BOT_TOKEN) +
        "/getUpdates?offset=" +
        String(lastTelegramUpdateID + 1) +
        "&limit=1&timeout=0";

      if (ack.begin(ackClient, ackUrl)) {
        ack.GET();
        ack.end();
      }
    }

    sendTelegramMessage(
      "ESP32 RESTARTING...\n\n"
      "The system will reboot now."
    );

    delay(1000);

    ESP.restart();

  } else if (command == "/help") {

    sendHelpCommand();

  } else {

    sendTelegramMessage(
      "Unknown command.\n\n"
      "Use /help to see available commands."
    );
  }
}

// ============================================================
// TELEGRAM /STATUS
// ============================================================

void sendStatusCommand() {

  String wifiStatus =
    (WiFi.status() == WL_CONNECTED) ? "Connected" : "Disconnected";

  String criticalStatus =
    criticalAlertActive ? "ACTIVE" : "Normal";

  String message =
    "ESP32 STATUS\n\n"
    "Battery Voltage: " +
    String(lastBatteryVoltage, 2) +
    " V\n"
    "Status: " +
    getBatteryStatus(lastBatteryVoltage) +
    "\n\n"
    "Critical Alerts: " +
    criticalStatus +
    "\n"
    "WiFi: " +
    wifiStatus +
    "\n"
    "Signal: " +
    String(WiFi.RSSI()) +
    " dBm\n"
    "Boot Count: " +
    String(bootCount);

  sendTelegramMessage(message);
}

// ============================================================
// TELEGRAM /VOLTAGE
// ============================================================

void sendVoltageCommand() {

  String message =
    "VOLTAGE DETAILS\n\n"
    "Battery Voltage: " +
    String(lastBatteryVoltage, 2) +
    " V\n"
    "Sensor Voltage: " +
    String(lastSensorVoltage, 3) +
    " V\n"
    "ADC Reading: " +
    String(lastRawADC, 0) +
    "\n\n"
    "Status: " +
    getBatteryStatus(lastBatteryVoltage) +
    "\n"
    "Critical Threshold: < " +
    String(CRITICAL_VOLTAGE, 2) +
    " V\n"
    "Recovery Threshold: >= " +
    String(RECOVERY_VOLTAGE, 2) +
    " V";

  sendTelegramMessage(message);
}

// ============================================================
// TELEGRAM /WIFI
// ============================================================

void sendWiFiCommand() {

  String message;

  if (WiFi.status() == WL_CONNECTED) {

    message =
      "WIFI STATUS\n\n"
      "Status: Connected\n"
      "Signal: " +
      String(WiFi.RSSI()) +
      " dBm\n"
      "IP Address: " +
      WiFi.localIP().toString() +
      "\n"
      "SSID: " +
      String(WiFi.SSID());

  } else {

    message =
      "WIFI STATUS\n\n"
      "Status: Disconnected\n"
      "Automatic reconnection is active.";
  }

  sendTelegramMessage(message);
}

// ============================================================
// TELEGRAM /NETWORKS
// ============================================================

String signalQuality(int rssi) {

  if (rssi >= -50) return "Excellent";
  if (rssi >= -60) return "Good";
  if (rssi >= -70) return "Fair";
  if (rssi >= -80) return "Weak";
  return "Very weak";
}

String macToString(const uint8_t mac[6]) {

  char buf[18];

  snprintf(
    buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
  );

  return String(buf);
}

// Sends an ARP request to one IP and waits briefly for the reply.
// Returns true and fills mac[] if a device answered.
bool arpProbe(IPAddress ip, uint8_t mac[6]) {

  struct netif *nif = netif_default;

  if (nif == NULL) {
    return false;
  }

  ip4_addr_t target;
  IP4_ADDR(&target, ip[0], ip[1], ip[2], ip[3]);

#ifdef LOCK_TCPIP_CORE
  LOCK_TCPIP_CORE();
#endif
  etharp_request(nif, &target);
#ifdef LOCK_TCPIP_CORE
  UNLOCK_TCPIP_CORE();
#endif

  unsigned long start = millis();

  while (millis() - start < ARP_REPLY_WAIT_MS) {

    delay(10);

    struct eth_addr *eth = NULL;
    const ip4_addr_t *ipRet = NULL;

#ifdef LOCK_TCPIP_CORE
    LOCK_TCPIP_CORE();
#endif
    ssize_t idx = etharp_find_addr(nif, &target, &eth, &ipRet);

    if (idx >= 0 && eth != NULL) {
      memcpy(mac, eth->addr, 6);
    }
#ifdef LOCK_TCPIP_CORE
    UNLOCK_TCPIP_CORE();
#endif

    if (idx >= 0) {
      return true;
    }
  }

  return false;
}

void sendNetworksCommand() {

  if (WiFi.status() != WL_CONNECTED) {

    sendTelegramMessage(
      "Network details unavailable.\n\n"
      "WiFi is currently disconnected."
    );

    return;
  }

  IPAddress myIP    = WiFi.localIP();
  IPAddress gateway = WiFi.gatewayIP();

  String prefix =
    String(myIP[0]) + "." +
    String(myIP[1]) + "." +
    String(myIP[2]) + ".";

  int rssi = WiFi.RSSI();

  String message =
    "NETWORK DEVICES\n\n"
    "SSID: " + WiFi.SSID() + "\n"
    "Signal: " + String(rssi) + " dBm (" + signalQuality(rssi) + ")\n"
    "Scanned: " + prefix + String(SCAN_FIRST_HOST) +
    " - " + prefix + String(SCAN_LAST_HOST) + "\n\n";

  int found = 0;

  for (int host = SCAN_FIRST_HOST; host <= SCAN_LAST_HOST; host++) {

    feedWatchdog();

    IPAddress target(myIP[0], myIP[1], myIP[2], (uint8_t)host);

    uint8_t mac[6];
    String line;

    if (target == myIP) {

      WiFi.macAddress(mac);

      line = target.toString() + "  " + macToString(mac) + "  (this ESP32)\n";

    } else if (arpProbe(target, mac)) {

      line = target.toString() + "  " + macToString(mac);

      if (target == gateway) {
        line += "  (router)";
      }

      line += "\n";

    } else {

      continue;
    }

    found++;

    // Telegram messages are limited to 4096 characters
    if (message.length() + line.length() > 3800) {
      sendTelegramMessage(message);
      message = "";
    }

    message += line;
  }

  message += "\nDevices found: " + String(found) + " (including this ESP32)";

  sendTelegramMessage(message);
}

// ============================================================
// TELEGRAM /HELP
// ============================================================

void sendHelpCommand() {

  String message =
    "ESP32 REMOTE CONTROL\n\n"

    "Available commands:\n\n"

    "/status\n"
    "Current battery and system status.\n\n"

    "/voltage\n"
    "Detailed voltage and ADC information.\n\n"

    "/wifi\n"
    "WiFi connection and signal information.\n\n"

    "/networks\n"
    "Connected network details and devices on the network.\n\n"

    "/restart\n"
    "Restart the ESP32 remotely.\n\n"

    "/help\n"
    "Show this command list.";

  sendTelegramMessage(message);
}

// ============================================================
// READ BATTERY VOLTAGE
// ============================================================

float readBatteryVoltage(float &rawADC, float &sensorVoltage) {

  long total = 0;

  for (int i = 0; i < NUM_READINGS; i++) {

    total += analogRead(VOLTAGE_PIN);

    delay(5);
  }

  rawADC = total / (float)NUM_READINGS;

  sensorVoltage = (rawADC / 4095.0) * 3.3;

  return sensorVoltage * SENSOR_RATIO;
}

// ============================================================
// BATTERY STATUS
// ============================================================

String getBatteryStatus(float batteryVoltage) {

  if (batteryVoltage >= MAX_VOLTAGE) {
    return "FULL / MAX";
  } else if (batteryVoltage >= MEDIUM_VOLTAGE) {
    return "MEDIUM";
  } else if (batteryVoltage >= LOW_VOLTAGE) {
    return "LOW";
  } else if (batteryVoltage >= CRITICAL_VOLTAGE) {
    return "CRITICAL LOW";
  } else {
    return "BELOW CRITICAL";
  }
}

// ============================================================
// NORMAL TELEGRAM REPORT
// ============================================================

void sendNormalReport(
  float batteryVoltage,
  float sensorVoltage,
  float rawADC,
  String status
) {

  String wifiStatus;

  if (WiFi.status() == WL_CONNECTED) {

    wifiStatus =
      "Connected\n"
      "Signal: " +
      String(WiFi.RSSI()) +
      " dBm";

  } else {

    wifiStatus = "Disconnected";
  }

  String message =
    "ESP32 VOLTAGE UPDATE\n\n"
    "Battery Voltage: " +
    String(batteryVoltage, 2) +
    " V\n"
    "Sensor Voltage: " +
    String(sensorVoltage, 3) +
    " V\n"
    "ADC Reading: " +
    String(rawADC, 0) +
    "\n"
    "Status: " +
    status +
    "\n\n"
    "WiFi: " +
    wifiStatus +
    "\n"
    "Boot Count: " +
    String(bootCount);

  sendTelegramMessage(message);
}

// ============================================================
// CRITICAL ALERT
// ============================================================

void sendCriticalAlert(
  float batteryVoltage,
  float sensorVoltage,
  float rawADC
) {

  String message =
    "CRITICAL BATTERY ALERT\n\n"
    "Battery Voltage: " +
    String(batteryVoltage, 2) +
    " V\n"
    "Status: BELOW CRITICAL\n\n"
    "Sensor Voltage: " +
    String(sensorVoltage, 3) +
    " V\n"
    "ADC Reading: " +
    String(rawADC, 0) +
    "\n"
    "Critical threshold: " +
    String(CRITICAL_VOLTAGE, 2) +
    " V\n\n"
    "Alert repeats every 10 minutes\n"
    "until the battery recovers.";

  sendTelegramMessage(message);
}

// ============================================================
// RECOVERY ALERT
// ============================================================

void sendRecoveryAlert(float batteryVoltage, String status) {

  String message =
    "BATTERY RECOVERED\n\n"
    "Battery Voltage: " +
    String(batteryVoltage, 2) +
    " V\n"
    "Status: " +
    status +
    "\n\n"
    "Critical alerts have stopped.";

  sendTelegramMessage(message);
}

// ============================================================
// HEARTBEAT
// ============================================================

void sendHeartbeat() {

  String wifiStatus;

  if (WiFi.status() == WL_CONNECTED) {

    wifiStatus =
      "Connected\n"
      "Signal: " +
      String(WiFi.RSSI()) +
      " dBm";

  } else {

    wifiStatus = "Disconnected";
  }

  String message =
    "ESP32 MONITORING HEARTBEAT\n\n"
    "Battery Voltage: " +
    String(lastBatteryVoltage, 2) +
    " V\n"
    "Status: " +
    getBatteryStatus(lastBatteryVoltage) +
    "\n\n"
    "WiFi: " +
    wifiStatus +
    "\n"
    "Boot Count: " +
    String(bootCount) +
    "\n"
    "System: Running normally\n"
    "Heartbeat: Every 24 hours";

  sendTelegramMessage(message);
}

// ============================================================
// PROCESS VOLTAGE READING
// ============================================================

void processVoltageReading() {

  float rawADC;
  float sensorVoltage;

  float batteryVoltage = readBatteryVoltage(rawADC, sensorVoltage);

  // ----------------------------------------------------------
  // SENSOR SANITY CHECK
  // ----------------------------------------------------------

  if (batteryVoltage < MIN_VALID_VOLTAGE || batteryVoltage > MAX_VALID_VOLTAGE) {

    Serial.println();
    Serial.println("========================================");
    Serial.println("       INVALID SENSOR READING");
    Serial.println("========================================");

    Serial.print("Battery Voltage: ");
    Serial.print(batteryVoltage, 2);
    Serial.println(" V");

    Serial.println("Reading ignored.");
    Serial.println("Critical alert NOT triggered.");

    return;
  }

  // ----------------------------------------------------------
  // SAVE VALID READING
  // ----------------------------------------------------------

  lastBatteryVoltage = batteryVoltage;
  lastSensorVoltage  = sensorVoltage;
  lastRawADC         = rawADC;

  String status = getBatteryStatus(batteryVoltage);

  // ----------------------------------------------------------
  // SERIAL OUTPUT
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("========================================");
  Serial.println("          VOLTAGE READING");
  Serial.println("========================================");

  Serial.print("ADC Reading     : ");
  Serial.println(rawADC, 0);

  Serial.print("Sensor Voltage  : ");
  Serial.print(sensorVoltage, 3);
  Serial.println(" V");

  Serial.print("Battery Voltage : ");
  Serial.print(batteryVoltage, 2);
  Serial.println(" V");

  Serial.print("Battery Status  : ");
  Serial.println(status);

  // ----------------------------------------------------------
  // NORMAL HOURLY REPORT
  // ----------------------------------------------------------

  if (millis() - lastNormalReportTime >= NORMAL_REPORT_INTERVAL) {

    lastNormalReportTime = millis();

    if (WiFi.status() == WL_CONNECTED) {
      sendNormalReport(batteryVoltage, sensorVoltage, rawADC, status);
    }
  }

  // ----------------------------------------------------------
  // CRITICAL DETECTION
  // ----------------------------------------------------------

  if (batteryVoltage < CRITICAL_VOLTAGE) {

    consecutiveRecoveryReadings = 0;
    consecutiveCriticalReadings++;

    Serial.print("Critical confirmation: ");
    Serial.print(consecutiveCriticalReadings);
    Serial.print("/");
    Serial.println(REQUIRED_CRITICAL_READINGS);

    if (consecutiveCriticalReadings >= REQUIRED_CRITICAL_READINGS) {

      if (!criticalAlertActive) {

        criticalAlertActive = true;

        consecutiveCriticalReadings = REQUIRED_CRITICAL_READINGS;

        lastCriticalAlertTime = millis();

        Serial.println();
        Serial.println("CRITICAL CONDITION CONFIRMED");

        sendCriticalAlert(batteryVoltage, sensorVoltage, rawADC);
      }
    }
  }

  // ----------------------------------------------------------
  // RECOVERY DETECTION
  // ----------------------------------------------------------

  else if (batteryVoltage >= RECOVERY_VOLTAGE) {

    consecutiveCriticalReadings = 0;

    if (criticalAlertActive) {

      consecutiveRecoveryReadings++;

      Serial.print("Recovery confirmation: ");
      Serial.print(consecutiveRecoveryReadings);
      Serial.print("/");
      Serial.println(REQUIRED_RECOVERY_READINGS);

      if (consecutiveRecoveryReadings >= REQUIRED_RECOVERY_READINGS) {

        criticalAlertActive = false;
        consecutiveRecoveryReadings = 0;

        sendRecoveryAlert(batteryVoltage, status);

        Serial.println("Battery recovery confirmed.");
      }
    }
  }
}

// ============================================================
// REPEATED CRITICAL MONITORING
// ============================================================

void handleCriticalMonitoring() {

  if (!criticalAlertActive) {
    return;
  }

  if (millis() - lastCriticalAlertTime < CRITICAL_ALERT_INTERVAL) {
    return;
  }

  lastCriticalAlertTime = millis();

  Serial.println();
  Serial.println("========================================");
  Serial.println("       CRITICAL MONITORING CHECK");
  Serial.println("========================================");

  float rawADC;
  float sensorVoltage;

  float batteryVoltage = readBatteryVoltage(rawADC, sensorVoltage);

  // ----------------------------------------------------------
  // INVALID READING
  // ----------------------------------------------------------

  if (batteryVoltage < MIN_VALID_VOLTAGE || batteryVoltage > MAX_VALID_VOLTAGE) {

    Serial.println("Invalid critical-monitoring reading.");
    Serial.println("Alert state unchanged.");

    return;
  }

  lastBatteryVoltage = batteryVoltage;
  lastSensorVoltage  = sensorVoltage;
  lastRawADC         = rawADC;

  Serial.print("Battery Voltage: ");
  Serial.print(batteryVoltage, 2);
  Serial.println(" V");

  // ----------------------------------------------------------
  // STILL CRITICAL
  // ----------------------------------------------------------

  if (batteryVoltage < CRITICAL_VOLTAGE) {

    Serial.println("Status: STILL CRITICAL");

    consecutiveRecoveryReadings = 0;

    sendCriticalAlert(batteryVoltage, sensorVoltage, rawADC);

    return;
  }

  // ----------------------------------------------------------
  // RECOVERY
  // ----------------------------------------------------------

  if (batteryVoltage >= RECOVERY_VOLTAGE) {

    consecutiveRecoveryReadings++;

    Serial.print("Recovery confirmation: ");
    Serial.print(consecutiveRecoveryReadings);
    Serial.print("/");
    Serial.println(REQUIRED_RECOVERY_READINGS);

    if (consecutiveRecoveryReadings >= REQUIRED_RECOVERY_READINGS) {

      criticalAlertActive = false;
      consecutiveRecoveryReadings = 0;

      sendRecoveryAlert(batteryVoltage, getBatteryStatus(batteryVoltage));

      Serial.println("Battery recovered.");
      Serial.println("Critical alerts stopped.");
    }
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  // ----------------------------------------------------------
  // ADC
  // ----------------------------------------------------------

  analogReadResolution(12);
  analogSetPinAttenuation(VOLTAGE_PIN, ADC_11db);

  // ----------------------------------------------------------
  // BOOT COUNTER
  // ----------------------------------------------------------

  updateBootCounter();

  // ----------------------------------------------------------
  // STARTUP INFORMATION
  // ----------------------------------------------------------

  Serial.println();
  Serial.println("========================================");
  Serial.println("     ESP32 VOLTAGE MONITOR v2");
  Serial.println("========================================");

  Serial.print("Firmware Version: ");
  Serial.println(FIRMWARE_VERSION);

  Serial.print("Boot Count: ");
  Serial.println(bootCount);

  Serial.print("Reset Reason: ");
  Serial.println(getResetReason());

  Serial.println();
  Serial.println("Normal measurement: 10 minutes");
  Serial.println("Normal Telegram report: 1 hour");
  Serial.println("Critical alert interval: 10 minutes");
  Serial.println("Heartbeat interval: 24 hours");
  Serial.println("Telegram commands: Every 5 seconds");

  Serial.print("Critical threshold: ");
  Serial.print(CRITICAL_VOLTAGE, 2);
  Serial.println(" V");

  Serial.print("Recovery threshold: ");
  Serial.print(RECOVERY_VOLTAGE, 2);
  Serial.println(" V");

  Serial.println("========================================");

  // ----------------------------------------------------------
  // WATCHDOG
  // ----------------------------------------------------------

  Serial.println("Starting watchdog...");

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  esp_task_wdt_config_t wdt_config = {
    .timeout_ms     = WATCHDOG_TIMEOUT_SECONDS * 1000,
    .idle_core_mask = 0,
    .trigger_panic  = true
  };

  esp_task_wdt_deinit();
  esp_task_wdt_init(&wdt_config);

#else

  esp_task_wdt_init(WATCHDOG_TIMEOUT_SECONDS, true);

#endif

  esp_task_wdt_add(NULL);

  Serial.println("Watchdog enabled.");

  // ----------------------------------------------------------
  // WIFI
  // ----------------------------------------------------------

  WiFi.mode(WIFI_STA);

  connectToWiFi();

  // ----------------------------------------------------------
  // INITIAL TIMERS
  // ----------------------------------------------------------

  lastMeasurementTime   = millis() - MEASUREMENT_INTERVAL;
  lastNormalReportTime  = millis() - NORMAL_REPORT_INTERVAL;
  lastHeartbeatTime     = millis();
  lastTelegramCheckTime = millis();

  // ----------------------------------------------------------
  // WAIT FOR WIFI (up to 15 s, under the 30 s watchdog)
  // ----------------------------------------------------------

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.waitForConnectResult(15000);
  }

  feedWatchdog();

  // ----------------------------------------------------------
  // STARTUP TELEGRAM
  // ----------------------------------------------------------

  if (WiFi.status() == WL_CONNECTED) {

    String startupMessage =
      "ESP32 VOLTAGE MONITOR ONLINE\n\n"
      "Version: " +
      String(FIRMWARE_VERSION) +
      "\n"
      "System: Started successfully\n"
      "Boot Count: " +
      String(bootCount) +
      "\n"
      "Reset Reason: " +
      getResetReason() +
      "\n\n"
      "WiFi: Connected\n"
      "Normal reports: 1 hour\n"
      "Heartbeat: 24 hours\n"
      "Remote commands: Enabled\n\n"
      "Critical: < " +
      String(CRITICAL_VOLTAGE, 2) +
      " V\n"
      "Recovery: >= " +
      String(RECOVERY_VOLTAGE, 2) +
      " V";

    sendTelegramMessage(startupMessage);
  }
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  feedWatchdog();

  handleWiFi();

  handleTelegramCommands();

  if (millis() - lastMeasurementTime >= MEASUREMENT_INTERVAL) {

    lastMeasurementTime = millis();

    processVoltageReading();
  }

  handleCriticalMonitoring();

  if (millis() - lastHeartbeatTime >= HEARTBEAT_INTERVAL) {

    lastHeartbeatTime = millis();

    if (WiFi.status() == WL_CONNECTED) {
      sendHeartbeat();
    } else {
      Serial.println("Heartbeat skipped - WiFi unavailable.");
    }
  }

  delay(100);
}
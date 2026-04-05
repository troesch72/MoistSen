// MoistSen_Refactored + Captive Portal (Cleaned & Integrated, Fixed)
// Version: 2.7
// - Captive Portal fully integrated (AP fallback + config form)
// - All string literals use (no raw newlines inside quotes)
// - All null terminators are '\0' (copy-safe)
// - Command enum + prototypes placed before functions (Arduino auto-prototype fix)
// - Versioned EEPROM settings; Telegram + MQTT optional
// - Safer MQTT, TLS, thresholds, cooldown alerts
// - Fixed: no hard-coded Telegram token/chat ID defaults
// - Fixed: per-sensor address table for Dallas probes
// - Fixed: MQTT topic structure more consistent
// - Fixed: SingleTempSend behavior across all probes
// - Fixed: removed server.reset(), cleaned HTML text

#include <Arduino.h>
#include <EEPROM.h>
#include <assert.h>
#include <ctype.h>
#include <time.h>
#include <string.h>

#if defined(ESP8266)
  #include <ESP8266WiFi.h>
  #include <ESPAsyncTCP.h>
#elif defined(ESP32)
  #include <WiFi.h>
  #include <AsyncTCP.h>
#endif

#include <ESPAsyncWebServer.h>
#include <ElegantOTA.h>

#include <PubSubClient.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>

#include <OneWire.h>
#include <DallasTemperature.h>

#include "DHT.h"

// ===== begin: command declarations (place before any functions) =====
enum class Cmd : uint8_t { Help, Status, TempOnce, MsgOn, MsgOff, SetMin, SetMax, SetBot, Unknown };
struct CmdSpec { const char* name; Cmd id; };
Cmd parseCommand(String txt, String& arg);
void handleCommand(const String& text);
void sendHelp();
void sendStatus();
void sendHelpCompact();
void sendStatusCompact();
void handleSaveSettings(AsyncWebServerRequest *req);
void buildTelegramNamespace(char* dest, size_t destSize);
// ===== end: command declarations =====

// ---------------- Sensors / Pins ----------------
#define DHTTYPE DHT11
const int DHTPin = 5;  // ESP-12E NodeMCU: GPIO5 = D1

#ifdef ESP8266
  #define AOUT_PIN A0
#else
  #define AOUT_PIN 36           // Choose a valid ADC pin if using ESP32
#endif

const int oneWireBus = 14;      // Dallas/OneWire data pin
const int ledPin     = 2;       // Onboard LED

#if defined(ESP8266)
  X509List cert(TELEGRAM_CERTIFICATE_ROOT);
#endif

WiFiClient        espClient;
PubSubClient      client(espClient);
WiFiClientSecure  secured_client;
AsyncWebServer    server(80);
IPAddress IP;

OneWire oneWire(oneWireBus);
DallasTemperature sensors(&oneWire);
DHT dht(DHTPin, DHTTYPE);

// Per-sensor address table
DeviceAddress tempDeviceAddress[10];
int numberOfDevices = 0;

const char* BOTTYPE = "MOIS";
char BOTNAME[32];                // e.g., "MOISOne_"

float fDegreesC[10] = {0};
float MinTemp[10]   = {0};
float MaxTemp[10]   = {0};
float fHumidity     = NAN;
int   nMoistureVal  = 0;

bool  SingleTempSend   = false;
bool  m_bOutputSerial  = true;

time_t now;
time_t lastWriteTime;
const uint32_t MinWriteTime = 60 * 5;   // seconds

uint32_t lastAlertSec[10] = {0};
const uint32_t ALERT_COOLDOWN = 5 * 60; // seconds

const char FW_VERSION[] = "2.7";

UniversalTelegramBot* MsgBot = nullptr;  // created after settings

// ---------------- Settings ----------------
constexpr uint8_t  SETTINGS_VERSION = 3;
constexpr uint16_t EEPROM_BYTES     = 512;

struct Settings {
  uint8_t  version;
  // Wi‑Fi
  char ssid[32];
  char pass[32];
  // Telegram
  char botToken[64];
  char chatId[32];
  char botname[16];
  // MQTT
  char mqttServer[64];
  char mqttUser[32];
  char mqttPass[32];
  char mqttClientName[32];
  // Behavior
  bool   constTemps;
  int8_t minTemp0;
  int8_t maxTemp0;

  uint16_t moistureInterval;   // seconds
  uint16_t humidityInterval;   // seconds
  uint16_t tempInterval;       // seconds

 
};

Settings gSettings;

void saveSettings();

static void sanitizeSettings(Settings& s) {
  if (s.moistureInterval == 0 || s.moistureInterval > 3600) s.moistureInterval = 5;
  if (s.humidityInterval == 0 || s.humidityInterval > 3600) s.humidityInterval = 5;
  if (s.tempInterval == 0 || s.tempInterval > 3600) s.tempInterval = 5;
}

static void printHtmlEscaped(Print& out, const char* value) {
  if (!value) return;
  while (*value) {
    switch (*value) {
      case '&': out.print(F("&amp;"));  break;
      case '<': out.print(F("&lt;"));   break;
      case '>': out.print(F("&gt;"));   break;
      case '"': out.print(F("&quot;")); break;
      case '\'': out.print(F("&#39;")); break;
      default: out.print(*value);       break;
    }
    value++;
  }
}

static const char* mqttTopicClientName() {
  return strlen(gSettings.mqttClientName) ? gSettings.mqttClientName : BOTNAME;
}

static void buildMqttTopic(char* dest, size_t destSize, const char* sensorGroup, const char* sensorType, int sensorIndex = -1) {
  const char* clientName = mqttTopicClientName();
  if (sensorIndex >= 0) {
    snprintf(dest, destSize, "home/%s/%s/%s/%02d", clientName, sensorGroup, sensorType, sensorIndex);
  } else {
    snprintf(dest, destSize, "home/%s/%s/%s", clientName, sensorGroup, sensorType);
  }
}

void buildTelegramNamespace(char* dest, size_t destSize) {
  const char* source = mqttTopicClientName();
  size_t j = 0;
  if (destSize == 0) return;
  for (size_t i = 0; source[i] != '\0' && j + 1 < destSize; i++) {
    char ch = source[i];
    if (isalnum((unsigned char)ch)) {
      dest[j++] = (char)tolower((unsigned char)ch);
    } else if (ch == '_' || ch == '-') {
      dest[j++] = '_';
    }
  }
  if (j == 0 && destSize > 1) {
    dest[j++] = 'b';
    dest[j++] = 'o';
    if (j < destSize) dest[j++] = 't';
  }
  dest[j] = '\0';
}

static inline void setDefaults(Settings& s) {
  s.version = SETTINGS_VERSION;
  // Wi-Fi defaults: open for user to configure
  strlcpy(s.ssid,           "",             sizeof(s.ssid));
  strlcpy(s.pass,           "",             sizeof(s.pass));

  // Telegram defaults: empty (must be configured via captive portal)
  strlcpy(s.botToken,       "",             sizeof(s.botToken));
  strlcpy(s.chatId,         "",             sizeof(s.chatId));
  strlcpy(s.botname,        "One",          sizeof(s.botname));

  // MQTT defaults: local broker as a reasonable starting point
  strlcpy(s.mqttServer,     "192.168.1.18", sizeof(s.mqttServer));
  strlcpy(s.mqttUser,       "",             sizeof(s.mqttUser));
  strlcpy(s.mqttPass,       "",             sizeof(s.mqttPass));
  strlcpy(s.mqttClientName, "HousePlant",   sizeof(s.mqttClientName));

  s.constTemps = true;
  s.minTemp0   = 20;
  s.maxTemp0   = 40;

  s.moistureInterval = 5;
  s.humidityInterval = 5;
  s.tempInterval = 5;

}

void loadSettings() {
  EEPROM.begin(EEPROM_BYTES);
  EEPROM.get(0, gSettings);
  if (gSettings.version != SETTINGS_VERSION) {
    setDefaults(gSettings);
    saveSettings();
  } else {
    sanitizeSettings(gSettings);
  }
}

void saveSettings() {
  sanitizeSettings(gSettings);
  gSettings.version = SETTINGS_VERSION;
  EEPROM.put(0, gSettings);
  EEPROM.commit();
}

void buildBotName() {
  snprintf(BOTNAME, sizeof(BOTNAME), "%s%s_", BOTTYPE, gSettings.botname);
}

void applyBaseThresholds() {
  for (int i = 0; i < 10; i++) {
    MinTemp[i] = gSettings.minTemp0;
    MaxTemp[i] = gSettings.maxTemp0;
  }
}

// ---------------- Utilities ----------------
void printAddress(const DeviceAddress deviceAddress) {
  for (uint8_t i = 0; i < 8; i++) {
    if (deviceAddress[i] < 16) Serial.print("0");
    Serial.print(deviceAddress[i], HEX);
  }
}

float ReadSensors(int SensorNumber) {
  if (SensorNumber < 0 || SensorNumber >= numberOfDevices) return NAN;
  return sensors.getTempC(tempDeviceAddress[SensorNumber]);
}

void PrintTemperature(int Device, float DegC) {
  Serial.printf("Sensor %d: %.2f C (%.2f F)\n", Device, DegC, DallasTemperature::toFahrenheit(DegC));
}

// ---------------- TLS / WiFi / MQTT ----------------
void setupTLS() {
#if defined(ESP8266)
  secured_client.setTrustAnchors(&cert);
#else
  secured_client.setCACert(TELEGRAM_CERTIFICATE_ROOT);
#endif
}

bool connectToWiFiSTA(uint16_t timeout_ms = 15000) {
  if (strlen(gSettings.ssid) == 0) return false;
  WiFi.mode(WIFI_STA);
#if defined(ESP8266) || defined(ESP32)
  WiFi.setSleep(false);
#endif
  WiFi.begin(gSettings.ssid, gSettings.pass);
  WiFi.setAutoReconnect(true);
  Serial.printf("\nConnecting to WiFi SSID '%s'\n", gSettings.ssid);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeout_ms) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi FAILED");
    return false;
  }
  Serial.printf("\nWiFi OK, IP: %s\n", WiFi.localIP().toString().c_str());
  configTime(0, 0, "pool.ntp.org");
  uint32_t tstart = millis();
  time_t t;
  do { t = time(nullptr); delay(100); } while (t < 24 * 3600 && millis() - tstart < 8000);
  now = time(nullptr);
  lastWriteTime = now > 0 ? now - MinWriteTime : 0;
  setupTLS();
  return true;
}

void createTelegramBotIfReady() {
  if (MsgBot) return;
  if (strlen(gSettings.botToken) == 0) return;
  MsgBot = new UniversalTelegramBot(gSettings.botToken, secured_client);
}

void mqttCallback(char* topic, byte* message, unsigned int length) {
  static char buf[256];
  unsigned int n = (length < sizeof(buf)-1) ? length : sizeof(buf)-1;
  memcpy(buf, message, n);
  buf[n] = '\0';
  Serial.printf("MQTT [%s]: %s\n", topic, buf);
}

void ensureMqtt() {
  static unsigned long lastAttempt = 0;
  if (client.connected()) return;
  if (strlen(gSettings.mqttServer) == 0) return;
  unsigned long nowMs = millis();
  if (nowMs - lastAttempt < 5000UL) return;
  lastAttempt = nowMs;
  client.setServer(gSettings.mqttServer, 1883);
  Serial.print("MQTT connecting...");
  char statusTopic[96];
  buildMqttTopic(statusTopic, sizeof(statusTopic), "device", "status");
  bool ok = client.connect(
    gSettings.mqttClientName,
    (strlen(gSettings.mqttUser) ? gSettings.mqttUser : NULL),
    (strlen(gSettings.mqttPass) ? gSettings.mqttPass : NULL),
    statusTopic,
    1,
    true,
    "offline"
  );
  if (ok) {
    Serial.println("OK");
    client.publish(statusTopic, "online", true);
  } else {
    Serial.printf("fail rc=%d\n", client.state());
  }
}

// ---------------- Commands (Telegram) ----------------
const CmdSpec kCmds[] = {
  {"help",   Cmd::Help},
  {"status", Cmd::Status},
  {"temp",   Cmd::TempOnce},
  {"msgOn",  Cmd::MsgOn},
  {"msgOff", Cmd::MsgOff},
  {"setMin", Cmd::SetMin},
  {"setMax", Cmd::SetMax},
  {"setBot", Cmd::SetBot}
};

Cmd parseCommand(String txt, String& arg) {
  txt.trim();
  if (!txt.startsWith("/")) return Cmd::Unknown;
  txt.remove(0, 1);
  int sp = txt.indexOf(' ');
  String cmd = sp >= 0 ? txt.substring(0, sp) : txt;
  arg        = sp >= 0 ? txt.substring(sp + 1) : "";
  int at = cmd.indexOf('@');
  if (at >= 0) cmd = cmd.substring(0, at);

  char ns[32];
  buildTelegramNamespace(ns, sizeof(ns));
  String namespacedPrefix = String(ns) + "_";
  if (cmd.startsWith(namespacedPrefix)) {
    cmd = cmd.substring(namespacedPrefix.length());
  }

  if (cmd.equalsIgnoreCase("help")) return Cmd::Help;
  if (cmd.equalsIgnoreCase("status")) return Cmd::Status;
  if (cmd.equalsIgnoreCase("temp")) return Cmd::TempOnce;
  if (cmd.equalsIgnoreCase("msg_on") || cmd.equalsIgnoreCase("msgOn")) return Cmd::MsgOn;
  if (cmd.equalsIgnoreCase("msg_off") || cmd.equalsIgnoreCase("msgOff")) return Cmd::MsgOff;
  if (cmd.equalsIgnoreCase("set_min") || cmd.equalsIgnoreCase("setMin")) return Cmd::SetMin;
  if (cmd.equalsIgnoreCase("set_max") || cmd.equalsIgnoreCase("setMax")) return Cmd::SetMax;
  if (cmd.equalsIgnoreCase("set_name") || cmd.equalsIgnoreCase("setBot")) return Cmd::SetBot;
  return Cmd::Unknown;
}

void sendHelp() {
  if (!MsgBot || strlen(gSettings.chatId) == 0) return;
  String s = String(BOTNAME) + "commands:\n";
  s += "/" + String(BOTNAME) + "help - List commands\n";
  s += "/" + String(BOTNAME) + "status - Status\n";
  s += "/" + String(BOTNAME) + "temp - Send one temperature now\n";
  s += "/" + String(BOTNAME) + "msgOn - Periodic temp msgs ON\n";
  s += "/" + String(BOTNAME) + "msgOff - Periodic temp msgs OFF\n";
  s += "/" + String(BOTNAME) + "setMin <°C>\n";
  s += "/" + String(BOTNAME) + "setMax <°C>\n";
  s += "/" + String(BOTNAME) + "setBot <Name>";
  MsgBot->sendMessage(gSettings.chatId, s);
}

void sendStatus() {
  if (!MsgBot || strlen(gSettings.chatId) == 0) return;
  String s = String(BOTNAME) + "STATUS:";
  s += "\nIPAddr: "; s += WiFi.localIP().toString().c_str();
  s += "\nAutoSend Temps: "; s += (gSettings.constTemps ? "True" : "False");
  s += "\nMoisture: "; s += nMoistureVal;
  s += "\nSensors: "; s += numberOfDevices;
  for (int i = 0; i < numberOfDevices; i++) {
    s += "\n  Temp[" + String(i) + "]: " + String(fDegreesC[i], 1) + " C (" + String(MinTemp[i], 0) + "/" + String(MaxTemp[i], 0) + ")";
  }
  MsgBot->sendMessage(gSettings.chatId, s);
}

void sendHelpCompact() {
  if (!MsgBot || strlen(gSettings.chatId) == 0) return;
  char ns[32];
  buildTelegramNamespace(ns, sizeof(ns));
  char msg[512];
  snprintf(
    msg,
    sizeof(msg),
    "Commands:\n/help - List commands\n/%s_status - Status\n/%s_temp - Send one temperature now\n/%s_msg_on - Periodic temp messages ON\n/%s_msg_off - Periodic temp messages OFF\n/%s_set_min <C>\n/%s_set_max <C>\n/%s_set_name <Name>",
    ns, ns, ns, ns, ns, ns, ns
  );
  MsgBot->sendMessage(gSettings.chatId, msg);
}

void sendStatusCompact() {
  if (!MsgBot || strlen(gSettings.chatId) == 0) return;
  char ns[32];
  buildTelegramNamespace(ns, sizeof(ns));
  char msg[512];
  char line[80];
  snprintf(
    msg,
    sizeof(msg),
    "%sSTATUS:\nMQTT Client: %s\nTelegram Cmds: /%s_help...\nIPAddr: %s\nAutoSend Temps: %s\nMoisture: %d\nSensors: %d",
    BOTNAME,
    mqttTopicClientName(),
    ns,
    WiFi.localIP().toString().c_str(),
    gSettings.constTemps ? "True" : "False",
    nMoistureVal,
    numberOfDevices
  );
  for (int i = 0; i < numberOfDevices && i < 10; i++) {
    snprintf(line, sizeof(line), "\n  Temp[%d]: %.1f C (%.0f/%.0f)", i, fDegreesC[i], MinTemp[i], MaxTemp[i]);
    strlcat(msg, line, sizeof(msg));
  }
  MsgBot->sendMessage(gSettings.chatId, msg);
}

void handleCommand(const String& text) {
  if (!MsgBot || strlen(gSettings.chatId) == 0) return;
  String arg;
  switch (parseCommand(text, arg)) {
    case Cmd::Help:
      sendHelpCompact();
      break;
    case Cmd::Status:
      sendStatusCompact();
      break;
    case Cmd::TempOnce:
      SingleTempSend = true;
      break;
    case Cmd::MsgOn:
      gSettings.constTemps = true;
      saveSettings();
      MsgBot->sendMessage(gSettings.chatId, "Auto temp messages ON");
      break;
    case Cmd::MsgOff:
      gSettings.constTemps = false;
      saveSettings();
      MsgBot->sendMessage(gSettings.chatId, "Auto temp messages OFF");
      break;
    case Cmd::SetMin: {
      int v = arg.toInt();
      if (v > -40 && v < 125) {
        gSettings.minTemp0 = v;
        saveSettings();
        applyBaseThresholds();
        MsgBot->sendMessage(gSettings.chatId, String("Min temp set to ") + v);
      } else {
        MsgBot->sendMessage(gSettings.chatId, "Invalid min (°C). Try -40..124");
      }
      break;
    }
    case Cmd::SetMax: {
      int v = arg.toInt();
      if (v > -40 && v < 125) {
        gSettings.maxTemp0 = v;
        saveSettings();
        applyBaseThresholds();
        MsgBot->sendMessage(gSettings.chatId, String("Max temp set to ") + v);
      } else {
        MsgBot->sendMessage(gSettings.chatId, "Invalid max (°C). Try -40..124");
      }
      break;
    }
    case Cmd::SetBot: {
      String name = arg; name.trim();
      if (name.endsWith("_")) name.remove(name.length() - 1);
      if (name.length() == 0 || name.length() >= (int)sizeof(gSettings.botname)) {
        MsgBot->sendMessage(gSettings.chatId, "Invalid bot name length");
        break;
      }
      strlcpy(gSettings.botname, name.c_str(), sizeof(gSettings.botname));
      saveSettings();
      buildBotName();
      char ns[32];
      buildTelegramNamespace(ns, sizeof(ns));
      MsgBot->sendMessage(gSettings.chatId, String("Bot renamed to ") + BOTNAME + " Commands now use /" + ns + "_...");
      sendHelpCompact();
      break;
    }
    case Cmd::Unknown:
    default:
      Serial.println(String("Unknown command: ") + text);
      break;
  }
}

// ---------------- Captive Portal ----------------
const char* AP_SSID = "MoistSen-Setup";
const char* AP_PASS = "12345678"; // 8+ chars required

void handleConfigPage(AsyncWebServerRequest *req) {
    String html = "<html><head><meta name='viewport' content='width=device-width,initial-scale=1'><title>MoistSen Setup</title></head><body>";
    html += "<h2>MoistSen Provisioning</h2>";
    html += "<form action='/save' method='POST'>";
    html += "<h3>Wi-Fi</h3>";
    html += "SSID: <input name='ssid' value='"; html += gSettings.ssid; html += "'><br>";
    html += "Pass: <input name='pass' type='password' value='"; html += gSettings.pass; html += "'><br>";
    html += "<h3>Telegram</h3>";
    html += "Bot Token: <input name='btoken' value='"; html += gSettings.botToken; html += "' size='50'><br>";
    html += "Chat ID: <input name='chatid' value='"; html += gSettings.chatId; html += "'><br>";
    html += "Bot Suffix (e.g., One): <input name='bname' value='"; html += gSettings.botname; html += "'><br>";
    html += "<h3>MQTT</h3>";
    html += "Server: <input name='mqhost' value='"; html += gSettings.mqttServer; html += "'><br>";
    html += "Username: <input name='mquser' value='"; html += gSettings.mqttUser; html += "'><br>";
    html += "Password: <input name='mqpass' type='password' value='"; html += gSettings.mqttPass; html += "'><br>";
    html += "Client Name: <input name='mqcli' value='"; html += gSettings.mqttClientName; html += "'><br>";
    html += "<h3>Behavior</h3>";
    html += "Min Temp (°C): <input name='tmin' value='"; html += gSettings.minTemp0; html += "'><br>";
    html += "Max Temp (°C): <input name='tmax' value='"; html += gSettings.maxTemp0; html += "'><br>";
    html += "Auto Send Temps: <input type='checkbox' name='const' "; if (gSettings.constTemps) html += "checked"; html += "><br><br>";
    html += "<h3>Update Intervals (seconds)</h3>";
    html += "Moisture: <input name='mint' value='"; html += gSettings.moistureInterval; html += "'><br>";
    html += "Humidity: <input name='hint' value='"; html += gSettings.humidityInterval; html += "'><br>";
    html += "Temperature: <input name='tint' value='"; html += gSettings.tempInterval; html += "'><br>";
    html += "<button type='submit'>Save & Reboot</button>";
    html += "</form></body></html>";
    req->send(200, "text/html", html);
}

void handleStatusPage(AsyncWebServerRequest *req) {
  char ipAddress[16];
  strlcpy(ipAddress, WiFi.localIP().toString().c_str(), sizeof(ipAddress));
  bool mqttConnected = client.connected();
  int moistureValue = nMoistureVal;
  float humidityValue = fHumidity;
  int probeCount = numberOfDevices;
  if (probeCount < 0) probeCount = 0;
  if (probeCount > 10) probeCount = 10;
  float probeTemps[10];
  float probeMins[10];
  float probeMaxes[10];
  for (int i = 0; i < probeCount; i++) {
    probeTemps[i] = fDegreesC[i];
    probeMins[i] = MinTemp[i];
    probeMaxes[i] = MaxTemp[i];
  }

  AsyncResponseStream *response = req->beginResponseStream("text/html; charset=utf-8");
  response->print(F("<html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"));
  response->print(F("<meta http-equiv='refresh' content='10'>"));
  response->print(F("<title>MoistSen Status</title>"));
  response->print(F("<style>"));
  response->print(F("body{font-family:Arial,sans-serif;margin:20px;background:#f4f7f1;color:#1f2a1f;}"));
  response->print(F("h1{margin-bottom:8px;}h2{margin:20px 0 8px;}"));
  response->print(F(".card{background:#fff;border:1px solid #d8e2d0;border-radius:10px;padding:14px 16px;margin-bottom:12px;box-shadow:0 1px 3px rgba(0,0,0,0.08);}"));
  response->print(F(".reading{font-size:1.2rem;font-weight:bold;}.muted{color:#5f6b5f;}"));
  response->print(F("table{width:100%;border-collapse:collapse;}th,td{text-align:left;padding:8px;border-bottom:1px solid #e5ece0;}"));
  response->print(F("a{color:#2f6b2f;text-decoration:none;}a+a{margin-left:12px;}"));
  response->print(F("</style></head><body>"));
  response->print(F("<h1>MoistSen Status</h1>"));
  response->print(F("<p class='muted'>Refreshes every 10 seconds.</p>"));

  response->print(F("<div class='card'><h2>Device</h2>"));
  response->print(F("<p><strong>Bot:</strong> "));
  printHtmlEscaped(*response, BOTNAME);
  response->print(F("</p>"));
  response->print(F("<p><strong>Version:</strong> "));
  response->print(FW_VERSION);
  response->print(F("</p>"));
  response->print(F("<p><strong>Wi-Fi SSID:</strong> "));
  if (strlen(gSettings.ssid)) {
    printHtmlEscaped(*response, gSettings.ssid);
  } else {
    response->print(F("(not configured)"));
  }
  response->print(F("</p>"));
  response->print(F("<p><strong>MQTT Client:</strong> "));
  printHtmlEscaped(*response, mqttTopicClientName());
  response->print(F("</p>"));
  response->print(F("<p><strong>IP Address:</strong> "));
  response->print(ipAddress);
  response->print(F("</p>"));
  response->print(F("<p><strong>MQTT:</strong> "));
  response->print(mqttConnected ? "Connected" : "Disconnected");
  response->print(F("</p>"));
  response->print(F("<p><a href='/config'>Configuration</a><a href='/update'>OTA Update</a></p>"));
  response->print(F("</div>"));

  response->print(F("<div class='card'><h2>Moisture</h2><div class='reading'>"));
  response->print(moistureValue);
  response->print(F("</div></div>"));

  response->print(F("<div class='card'><h2>Humidity</h2><div class='reading'>"));
  if (isnan(humidityValue)) {
    response->print(F("Waiting for reading"));
  } else {
    response->printf("%.1f", humidityValue);
    response->print(F("%"));
  }
  response->print(F("</div></div>"));

  response->print(F("<div class='card'><h2>Temperature Probes</h2>"));
  if (probeCount <= 0) {
    response->print(F("<p class='muted'>No Dallas temperature probes detected.</p>"));
  } else {
    response->print(F("<table><tr><th>Probe</th><th>Temperature</th><th>Range</th></tr>"));
    for (int i = 0; i < probeCount; i++) {
      response->print(F("<tr><td>"));
      response->print(i);
      response->print(F("</td><td>"));
      if (isnan(probeTemps[i])) {
        response->print(F("<span class='muted'>Waiting for reading</span>"));
      } else {
        response->printf("%.1f C", probeTemps[i]);
      }
      response->print(F("</td><td>"));
      response->printf("%.0f to %.0f C</td></tr>", probeMins[i], probeMaxes[i]);
    }
    response->print(F("</table>"));
  }
  response->print(F("</div>"));

  response->print(F("</body></html>"));
  req->send(response);
}

void handleSaveSettings(AsyncWebServerRequest *req) {
  auto getValue = [&](const char* key, String& out) -> bool {
    if (req->hasParam(key, true)) {
      out = req->getParam(key, true)->value();
      return true;
    }
    if (req->hasParam(key)) {
      out = req->getParam(key)->value();
      return true;
    }
    return false;
  };
  auto setIf = [&](const char* key, char* dest, size_t n){
    String v;
    if (getValue(key, v)) {
      strlcpy(dest, v.c_str(), n);
    }
  };

  setIf("ssid",   gSettings.ssid,    sizeof(gSettings.ssid));
  setIf("pass",   gSettings.pass,    sizeof(gSettings.pass));
  setIf("btoken", gSettings.botToken,sizeof(gSettings.botToken));
  setIf("chatid", gSettings.chatId,  sizeof(gSettings.chatId));
  setIf("bname",  gSettings.botname, sizeof(gSettings.botname));
  setIf("mqhost", gSettings.mqttServer, sizeof(gSettings.mqttServer));
  setIf("mquser", gSettings.mqttUser,   sizeof(gSettings.mqttUser));
  setIf("mqpass", gSettings.mqttPass,   sizeof(gSettings.mqttPass));
  setIf("mqcli",  gSettings.mqttClientName, sizeof(gSettings.mqttClientName));

  String v;
  if (getValue("tmin", v)) gSettings.minTemp0 = (int8_t) v.toInt();
  if (getValue("tmax", v)) gSettings.maxTemp0 = (int8_t) v.toInt();
  gSettings.constTemps = req->hasParam("const", true) || req->hasParam("const");
  if (getValue("mint", v)) gSettings.moistureInterval = v.toInt();
  if (getValue("hint", v)) gSettings.humidityInterval = v.toInt();
  if (getValue("tint", v)) gSettings.tempInterval = v.toInt();

  saveSettings();
  req->send(200, "text/plain", "Saved! Rebooting...");
  delay(1000);
  ESP.restart();
}


void startAPConfig() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IP = WiFi.softAPIP();
  Serial.print("AP IP: "); Serial.println(IP);

  server.on("/", HTTP_GET, handleConfigPage);
  server.on("/config", HTTP_GET, handleConfigPage);
  server.on("/save", HTTP_POST, handleSaveSettings);
  ElegantOTA.begin(&server);
  server.begin();
}

// ---------------- Setup ----------------
void setup() {
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);
  Serial.begin(115200);
  Serial.println("Booting...");
  loadSettings();
  buildBotName();
  applyBaseThresholds();

  bool wifiOK = connectToWiFiSTA();
  if (!wifiOK) {
    Serial.println("Starting Captive Portal (AP mode)...");
    startAPConfig();
    return;
  }

  client.setCallback(mqttCallback);
  espClient.setTimeout(1000);
  secured_client.setTimeout(1000);
  if (strlen(gSettings.mqttServer) == 0) {
    strlcpy(gSettings.mqttServer, "192.168.1.18", sizeof(gSettings.mqttServer));
  }
  client.setServer(gSettings.mqttServer, 1883);

  server.on("/config", HTTP_GET, handleConfigPage);
  server.on("/save", HTTP_POST, handleSaveSettings);

  server.on("/", HTTP_GET, handleStatusPage);
  ElegantOTA.begin(&server);
  server.begin();

  sensors.begin();
  dht.begin();

  numberOfDevices = sensors.getDeviceCount();
  if (numberOfDevices > 10) numberOfDevices = 10;

  Serial.print("Found "); Serial.print(numberOfDevices); Serial.println(" Dallas device(s)");
  for (int i = 0; i < numberOfDevices; i++) {
    if (sensors.getAddress(tempDeviceAddress[i], i)) {
      Serial.print("Device "); Serial.print(i); Serial.print(" address: ");
      printAddress(tempDeviceAddress[i]);
      Serial.println();
    } else {
      Serial.print("Device "); Serial.print(i); Serial.println(" address not found");
    }
  }

  createTelegramBotIfReady();
  if (MsgBot && strlen(gSettings.chatId)) {
    char startedMsg[64];
    snprintf(startedMsg, sizeof(startedMsg), "%sstarted", BOTNAME);
    MsgBot->sendMessage(gSettings.chatId, startedMsg);
  }
}

// ---------------- Periodic helpers ----------------
void maybeSendPeriodicTemps() {
  now = time(nullptr);
  if (!gSettings.constTemps) return;
  if ((uint32_t)(now - lastWriteTime) > MinWriteTime) {
    SingleTempSend = true;
  }
}

// ---------------- Main Loop ----------------
void loop() {
  if (WiFi.getMode() == WIFI_AP) {
    // Captive portal mode: just service web + OTA
    ElegantOTA.loop();
    delay(20);
    return;
  }

  ensureMqtt();
  client.loop();
  ElegantOTA.loop();

  // --- NEW TIMERS ---
  static unsigned long lastMoisture = 0;
  static unsigned long lastHumidity = 0;
  static unsigned long lastTemp = 0;
  static unsigned long lastTelegramPoll = 0;
  static unsigned long lastBlink = 0;

  unsigned long now = millis();

  char topic[96];
  char payload[32];

  // --- MOISTURE UPDATE ---
  if (now - lastMoisture >= (unsigned long)gSettings.moistureInterval * 1000UL) {
    lastMoisture = now;

    nMoistureVal = analogRead(AOUT_PIN);

    if (client.connected()) {
      buildMqttTopic(topic, sizeof(topic), "soil", "moisture");
      snprintf(payload, sizeof(payload), "%d", nMoistureVal);
      client.publish(topic, payload);
    }
  }

  // --- HUMIDITY UPDATE ---
  if (now - lastHumidity >= (unsigned long)gSettings.humidityInterval * 1000UL) {
    lastHumidity = now;

    fHumidity = dht.readHumidity();

    if (!isnan(fHumidity) && client.connected()) {
      buildMqttTopic(topic, sizeof(topic), "env", "humidity");
      dtostrf(fHumidity, 0, 1, payload);
      client.publish(topic, payload);
    }
  }

  // --- TEMPERATURE UPDATE ---
  if (now - lastTemp >= (unsigned long)gSettings.tempInterval * 1000UL) {
    lastTemp = now;

    sensors.requestTemperatures();

    for (int i = 0; i < numberOfDevices && i < 10; i++) {
      float tC = ReadSensors(i);
      if (isnan(tC)) continue;

      fDegreesC[i] = tC;
      uint32_t secNow = (uint32_t)time(nullptr);

      // Threshold alerts with cooldown
      if (MsgBot && strlen(gSettings.chatId) &&
          (tC > MaxTemp[i] || tC < MinTemp[i]) &&
          (secNow - lastAlertSec[i] >= ALERT_COOLDOWN)) {

        lastAlertSec[i] = secNow;
        MsgBot->sendMessage(
          gSettings.chatId,
          String(BOTNAME) + "Temperature WARNING! Probe " + i + " = " + String(tC, 1) + "°C"
        );
      }

      // Manual single-send
      if (MsgBot && strlen(gSettings.chatId) && SingleTempSend) {
        MsgBot->sendMessage(
          gSettings.chatId,
          String(BOTNAME) + "TempSensor " + String(i) + " = " + String(tC, 1) + "°C"
        );
      }

      // MQTT temperature publish
      if (client.connected()) {
        buildMqttTopic(topic, sizeof(topic), "env", "temp", i);
        dtostrf(tC, 0, 2, payload);
        client.publish(topic, payload);
      }

      if (m_bOutputSerial) {
        PrintTemperature(i, tC);
      }
    }

    if (SingleTempSend) {
      lastWriteTime = time(nullptr);
      SingleTempSend = false;
    }
  }

  // --- TELEGRAM POLLING (every 5 seconds) ---
  if (MsgBot && (now - lastTelegramPoll) > 5000) {
    yield();
    lastTelegramPoll = now;
    int numNew = MsgBot->getUpdates(MsgBot->last_message_received + 1);
    for (int i = 0; i < numNew; i++) {
      handleCommand(MsgBot->messages[i].text);
    }
    yield();
  }

  // --- LED BLINK (every 2 seconds) ---
  if (now - lastBlink > 2000) {
    lastBlink = now;
    digitalWrite(ledPin, HIGH);
    delay(10);
    digitalWrite(ledPin, LOW);
  }

  maybeSendPeriodicTemps();
}

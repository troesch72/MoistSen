🌱 MoistSen — ESP8266 Moisture & Temperature Sensor
ESP8266‑based plant monitoring with MQTT, Telegram alerts, OTA updates, and a built‑in configuration portal.

MoistSen is a compact IoT sensor node designed to monitor soil moisture, ambient humidity, and multiple DS18B20 temperature probes. It supports MQTT publishing, Telegram notifications, and over‑the‑air firmware updates — all configurable through a web interface.

✨ Features
Soil moisture sensing (analog)

Ambient humidity via DHT11/DHT22

Up to 10 DS18B20 temperature probes

MQTT publishing (configurable intervals)

Telegram alerts for temperature thresholds

Built‑in configuration portal

Wi‑Fi setup

MQTT settings

Telegram bot token & chat ID

Temperature thresholds

Update intervals (moisture, humidity, temperature)

Captive portal fallback when Wi‑Fi fails

ElegantOTA for wireless firmware updates

EEPROM‑backed settings (no secrets in code)

🛠 Hardware Requirements
ESP8266 (NodeMCU or Wemos D1 Mini recommended)

Soil moisture sensor (analog output)

DHT11 or DHT22 humidity/temperature sensor

DS18B20 temperature probe(s)

4.7k pull‑up resistor for DS18B20 data line

USB power supply

Default Pin Assignments
Function	GPIO	NodeMCU Label
DS18B20 OneWire	14	D5
DHT Sensor	5	D1
Moisture Sensor	A0	A0
Status LED	2	D4


🌐 Configuration Portal
When the device boots:

If Wi‑Fi connects → visit:
http://\<device‑ip\>/config

If Wi‑Fi fails → device starts an AP:
SSID: MoistSen‑Setup
IP: 192.168.4.1
The same config page appears.

Configurable settings include:
Wi‑Fi SSID & password

MQTT server, username, password, client name

Telegram bot token & chat ID

Temperature thresholds

Update intervals (seconds)

Device name suffix (BOTNAME)

All settings are saved to EEPROM.

📡 MQTT Topics
Base topic:

Code
houseplant/<BOTNAME>/
Published topics:

Code
houseplant/<BOTNAME>/moisture
houseplant/<BOTNAME>/humidity
houseplant/<BOTNAME>/temperature/<probeIndex>
houseplant/<BOTNAME>/status
Intervals are user‑configurable.

🔔 Telegram Alerts
The device sends Telegram messages when:

A temperature probe exceeds min/max thresholds

You manually request a reading

You use Telegram commands (e.g., /temp, /moisture, /all)

Requires:

Telegram bot token

Chat ID

Both are entered via the config page.

🔄 OTA Updates
MoistSen includes ElegantOTA.
Visit:

Code
http://<device-ip>/update
Upload a new firmware .bin file — no USB cable required.

📦 Building & Flashing
Install Arduino IDE or PlatformIO

Install ESP8266 board support

Install required libraries:

ESPAsyncWebServer

AsyncTCP (ESP8266 version)

DallasTemperature

OneWire

ElegantOTA

UniversalTelegramBot

Open MoistSen.ino

Flash to your ESP8266

🔐 Security Notes
This repository contains no credentials.
All secrets (Wi‑Fi, MQTT, Telegram) are entered at runtime via the config page and stored in EEPROM.

📄 License
MIT License — free to use, modify, and share.

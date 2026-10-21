/**
 * This is LoRa Receiver / Gateway Node
 *
 * Function: Receive LoRa Message and forward to MQTT Server
 *
 * ESP32C6 Dev Module
 * - SX1262
 * - OLED SSD1306
 *
 * Features
 * - RadioLib
 * - Mbedtls base64 / aes-cbc
 * - AsyncWebServer
 * - Sendet periodisch heartbeat to mqtt
 *
 * Support to receive LoRa packets from sender using 
 * - 'radiolib.h' for ESP32 / Arduino
 * - 'SX127x' Micro-Python
 *
 * MQTT Message
 *       lora/node/a1/events : {
 *        "uptime": 8108,
 *        "lora_rssi":"-56.00",
 *        "lora_snr":"10.50",
  *       "msg_num": 10
 *        "data":{"node":"0xA1","msg_num":76,"temperature":21.4,"humidity":31,"sensor_value":0,"sensor_state":"false","vbattery":4.453509,"wakeup_reason":2}
 *       }
 *
**/


/**

IDE: Werkzeuge => Core Debug Level = Info / Verbose

ESP_LOGD   ESP-IF 
log_d      Arduion Wrapper

**/

#define CONFIG_LOG_DEFAULT_LEVEL ESP_LOG_INFO
//#define CONFIG_LOG_DEFAULT_LEVEL ESP_LOG_DEBUG


// Sensitive configs
#include "secrets.h"   
#include "config.h"
#include "config-mqtt.h"

#include "esp_log.h"

#include "helpers.h"
#include "cryptodec.h"   // AES

// Libraries for Communications
#include <Wire.h>
#include <SPI.h>

// watchdog
#include <esp_task_wdt.h>

#include <rom/rtc.h>
#include "reset_reason.h"

// Libraries for OLED Display
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_SSD1351.h>

// Webserver
// https://github.com/ESP32Async/AsyncTCP
// https://github.com/ESP32Async/ESPAsyncWebServer
#include <AsyncTCP.h>
#include "ESPAsyncWebServer.h"


// Radio, https://github.com/jgromes/RadioLib/tree/master
#include <RadioLib.h>

#include <WiFi.h>
//int wifi_attempt_to_connect = 0;

#include <ArduinoJson.h>
char jsonSerial[500];  // length of JSON
JsonDocument doc;      // to store input
JsonDocument json_val; // contains JSON from Node

// https://registry.platformio.org/libraries/heman/AsyncMqttClient-esphome
#include <AsyncMqttClient.h>
// Create objects to handle MQTT client
AsyncMqttClient mqttClient;
TimerHandle_t mqttReconnectTimer;
unsigned long previousMillis = 0;    // Stores last time was published

// mqtt
unsigned long mqttAcknowledgedMsgCount = 0;
unsigned long mqttPayloadMsgCount = 1;
String mqttLastPacketId = "";

// Initialize variables to get and save LoRa data
unsigned long loraPacketRecv = 0;   // counter number of messages
// store data from lora node 
String lastReceivedLoraNode = "";
String lastReceivedLoraRSSI = "";
String lora_data_str = "";

// Create AsyncWebServer object on port 80
AsyncWebServer server(80);

// debug   
const uint8_t debugPin = 23; 
bool debugMode = LOW;

// OLED line 1..6, writePixel (x, y, color)
int displayRow1 = 0;
int displayRow2 = 11;
int displayRow3 = 21;
int displayRow4 = 31;
int displayRow5 = 41;
int displayRow6 = 51;
int displayRow7 = 56;

// Buffer to write message to serial port
char text[500] = {0};

WiFiClient espClient;


#include "mbedtls/base64.h"
//#define MBEDTLS_CIPHER_MODE_WITH_PADDING 
//#define MBEDTLS_CIPHER_PADDING_PKCS7  
#include "mbedtls/aes.h"
//#define BUFFER_LIMIT 260
char b64dectext[2*BUFFER_LIMIT] = {0}; // THIS IS BUFFER FOR BASE64 ENCRYPTED DATA


// ESPDateTime: https://blog.mcxiaoke.com/ESPDateTime/index.html
#include <DateTime.h>

// Radio Module SX1262 / LoRa
SX1262 radio = new Module(SPI_RADIO_SS, SPI_RADIO_DIO1, SPI_RADIO_RST, SPI_RADIO_BUSY);
// flag to indicate that a packet was received, volatile bool receivedFlag = false;
bool receivedFlag = false;
// this function is called when a complete packet is received by the module
// IMPORTANT: this function MUST be 'void' type  and MUST NOT have any arguments!
void ICACHE_RAM_ATTR setFlag(void) {
  // we got a packet, set the flag
  receivedFlag = true;
}



// The ESP32-C6 pin connected to the built-in RGB LED
#include "Adafruit_NeoPixel.h"
#define RGBLED 8
#define AnzahlLED 1
// RGB -> Name der RGB-LED
Adafruit_NeoPixel RGB(AnzahlLED, RGBLED, NEO_GRB + NEO_KHZ800);

// Variables to track time and states
int ledState = LOW; 
int starState = LOW; 
int previousMillisLED = 0;
int previousMillisSTAR = 0;


// Define OLED instance
#define OLED_RESET -1
#define SSD1306_I2C_ADDRESS 0x3c
Adafruit_SSD1306 oled1(SCREEN_1_WIDTH, SCREEN_1_HEIGHT, &Wire, OLED_RESET); // Instanziierung
#include "oled.h"



void showDisplay_Version() {
  sprintf(text, "Version %s", String(VERSION));
  oled1_writeMsg(0,displayRow1, text);
  oled1_writeMsg(0,displayRow2, "LoRa Gateway");
  delay(2 * mS_TO_S_FACTOR); 
}


void setup() {
  String TAG = "setup";
  Serial.begin(BAUD);

  Serial.println("CPU0 reset reason: ");
  print_reset_reason(rtc_get_reset_reason(0));
  
  Serial.println("CPU1 reset reason: ");
  print_reset_reason(rtc_get_reset_reason(1));
  
  // ESP Logging library
  pinMode(debugPin, INPUT_PULLDOWN);
  if( digitalRead(debugPin) == LOW) {
    esp_log_level_set("*", ESP_LOG_NONE);
  } else {
    esp_log_level_set("*", ESP_LOG_DEBUG);
  }

  esp_log_level_set("*", ESP_LOG_DEBUG);
  esp_log_level_set("wifi", ESP_LOG_DEBUG);
  esp_log_level_set("AsyncMqttClient", ESP_LOG_WARN);
  //esp_log_level_set("asyncmqttclient", ESP_LOG_WARN);

  ESP_LOGI(TAG, "Startup..");
  ESP_LOGI(TAG, "Free memory: %d bytes", esp_get_free_heap_size());
  ESP_LOGI(TAG, "IDF version: %s", esp_get_idf_version());
  ESP_LOGD(TAG, "Stack was set to %d bytes", getArduinoLoopTaskStackSize());
  ESP_LOGD(TAG, "Setup running on core %s", String(xPortGetCoreID()));
  ESP_LOGI(TAG, "LoRa Gateway - Version %s", String(VERSION));
  
  // Set the I2C pins before begin
  Wire.setPins(I2C_SDA, I2C_SCL); 
  Wire.begin(); // join i2c bus (address optional for master)

  //SPI default pins for Board ESP32-C6-N8
  SPI.begin(SCK, MISO, MOSI, SS);

  initOLED1();
  //initOLED2();  // vertraget sich so nicht mit SX1262

  initRadioSX();
  
  // nicht getested
  mqttReconnectTimer = xTimerCreate("mqttTimer", pdMS_TO_TICKS(2000), pdFALSE, (void*)0, reinterpret_cast<TimerCallbackFunction_t>(connectToMqtt));
  //wifiReconnectTimer = xTimerCreate("wifiTimer", pdMS_TO_TICKS(2000), pdFALSE, (void*)0, reinterpret_cast<TimerCallbackFunction_t>(connectToWifi));

  // classic WiFi
  initWiFi();
  sprintf(text, "wifi done ... "); oled1_writeMsg(2, displayRow6, text);

  connectToMqtt();

  webserver();
  sprintf(text, "web done "); oled1_writeMsg(2, displayRow6, text);
 
  // setBrightness(0..255)
  RGB.setBrightness(20);
  // NeoPixel Bibliothek initialisieren
  RGB.begin();

  // Watchdog
  ESP_LOGD(TAG, "Configuring WDT..., Watchdog Timeout (in seconds) set to : %s", String(WDT_TIMEOUT/mS_TO_S_FACTOR));
  //If the timer isn't reset after 5s the MCU will reboot.
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT,
    .trigger_panic = true,
  };
  esp_task_wdt_init(&wdt_config);
  
  //Add task handle of the task you want the watchdog timer attached to.
  //If NULL is passed the current thread/task/context will be referenced.
  esp_task_wdt_add(NULL); 

  // clear display
  sprintf(text, "            "); oled1_writeMsg(0,displayRow3, text);
  sprintf(text, "finished  "); oled1_writeMsg(2, displayRow6, text);
  delay(1000);
  update_display();  
  ESP_LOGI(TAG, "Setup finished");


}


// initialize OLED SSD1306 with the I2C addr 0x3D (for the 128x64)
// bool:reset set to TRUE or FALSE depending on you display
void initOLED1() {
  String TAG = "oled";
  ESP_LOGI(TAG, "Initializing SSD1306...");
  if (!oled1.begin(SSD1306_SWITCHCAPVCC, SSD1306_I2C_ADDRESS, true)) { 
    ESP_LOGE(TAG, " * allocation failed");
    for (;;)
      ; // Don't proceed, loop forever
  }
  // Clear the buffer.
  oled1.display();
  delay(20); //omit delay to hide adafruit slashscreen, sorry!
  oled1.clearDisplay();
  oled1.display();
  oled1_testdrawline();
  sprintf(text, "OLED  OK");
  oled1_writeMsg(0,displayRow3, text);
  showDisplay_Version();
  sprintf(text, "oled done ... "); oled1_writeMsg(2, displayRow6, text); 
}


// Initialize LoRa Module SX1262
void initRadioSX() {
  String TAG = "radio";
  ESP_LOGI(TAG, "Initializing SX1262...");
  int state = radio.begin();
  if (state == RADIOLIB_ERR_NONE) {
    ESP_LOGI(TAG, " OK");
  } else {
    ESP_LOGE(TAG, " failed, code %s", String(state));
    while (true) { delay(10); }
  }
  // set carrier frequency to MHz
  if (radio.setFrequency(RADIO_BAND) == RADIOLIB_ERR_INVALID_FREQUENCY) {
    ESP_LOGE(TAG, "Selected frequency is invalid for this module!");
    while (true) { delay(10); }
  }
  // set spreading factor
  if (radio.setSpreadingFactor(radioSpreadingFactor) == RADIOLIB_ERR_INVALID_SPREADING_FACTOR) {
    ESP_LOGE(TAG, "Selected spreading factor is invalid for this module!");
    while (true) { delay(10); }
  }
  // set LoRa sync word
  if (radio.setSyncWord(0x14) != RADIOLIB_ERR_NONE) {
    ESP_LOGE(TAG, "Unable to set sync word!");
    while (true) { delay(10); }
  }
  // set the function that will be called, when new packet is received
  radio.setPacketReceivedAction(setFlag);
  // start listening for LoRa packets
  ESP_LOGI(TAG, "Starting to listen ... ");
  state = radio.startReceive();
  if (state == RADIOLIB_ERR_NONE) {
    ESP_LOGI(TAG, " OK");
  } else {
    ESP_LOGE(TAG, " failed, code %s", String(state));
    while (true) { delay(10); }
  }
  sprintf(text, "lora done ..."); oled1_writeMsg(2, displayRow6, text);
}


// OLD
unsigned long wifi_previousMillis = 0;
void initWiFi() {
  String TAG = "wifi";
  WiFi.mode(WIFI_STA);
  WiFi.begin(SECRET_WIFI_SSID, SECRET_WIFI_PASSWORD);
  Serial.print("Connecting ..");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print('.');
    delay(1000);
  }
  Serial.println(WiFi.localIP());
}
// END OLD

void WiFiStationConnected(WiFiEvent_t event, WiFiEventInfo_t info){
  ESP_LOGI("wifi", "connected to AP successfully!");
  showDisplay_WifiIp();
}

void WiFiGotIP(WiFiEvent_t event, WiFiEventInfo_t info){
  ESP_LOGI("wifi", "connected, RSSI: %s, IP address: %s", String(WiFi.RSSI()), String(WiFi.localIP().toString()));
}

void WiFiStationDisconnected(WiFiEvent_t event, WiFiEventInfo_t info){
  ESP_LOGI("wifi", "disconnected from access point");
  //log_e("WiFi lost connection. Reason: %s");
  Serial.println(info.wifi_sta_disconnected.reason);
  ESP_LOGI("wifi", "Trying to Reconnect");
  WiFi.begin(SECRET_WIFI_SSID, SECRET_WIFI_PASSWORD);
}


// print ip to display
void showDisplay_WifiIp() {
  oled1.setCursor(0,10);
  oled1.print("IP: ");
  oled1.setCursor(20,10);
  oled1.print(WiFi.localIP());
  oled1.display();
}


uint32_t notConnectedCounter = 0;
void WiFiEvent(WiFiEvent_t event) {
  log_d("event: %s", String(event));
  Serial.println(event);
}


// MQTT
void connectToMqtt() {
  String TAG = "mqtt";
  mqttClient.onConnect(onMqttConnect);
  mqttClient.onDisconnect(onMqttDisconnect);
  mqttClient.onPublish(onMqttPublish);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCredentials(SECRET_MQTT_USERNAME, SECRET_MQTT_PASSWORD);
 
  ESP_LOGI(TAG, "Connecting to %s:%s", String(MQTT_BROKER), String(MQTT_PORT));
  mqttClient.connect();
  // loop until we are connected
  while (!mqttClient.connected() ) {
    Serial.println(mqttClient.connected());
    delay(1 * mS_TO_S_FACTOR); 
  }
  // send online message to MQTT
  uint16_t packetIdPub = mqttClient.publish(MQTT_PUB_GW_ONLINE, 1, true, String("new").c_str());

  String reset_reason_message(verbose_print_reset_reason(rtc_get_reset_reason(1)));
  String message = "new (" +reset_reason_message+ ")";
  packetIdPub = mqttClient.publish(MQTT_PUB_GW_ONLINE, 1, true, String(message).c_str());

  log_i("Publishing to topic: %s, packetid: %s", String(MQTT_PUB_GW_ONLINE).c_str(), String(packetIdPub));

  sprintf(text, "mqtt done ... "); oled1_writeMsg(2, displayRow6, text);
  esp_task_wdt_reset();
  delay(1);  //VERY VERY IMPORTANT for Watchdog Reset to apply. At least 1 ms
  ESP_LOGI(TAG, " MQTT connected");
}

void onMqttConnect(bool sessionPresent) {
  log_i("Connected, Session present: %s", String(sessionPresent));
}

void onMqttDisconnect(AsyncMqttClientDisconnectReason reason) {
  log_e("Disconnected from MQTT!");
  if (WiFi.isConnected()) {
    xTimerStart(mqttReconnectTimer, 0);
  }
}


void onMqttPublish(uint16_t packetId) {
  log_i("Received acknowledged for packetId %s", String(packetId));
  mqttAcknowledgedMsgCount = (packetId);
}
// END mqtt


// WEBSERVER
void webserver() {  
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/plain", "OK");
  });

  server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/plain", "OK");
  });

  // Health Endpoint
  server.on("/health", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", "OK");
  });

  server.on("/info", HTTP_GET, [](AsyncWebServerRequest *request) {
    JsonDocument data;
    //long ts = DateTime.now();
    //String formattedDate = DateTime.toISOString().c_str();
    //data["ts"] = ts;
    //data["DateTime"] = formattedDate;
    data["Uptime seconds"] = esp_timer_get_time() / uS_TO_S_FACTOR;
    data["name"] = NAME;
    data["firmware_rev"] = VERSION;
    data["wifi_rssi"] = String(WiFi.RSSI());
    JsonDocument doc_lora;
    doc_lora["Packets received"] = loraPacketRecv;
    doc_lora["Node last seen"] = lastReceivedLoraNode;
    doc_lora["RSSI last seen"] = lastReceivedLoraRSSI;
    data["lora"] = doc_lora;
    // nested
    JsonDocument doc_mqtt; 
    doc_mqtt["Server"] = MQTT_BROKER;
    doc_mqtt["Status"] = "online";
    doc_mqtt["Payload packets send"] = mqttPayloadMsgCount;    
    doc_mqtt["Total packets acknowledged"] = mqttAcknowledgedMsgCount;
    doc_mqtt["Last packet id"] = mqttLastPacketId;
    data["mqtt"] = doc_mqtt;
    String response;
    serializeJson(data, response);
    request->send(200, "application/json", response);
  });
  server.onNotFound(notFound);
  server.begin();
}

void notFound(AsyncWebServerRequest *request) {
    request->send(404, "text/plain", "Not found");
}
// END webserver


// update dispay
void update_display() {
  oled1_writeMsg(0,displayRow1, "RUNNING...    ");
  sprintf(text, "WiFi rssi: %s        ", String(WiFi.RSSI()));
  oled1_writeMsg(0,displayRow3, text);
  sprintf(text, "MQTT tx: %s        ", String(mqttAcknowledgedMsgCount));
  oled1_writeMsg(0,displayRow4, text);
  sprintf(text, "Lora last seen: %s        ", String(lastReceivedLoraNode));
  oled1_writeMsg(0,displayRow5, text);
  sprintf(text, "LoRa rx: %s        ", String(loraPacketRecv));
  oled1_writeMsg(0,displayRow6, text);    
}


void processLoRaData() {
  json_val = {};

  // plain envelope 'data'
  JsonDocument doc;   
  if(lora_data_str.indexOf("data") > 0) {
      log_d("Plain data received, Plaintext length: %s", String(lora_data_str.length()));
      log_d("Plaintext: %s", String(lora_data_str));
      //JsonDocument doc; 
      deserializeJson(doc, lora_data_str);
      json_val = doc["data"];
  }
  // Error message
  else if(lora_data_str.indexOf("ERROR") > 0) {
      log_d("ERROR message received, Message length: %s", String(lora_data_str.length()));
      log_d("Message: %s", String(lora_data_str));
      //JsonDocument doc; 
      deserializeJson(doc, lora_data_str);
      // put in envelope data
      json_val = doc["data"];
    } 

  // message is mbedtls encrypted
  else {
    log_d("Encrypted data received, Ciphertext length: %s", String(lora_data_str.length()));
//#if defined(CRYPTO_DEBUG)
//    log_d("BASE64 encoded: %s", String(lora_data_str).c_str());
//#endif
    // mbedtls, decode base64 and decrypt aes-cbc
    String plaintext = aes_decrypt((const char *)lora_data_str.c_str(), (uint8_t *)aes_key, aes_iv);

    if( digitalRead(debugPin) == HIGH) {
      log_i("Plaintext: %s", plaintext.c_str());
    }

    JsonDocument doc2;
    DeserializationError error = deserializeJson(doc2, plaintext);
    if (error) {
      Serial.print("*deserializeJson() returned ");
      Serial.println(error.c_str());
      return;
    }
    json_val = doc2;

#if defined(DEBUG)
    pp_json(json_val);
#endif    
  }

}




void processForSending() {
  if(!json_val.isNull()) {
    // add gateway data
    //doc["ts"] = DateTime.now();
    //doc["ts_string"] = String(DateTime.toISOString().c_str());
    doc["uptime"] =  esp_timer_get_time() / uS_TO_S_FACTOR;
    doc["lora_rssi"] = String(radio.getRSSI());
    doc["lora_snr"] = String(radio.getSNR());
    doc["msg_num"] = mqttPayloadMsgCount;
    // add data from LoRa
    doc["data"] = json_val;
    serializeJson(doc, jsonSerial);

    // extract sender node from data
    String loraRecvFrom = json_val["node"];
    log_d(" ***from %s", String(loraRecvFrom));
    // get length to remove header
    int x = loraRecvFrom.length();
    String str = loraRecvFrom.substring(2,4);
    str.toLowerCase();
    loraRecvFrom = str;
   
    loraRecvFrom = "/" + loraRecvFrom;
    String topic = MQTT_PUB_PREFIX + loraRecvFrom + MQTT_PUB_DATA;
    uint16_t packetIdPub = mqttClient.publish(String(topic).c_str(), 1, true, jsonSerial);
    log_i("Publishing to topic: %s, PacketId: %s, Message: %s", String(topic).c_str(), String(packetIdPub), String(jsonSerial).c_str()); 
    
    // values used by Web
    mqttPayloadMsgCount++;
    mqttLastPacketId = String(packetIdPub).c_str();

    // values used in display
    lastReceivedLoraRSSI = String(radio.getRSSI());
    lastReceivedLoraNode = loraRecvFrom;

  }
  else {
    log_e("Message seems corrupt");
  }

}


// main
void loop() {
  String TAG = "main";
  // classsic, check Wifi
  unsigned long wifi_currentMillis = esp_timer_get_time() / 1000;
  // if WiFi is down, try reconnecting every CHECK_WIFI_TIME seconds
  if ((WiFi.status() != WL_CONNECTED) && (wifi_currentMillis - wifi_previousMillis >=wifi_interval)) {
    Serial.print( esp_timer_get_time() / 1000);
    ESP_LOGW(TAG, "Reconnecting to WiFi...");
    WiFi.disconnect();
    WiFi.reconnect();
    wifi_previousMillis = wifi_currentMillis;
  }

  if(receivedFlag) {   // check if the flag is set
    loraPacketRecv++;
    ESP_LOGD(TAG, "received flag true, packet %s", String(loraPacketRecv));

    RGB.clear();
    RGB.show();  
    //RGB.fill(RGB.Color(0, 0, 255), 0, AnzahlLED);  // blau
    //RGB.fill(RGB.Color(255, 255, 0), 0, AnzahlLED);  // gelb
    RGB.fill(RGB.Color(100, 50, 200), 0, AnzahlLED);  // xxx
    RGB.show();
  
    sprintf(text, "*"); oled1_writeMsg(100, displayRow6, text);
    sprintf(text, "LoRa rx: %s        ", String(loraPacketRecv)); 
    oled1_writeMsg(0,displayRow6, text);

    int state = radio.readData(lora_data_str);
    
    if (state == RADIOLIB_ERR_NONE) {
      receivedFlag = false;  // reset flag
      ESP_LOGD(TAG, "RSSI:\t %s dBm", String(radio.getRSSI()));
      ESP_LOGD(TAG, "SNR:\t %s dB", String(radio.getSNR()));
      ESP_LOGD(TAG, "Packet length:\t %s byte", String(radio.getPacketLength()));
      processLoRaData();
      processForSending();
      update_display();
    }

    RGB.clear();   // RGB
    RGB.show();
    sprintf(text, " "); oled1_writeMsg(100, displayRow6, text);  // was ist damit

  }

  // control plane
  mqtt_heartbeat(mqttHeartbeatIntervalMillis);
  blinkts();

  // reset the timer.
  esp_task_wdt_reset();

}


// mqtt heartbeat, send every X number of milliseconds
void mqtt_heartbeat(int intervalMillis) {
  unsigned long currentMillis =  esp_timer_get_time() / 1000;
  if (currentMillis - previousMillis >= intervalMillis) {
    previousMillis = currentMillis;  // save the last time a new heartbeat was published
    //mqttClient.publish(MQTT_PUB_GW_ONLINE, 1, true, String("true").c_str());  // send heartbeat

    JsonDocument data;
    data["uptime"] = esp_timer_get_time() / uS_TO_S_FACTOR;
    data["online"] = "true";
    String message;
    serializeJson(data, message);
    mqttClient.publish(MQTT_PUB_GW_ONLINE, 1, true, String(message).c_str());
   
  }
}


// show on display start
void oled1_testdrawline() {
  int16_t i;
  oled1.clearDisplay(); // Clear display buffer
  for(i=0; i<oled1.width(); i+=4) {
    oled1.drawLine(0, 0, i, oled1.height()-1, WHITE);
    oled1.display(); // Update screen with each newly-drawn line
    delay(1);
  }
  for(i=0; i<oled1.height(); i+=4) {
    oled1.drawLine(0, 0, oled1.width()-1, i, WHITE);
    oled1.display();
    delay(1);
  }
  oled1.clearDisplay();
}


// blinking star on display / internal LED of/off
void blinkts() {
  unsigned long currentMillis = esp_timer_get_time() / 1000;  // Get the current elapsed time since boot
  // cHECK
  if (starState == HIGH && currentMillis - previousMillisSTAR >= onOffDuration) {
      starState = LOW;
      previousMillisSTAR = currentMillis;      // Save the moment we turned it OFF
      sprintf(text, "*   ");                   // then set it HIGH for the next loop
      oled1_writeMsg(100,displayRow1, text);    // Print "ON" at Serial console
  } else  if (starState == LOW && currentMillis - previousMillisSTAR >= onOffDuration) {    
      starState = HIGH; 
      previousMillisSTAR = currentMillis;      // Save the moment we turned it OFF 
      sprintf(text, "    ") ;                  // in case LED is HIGH make LED LOW
      oled1_writeMsg(100,displayRow1, text);    // Print "OFF" at Serial console
  }

  // Check which state the LED should be in
  if (ledState == HIGH && currentMillis - previousMillisLED >= onDuration) {
    ledState = LOW;  // Turn it OFF
    previousMillisLED = currentMillis; // Save the moment we turned it OFF
    RGB.clear();
    RGB.show();
  } 
  else if (ledState == LOW && currentMillis - previousMillisLED >= offDuration) {
    ledState = HIGH; // Turn it ON
    previousMillisLED = currentMillis; // Save the moment we turned it ON
    RGB.fill(RGB.Color(255, 0, 0), 0, AnzahlLED);       // green
    RGB.show();
  }

}

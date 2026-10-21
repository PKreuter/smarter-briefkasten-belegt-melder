#include "pgmspace.h"


/**

Chip is ESP32-C6 (QFN40) (revision v0.0)


IDE
- ESP32C6 Dev Module
- Flash Size 8MB
- Partition Scheme 8MB
- Tools > USB CDC On Boot > Disabled

     4 : GPIO   SX1262 SS
     5 : GPIO   SX1262 RST
     6 : I2C_MASTER_SDA[0]
     7 : I2C_MASTER_SCL[0]
     8 : GPIO   built-in RGB LED
    11 : GPIO   SC1262 DIO1
    16 : UART_TX[0]
    17 : UART_RX[0]
    19 : SPI_MASTER_MOSI[0]
    20 : SPI_MASTER_MISO[0]
    21 : SPI_MASTER_SCK[0]

GPIO8: Dient als Strapping-Pin (muss beim Booten High sein) und ist auf vielen DevKits mit der Onboard-RGB-LED verbunden. 
GPIO9: Ist ebenfalls ein wichtiger Boot-Modus-Pin und verfügt über einen internen Pull-up

**/

// Generic config



// Version
PROGMEM const char* VERSION = "x.001";
PROGMEM const char* NAME = "Gateway"; 

// address of this device
PROGMEM const byte localAddress = 0xBB;           

// Speed Serial Monitor
#define BAUD 115200

String TAG = "*";

/**
// Time zone string
// Example below is for US Eastern Time with automatic daylight saving
// Change this for your region
// See list of timezone strings https://github.com/nayarsystems/posix_tz_db/blob/master/zones.csv
const char* tzInfo = "EST5EDT,M3.2.0,M11.1.0";
#define TIME_SERVER "ch.pool.ntp.org"
#define TIME_ZONE "CET-1CEST,M3.5.0,M10.5.0/3"
**/

/**
// NTP servers used to get the current time from the internet
const char* ntpServer1 = "ch.pool.ntp.org";
const char* ntpServer2 = "pool.ntp.org";

// Time zone string, Change this for your region
// See list of timezone strings https://github.com/nayarsystems/posix_tz_db/blob/master/zones.csv
const char* tzInfo = "CET-1CEST,M3.5.0,M10.5.0/3"; // Europe/Zurich TZ CET-1CEST,M3.5.0,M10.5.0/3

const char* time_zone = "CET-1CEST,M3.5.0,M10.5.0/3";


// NTP server and timezone for IST (UTC+5:30)
const char* ntpServer    = "ch.pool.ntp.org";
const long  gmtOffset_sec = 19800;  // 5.5 * 3600 = 19800 seconds
const int   daylightOffset_sec = 0; // India has no DST
**/


// This sets Arduino Stack Size - comment this line to use default 8K stack size
SET_LOOP_TASK_STACK_SIZE(16 * 1024);  // 16KB

// LED, set ON and OFF intervals in milliseconds (e.g., 2000ms = 2 seconds)
const unsigned long onDuration = 50;  
const unsigned long offDuration = 9950; 

// Display * Interval
const unsigned long onOffDuration = 2000; 


// Pins used by Wire
#define I2C_SDA 6
#define I2C_SCL 7


// SPI, Default for ESP32-C6 MOSI: 19, MISO: 20, SCK: 21, SS: 18
#define MOSI 19  // SDI
#define MISO 20  // SDO, DIO                        
#define SCK  21
#define SS   10

// Pins used by OLED 128x128
#define SPI_OLED_2_SS  18  // CS
#define SPI_OLED_2_RST 1   // RST

// OLED 128x128 und SX1262 vertragen sich nicht

// Pins used by Radio SX1262 
#define SPI_RADIO_SS   4     // Chip Select
#define SPI_RADIO_DIO1 11    // IRQ
#define SPI_RADIO_RST  5
#define SPI_RADIO_BUSY 3
    

//LoRa band, 866E6 for Europe
//#define RADIO_BAND 866.6
#define RADIO_BAND 866

/*
Der Spreading Factor (SF) beschreibt dabei wieviele Chirps, also Daten Carrier pro Sekunde übertragen werden. 
Dadurch ist die Bitrate, pro Symbol abgestrahlte Energie und die Reichweite definiert. 
Dabei wurde bei LoRa die „Adaptive Data Rate“ eingeführt: 
je nach Netzwerk Konfiguration wird über den Sender der Spreading Faktor zwischen SF7 und SF12 eingestellt.
SF7 = range 2km, time on air 61ms, 5470bps
**/
#define radioSpreadingFactor 7

// OLED 128x64
#define SCREEN_1_WIDTH 128
#define SCREEN_1_HEIGHT 64

// OLED 128x128
#define SCREEN_2_WIDTH  128
#define SCREEN_2_HEIGHT 128 


// time factor
#define mS_TO_S_FACTOR 1000     // factor for milli seconds to seconds
#define uS_TO_S_FACTOR 1000000  // factor for micro seconds to seconds 


// watchdog
#define WDT_TIMEOUT 8000 // Timeout in milli seconds
#define CONFIG_FREERTOS_NUMBER_OF_CORES 1

// WiFi check connections
unsigned long wifi_interval = 30000;

// MQTT heartbeat online message
const long mqttHeartbeatIntervalMillis = 60000;  // interval for liveness




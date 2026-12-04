#include <WiFi.h>
#include <esp_task_wdt.h>
#include <WiFiUDP.h>
#define BUTTON_PIN 0//boot button

void IRAM_ATTR reset_req_TSR();
void measure_delta_time(uint32_t len);

const char *ssid = "Team007";
const char *password = "blueprint";
WiFiClient client;
// udp
WiFiUDP udp;
char udpBuf[64];

WiFiServer server(80);
volatile uint32_t count = 0;
volatile uint32_t resetRequestFlag = 0;
volatile uint32_t lastResetTime = 0;
volatile uint32_t isFirstMeasurement = 1;
esp_task_wdt_config_t watchdog = {.timeout_ms = 5000, .trigger_panic = true}; 


void setup()
{

  Serial.begin(115200);

  
  // WiFi connection procedure
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.print("ESP32 IP as soft AP: ");
  Serial.println(WiFi.softAPIP());
  
  server.begin();
  udp.begin(80);

  //watchdog timer with 5s period
  esp_task_wdt_init(&watchdog); //enable watchdog (which will restart ESP32 if it hangs)
  esp_task_wdt_add(NULL); //add current thread to WDT watch
  
  Serial.println("server started\n");

  // Built-in button, active low
  pinMode(BUTTON_PIN, INPUT);
  attachInterrupt(BUTTON_PIN, reset_req_TSR, FALLING);
  lastResetTime = millis();
}
IPAddress lastClientIP;
uint16_t lastClientPort = 0;
bool hasClientAddr = false;

void loop()
{
  //WiFiClient incoming = server.available();
  //client.setTimeout(2);
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    lastClientIP = udp.remoteIP();
    lastClientPort = udp.remotePort();
    hasClientAddr = true;
    int len = udp.read(udpBuf, sizeof(udpBuf) - 1);
    if (len > 0) {
      udpBuf[len] = '\0';
      String msg(udpBuf);
      msg.trim();
      if (msg.startsWith("C:")) {
        count = msg.substring(2).toInt();
        Serial.printf("UDP count received: %u\r\n", count);
      }
      else if (msg.indexOf("client started") >= 0) {
        count = 0;
        resetRequestFlag = 0;
        Serial.println("Client started, count reset to 0");
      }
    }
  }

  // if (incoming)
  // {
  //   client.stop();
  //   client = incoming;
  //   client.setTimeout(2);
  //   if (client.connected() && client.available())
  //   {
  //     String line = client.readStringUntil('\n');

  //     switch (line[0])
  //     {
  //       case '-':
  //         if (count > 0) count--;
  //         Serial.printf("updated count: %u\r\n", count);
  //         break;

  //       case '+':
  //         Serial.printf("updated count: %u\r\n", ++count);
  //         break;

  //       case '#':
  //         Serial.printf("updated count: %u\r\n", count = line.substring(1).toInt());
  //         break;

  //       case '\0':
  //         break;

  //       default:
  //         Serial.println(line);
  //         if (line.indexOf("client started") >= 0)
  //           resetRequestFlag = 0;
  //     }

      if (resetRequestFlag)
      {
        udp.beginPacket(lastClientIP, lastClientPort);
        udp.print("r\n");
        udp.endPacket();
        //client.print("r\n");
        Serial.println("client reset!");
        lastResetTime = millis();
        resetRequestFlag = 0;
        //client.stop();
      }
      // else
      // {
      //   client.print("\n");
      // }

    

  // Remotely reset client
  while (Serial.available() > 0)
  {
    char c = Serial.read();

    if (c == 'r' || c == 'R')
    {
      resetRequestFlag = 1;
      Serial.println("Remote reset requested");
    }
  }

  esp_task_wdt_reset();
}

//set reset flag if boot button is pressed
void IRAM_ATTR reset_req_TSR()
{
  resetRequestFlag = 1;
}

void measure_delta_time(uint32_t len)
{
  static uint32_t prevTime = 0;
  uint32_t currTime = millis();
  if(len && !isFirstMeasurement && !resetRequestFlag)
  {
    uint32_t deltaTime = currTime - prevTime;
    Serial.printf("Delta time: %u ms\r\n", (uint32_t) deltaTime);
  }
  isFirstMeasurement = 0;
  prevTime = currTime;
}

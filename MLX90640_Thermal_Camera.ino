#include "Arduino.h"
#include <Wire.h>
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include <WiFi.h>
#include <WiFiUdp.h>

#define EMMISIVITY 0.97 //how well an object reflects thermal radiation
#define TA_SHIFT 8 //ambient temperature of the device

#define GRID_W            32
#define GRID_H            24
#define NUM_PIXELS        (GRID_W * GRID_H)

#define WARM_DELTA        2.0f
#define MIN_BLOB_PIXELS   25
#define MAX_BLOBS         6
#define MAX_TRACKS        6
#define MAX_MATCH_DIST    12.0f  // max pixels a person can move between frames
#define MAX_MISSED_FRAMES 2
#define DRIFT 0.01
#define SAMPLE_FRAMES 5

/*TODO: 
Adaptive background averaging - started 
Average inital bootframe - started
WiFI integration - started

Increasing refresh rate (Determine how quickly we can process frames)
Update to improve tracking multiple tracks (Increasing frames will allow lower match distance)
*/

//WIFI INFO

// ---- Count link to receiver ESP32 (receiver runs the access point) ----
const char*     COUNT_AP_SSID = "Team007";
const char*     COUNT_AP_PASS = "blueprint";
const IPAddress COUNT_RX_IP(192, 168, 4, 1);       // default softAP address
const uint16_t  COUNT_PORT = 80;
#define COUNT_HEARTBEAT_MS 2000
#define WIFI_RETRY_MS      5000

static WiFiUDP  countUdp;
static int32_t  lastSentCount = INT32_MIN;
static uint32_t lastSentMs = 0;
static uint32_t lastRetryMs = 0;

paramsMLX90640 mlx90640;
const byte MLX90640_address = 0x33;
static float tempValues[32 * 24];

struct Blob {
  float cx, cy;
  int area;
  int max_area = 0;
};

struct Track {
  bool active;
  uint8_t id;
  float iX, iY;
  float x, y;
  uint8_t missed;
};

static float background[NUM_PIXELS];
static bool backgroundReady = false;
static bool foreground[NUM_PIXELS];

static Blob blobs[MAX_BLOBS];
static Track tracks[MAX_TRACKS];
static uint8_t nextTrackId = 1;

static int32_t peopleTotal = 0;

// ------------------------- Calls MLX90640 values ---------------------------------

bool readTempValues() {
  for (int x = 0; x < 2; x++) {
    uint16_t mlx90640Frame[834];
    int status = MLX90640_GetFrameData(MLX90640_address, mlx90640Frame);
    if (status < 0) {
      x--;
      Serial.println("Bad Frames");
    }
    else {
      MLX90640_CalculateTo(mlx90640Frame, &mlx90640, EMMISIVITY, TA_SHIFT, tempValues);
    }
  }
  return true;
}

// ------------------------- Background/Foreground ---------------------------------

void updateBackgroundAndMask() { //distinguishes foreground if its >3C above background
  if (!backgroundReady) {
    for (int i = 0; i < NUM_PIXELS; i++) {
      background[i] = tempValues[i];
      //readTempValues();
    }
    backgroundReady = true;
  }

  for (int i = 0; i < NUM_PIXELS; i++) {
    if ((tempValues[i] - background[i]) > WARM_DELTA) {
      foreground[i] = 1;
    }
    else {
      foreground[i] = 0;
      background[i] = background[i] + (tempValues[i] - background[i]) * DRIFT;
    }
  }
}

// ------------------------- Detecting Blobs ----------------------------------

int findBlobs() {
  bool visited[NUM_PIXELS] = {};
  static int16_t stack[NUM_PIXELS];
  int count = 0;
  for (int i = 0; i < NUM_PIXELS && count < MAX_BLOBS; i++) {
    blobs[count].max_area = 0;
    if (!foreground[i] || visited[i]) {
      continue;
    }

    int sp = 0;
    stack[sp++] = i;
    visited[i] = true;
    int sumX = 0, sumY = 0;
    int area = 0;

    while (sp > 0) { //counts connected pixels
      int p = stack[--sp];
      int px = p % GRID_W;
      int py = p / GRID_W;
      sumX += px;
      sumY += py;
      area++;

      const int dx[4] = {1, -1, 0, 0};
      const int dy[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; k++) {
        int nx = px + dx[k];
        int ny = py + dy[k];
        if (nx < 0 || nx >= GRID_W || ny < 0 || ny >= GRID_H) {
          continue;
        }
        int q = ny * GRID_W + nx;
        if (foreground[q] && !visited[q]) {
          visited[q] = true;
          stack[sp++] = q;
        }
      }
    }

    if (area >= MIN_BLOB_PIXELS) {
      blobs[count].cx = (float)sumX / area;
      blobs[count].cy = (float)sumY / area;
      blobs[count].area = area;

      if (blobs[count].max_area < area) {
        blobs[count].max_area = area;
      }
      count++;
    }
  }
  return count;
}

// ------------------------- Tracking Blobs ----------------------------------------

void updateTracks(int numBlobs) {
  bool blobUsed[MAX_BLOBS] = {false};
  bool trackMatched[MAX_TRACKS] = {false};

  // Match each active track to its nearest unused blob
  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!tracks[t].active) {
      continue;
    }
    float best = MAX_MATCH_DIST;
    int bestB = -1;

    for (int b = 0; b < numBlobs; b++) { //iterates through blobs and chooses closest blob
      if (blobUsed[b]) {
        continue;
      }
      float dx = blobs[b].cx - tracks[t].x;
      float dy = blobs[b].cy - tracks[t].y;
      float d = sqrtf(dx * dx + dy * dy);
      if (d < best) { 
        best = d; 
        bestB = b;
      }
    }

    if (bestB >= 0) {
      tracks[t].x = blobs[bestB].cx;
      tracks[t].y = blobs[bestB].cy;
      getTrackDirection(tracks[t]);
      tracks[t].missed = 0;
      blobUsed[bestB] = true;
      trackMatched[t] = true;
    }
  }

  // Tracks with no match: age them, finish them if gone too long
  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!tracks[t].active || trackMatched[t]) {
      continue;
    }
    tracks[t].missed++;
    if (tracks[t].missed > MAX_MISSED_FRAMES) {
      tracks[t].active = false;
    }
  }

  // Unmatched blobs become new tracks
  for (int b = 0; b < numBlobs; b++) {
    if (blobUsed[b]) {
      continue;
    }
    for (int t = 0; t < MAX_TRACKS; t++) {
      if (!tracks[t].active) {
        tracks[t].active = true;
        tracks[t].id = nextTrackId++;
        tracks[t].iX = tracks[t].x = blobs[b].cx;
        tracks[t].iY = tracks[t].y = blobs[b].cy;
        tracks[t].missed = 0;
        break;
      }
    }
  }
}

void getTrackDirection(Track &t) {
  if (t.iX < 12 && t.x > 20) {
    t.iX = t.x;
    t.id = nextTrackId++;
    Serial.print("Went In  | Count: ");
    Serial.println(++peopleTotal);
    return;
  }
  else if (t.iX > 20 && t.x < 12) {
    t.iX = t.x;
    t.id = nextTrackId++;
    Serial.print("Went Out | Count: ");
    Serial.println(--peopleTotal);
    return;
  }
}

// ------------------------- Send count to receiver ---------------------------

void initCountLink() {
  Serial.print("Attempting to connect");
  WiFi.mode(WIFI_STA);
  WiFi.begin(COUNT_AP_SSID, COUNT_AP_PASS);  // non-blocking
  countUdp.begin(COUNT_PORT);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
}

void sendPeopleCount() {
  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    lastSentCount = INT32_MIN;  // force a resend once reconnected
    if (now - lastRetryMs >= WIFI_RETRY_MS) {
      lastRetryMs = now;
      WiFi.disconnect();
      WiFi.begin(COUNT_AP_SSID, COUNT_AP_PASS);
    }
    return;
  }

  if (peopleTotal == lastSentCount && (now - lastSentMs) < COUNT_HEARTBEAT_MS) return;

  countUdp.beginPacket(COUNT_RX_IP, COUNT_PORT);
  countUdp.print("C:");
  countUdp.print(peopleTotal);
  countUdp.print('\n');
  countUdp.endPacket();

  lastSentCount = peopleTotal;
  lastSentMs = now;
}

void checkResetFromServer() {
  if (!countUdp.parsePacket()) return;

  char buf[16];
  int n = countUdp.read(buf, sizeof(buf) - 1);
  if (n <= 0) return;

  buf[n] = '\0';
  if (buf[0] == 'r' || buf[0] == 'R') {
    peopleTotal = 0;
    lastSentCount = INT32_MIN;
    ESP.restart();
  }
}

// ------------------------- Main Loop ----------------------------------------
void setup() {
  Serial.begin(115200);
  initCountLink();
  
  Wire.begin(21, 23); //whoops

  Wire.beginTransmission((uint8_t)MLX90640_address);
  if (Wire.endTransmission() != 0) {
    Serial.println("Device not found!");
  }
  else {
    Serial.println("MLX90640 online!");
  }
  int status;
  uint16_t eeMLX90640[832];

  status = MLX90640_DumpEE(MLX90640_address, eeMLX90640);
  if (status != 0) Serial.println("Failed to load system parameters");
  status = MLX90640_ExtractParameters(eeMLX90640, &mlx90640);
  if (status != 0) Serial.println("Parameter extraction failed");

  MLX90640_SetRefreshRate(MLX90640_address, 0x05); //refresh rate 05 = 16Hz, 06 = 32Hz, 07 = 64Hz
  MLX90640_SetResolution(MLX90640_address, 1); // Set ADC resolution (0-3 corresponding to 16-19 bits)
  Wire.setClock(400000); //400000 for 16Hz, 1000000 for 64Hz
}

void loop() {
  readTempValues();               // fills tempValues[]
  updateBackgroundAndMask();      // fills foreground[]
  int n = findBlobs();            // fills blobs[]
  updateTracks(n);                // matches blobs to tracks, finishes old ones
  sendPeopleCount();              // UDP to receiver ESP32
  checkResetFromServer();
}
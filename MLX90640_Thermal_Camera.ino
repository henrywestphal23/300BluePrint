#include "Arduino.h"
#include <Wire.h>
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include <WiFi.h>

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
WiFI integrationw - startedg
Increasing refresh rate (Determine how quickly we can process frames)
Update to improve tracking multiple tracks (Increasing frames will allow lower match distance)
*/

//WIFI INFO
const char* ssid = "Team7";
const char* password = "blueprint";

WiFiServer server(80);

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

static int16_t peopleTotal = 0;
static int16_t oldPeople = 0;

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
  if (!backgroundReady) { // move to setup?
    for (int i = 0; i < NUM_PIXELS; i++) {
      background[i] = tempValues[i];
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

// ------------------------- Device Connections ----------------------------------------

void Device_Scan() {
  byte error, address;
  int nDevices;
  Serial.println("Scanning...");
  nDevices = 0;
  for (address = 1; address < 127; address++ ) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C device found at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.print(address, HEX);
      Serial.println("  !");
      nDevices++;
    }
    else if (error == 4)
    {
      Serial.print("Unknow error at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  if (nDevices == 0)
    Serial.println("No I2C devices found");
  else
    Serial.println("done");
}

// ------------------------- Main Loop ----------------------------------------
void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.println(WiFi.softAPIP());
  server.begin();

  Wire.begin(21, 23);

  Wire.beginTransmission((uint8_t)MLX90640_address);
  if (Wire.endTransmission() != 0) {
    Serial.println("MLX90640 not detected at default I2C address. scan the device addr...");
    Device_Scan();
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
  WiFiClient client = server.available();

  readTempValues();               // fills tempValues[]
  updateBackgroundAndMask();      // fills foreground[]
  int n = findBlobs();            // fills blobs[]
  updateTracks(n);                // matches blobs to tracks, finishes old ones

  while (client.available()) {
    client.read();
    if (peopleTotal != oldPeople) {
      client.print("People In Room: ");
      client.print(peopleTotal);
      oldPeople = peopleTotal;
    }
  }

}
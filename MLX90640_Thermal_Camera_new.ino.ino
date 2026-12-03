#include "Arduino.h"
#include <Wire.h>
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include <WiFi.h>

#define EMMISIVITY        0.97f   // how well an object reflects thermal radiation
#define TA_SHIFT          8.0f    // ambient temperature offset of the device

#define GRID_W            32
#define GRID_H            24
#define NUM_PIXELS        (GRID_W * GRID_H)

#define WARM_DELTA        2.2f
#define MIN_BLOB_PIXELS   18
#define SPLIT_WIDTH_PX    11      // wide blob threshold for 2 people / wheelchair + pusher
#define SPLIT_AREA_PX     55      // area threshold to attempt splitting into 2 blobs
#define MAX_BLOBS         8
#define MAX_TRACKS        8
#define MAX_MATCH_DIST    14.0f   // max pixels a track can jump per frame
#define MAX_MISSED_FRAMES 5       // keep fast tracks alive across brief frame misses
#define DOOR_LINE_X       16.0f   // X coordinate threshold representing the doorway line
#define DRIFT             0.01f
#define SAMPLE_FRAMES     5

// WIFI INFO
const char* ssid = "Team7";
const char* password = "blueprint";

WiFiServer server(80);

paramsMLX90640 mlx90640;
const byte MLX90640_address = 0x33;
static float tempValues[NUM_PIXELS];

struct Blob {
  float cx, cy;
  int area;
  int max_area;
  int minX, maxX, minY, maxY;
};

struct Track {
  bool active;
  uint8_t id;
  float iX, iY;
  float x, y;
  float prevX;
  float vx, vy;
  uint8_t missed;
  bool counted;
};

static float background[NUM_PIXELS];
static bool backgroundReady = false;
static bool foreground[NUM_PIXELS];

static Blob blobs[MAX_BLOBS];
static Track tracks[MAX_TRACKS];
static uint8_t nextTrackId = 1;

static int16_t peopleTotal = 0;
static int16_t oldPeople = 0;

// Forward declarations
void getTrackDirection(Track &t);

// ------------------------- Calls MLX90640 values ---------------------------------

bool readTempValues() {
  static uint16_t mlx90640Frame[834];
  int retries = 0;
  while (retries < 10) {
    int status = MLX90640_GetFrameData(MLX90640_address, mlx90640Frame);
    if (status < 0) {
      retries++;
      Serial.println("Bad Frame");
    } else {
      MLX90640_CalculateTo(mlx90640Frame, &mlx90640, EMMISIVITY, TA_SHIFT, tempValues);
      return true;
    }
  }
  return false;
}

// ------------------------- Background/Foreground ---------------------------------

void initBackgroundAverage(int numSamples) {
  for (int i = 0; i < NUM_PIXELS; i++) {
    background[i] = 0.0f;
  }

  int validSamples = 0;
  for (int s = 0; s < numSamples; s++) {
    if (readTempValues()) {
      for (int i = 0; i < NUM_PIXELS; i++) {
        background[i] += tempValues[i];
      }
      validSamples++;
    }
  }

  if (validSamples > 0) {
    for (int i = 0; i < NUM_PIXELS; i++) {
      background[i] /= (float)validSamples;
    }
    backgroundReady = true;
  }
}

void updateBackgroundAndMask() {
  if (!backgroundReady) {
    for (int i = 0; i < NUM_PIXELS; i++) {
      background[i] = tempValues[i];
    }
    backgroundReady = true;
  }

  for (int i = 0; i < NUM_PIXELS; i++) {
    foreground[i] = ((tempValues[i] - background[i]) > WARM_DELTA);
  }
}

void updateDriftBackground() {
  for (int i = 0; i < NUM_PIXELS; i++) {
    // Only adapt background on non-foreground pixels so standing/moving people aren't absorbed
    if (!foreground[i]) {
      background[i] = background[i] + (tempValues[i] - background[i]) * DRIFT;
    }
  }
}

// ------------------------- Detecting & Splitting Blobs ---------------------------

static void addBlobStats(int idxOut, int area, float sumX, float sumY,
                         int minX, int maxX, int minY, int maxY) {
  blobs[idxOut].cx = sumX / (float)area;
  blobs[idxOut].cy = sumY / (float)area;
  blobs[idxOut].area = area;
  blobs[idxOut].max_area = area;
  blobs[idxOut].minX = minX;
  blobs[idxOut].maxX = maxX;
  blobs[idxOut].minY = minY;
  blobs[idxOut].maxY = maxY;
}

int findBlobs() {
  static uint8_t compId[NUM_PIXELS];
  static int16_t stack[NUM_PIXELS];

  for (int i = 0; i < NUM_PIXELS; i++) {
    compId[i] = 0;
  }

  int rawCount = 0;
  int outCount = 0;

  for (int i = 0; i < NUM_PIXELS && outCount < MAX_BLOBS; i++) {
    if (!foreground[i] || compId[i] != 0) {
      continue;
    }

    rawCount++;
    uint8_t currentId = (uint8_t)rawCount;

    int sp = 0;
    stack[sp++] = i;
    compId[i] = currentId;

    int sumX = 0, sumY = 0;
    int area = 0;
    int minX = GRID_W, maxX = -1, minY = GRID_H, maxY = -1;

    while (sp > 0) {
      int p = stack[--sp];
      int px = p % GRID_W;
      int py = p / GRID_W;

      sumX += px;
      sumY += py;
      area++;

      if (px < minX) minX = px;
      if (px > maxX) maxX = px;
      if (py < minY) minY = py;
      if (py > maxY) maxY = py;

      const int dx[4] = {1, -1, 0, 0};
      const int dy[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; k++) {
        int nx = px + dx[k];
        int ny = py + dy[k];
        if (nx < 0 || nx >= GRID_W || ny < 0 || ny >= GRID_H) {
          continue;
        }
        int q = ny * GRID_W + nx;
        if (foreground[q] && compId[q] == 0) {
          compId[q] = currentId;
          stack[sp++] = q;
        }
      }
    }

    if (area < MIN_BLOB_PIXELS) {
      continue;
    }

    int spanX = maxX - minX;
    bool didSplit = false;

    // Attempt to split wide or high-area blobs (e.g., two people side-by-side or wheelchair + pusher)
    if (outCount < (MAX_BLOBS - 1) &&
        (area >= SPLIT_AREA_PX || spanX >= SPLIT_WIDTH_PX) &&
        spanX >= 6) {
      int bestCol = (minX + maxX) / 2;
      float lowestColAvg = 1e9f;

      for (int col = minX + 2; col <= maxX - 2; col++) {
        float sumT = 0.0f;
        int nT = 0;
        for (int row = minY; row <= maxY; row++) {
          int idx = row * GRID_W + col;
          if (compId[idx] == currentId) {
            sumT += tempValues[idx];
            nT++;
          }
        }
        if (nT > 0) {
          float avgT = sumT / (float)nT;
          if (avgT < lowestColAvg) {
            lowestColAvg = avgT;
            bestCol = col;
          }
        }
      }

      int lArea = 0, rArea = 0;
      float lSumX = 0.0f, lSumY = 0.0f, rSumX = 0.0f, rSumY = 0.0f;
      int lMinX = GRID_W, lMaxX = -1, lMinY = GRID_H, lMaxY = -1;
      int rMinX = GRID_W, rMaxX = -1, rMinY = GRID_H, rMaxY = -1;

      for (int py = minY; py <= maxY; py++) {
        for (int px = minX; px <= maxX; px++) {
          int idx = py * GRID_W + px;
          if (compId[idx] != currentId) {
            continue;
          }
          if (px < bestCol) {
            lArea++;
            lSumX += px;
            lSumY += py;
            if (px < lMinX) lMinX = px;
            if (px > lMaxX) lMaxX = px;
            if (py < lMinY) lMinY = py;
            if (py > lMaxY) lMaxY = py;
          } else {
            rArea++;
            rSumX += px;
            rSumY += py;
            if (px < rMinX) rMinX = px;
            if (px > rMaxX) rMaxX = px;
            if (py < rMinY) rMinY = py;
            if (py > rMaxY) rMaxY = py;
          }
        }
      }

      if (lArea >= MIN_BLOB_PIXELS && rArea >= MIN_BLOB_PIXELS) {
        addBlobStats(outCount++, lArea, lSumX, lSumY, lMinX, lMaxX, lMinY, lMaxY);
        if (outCount < MAX_BLOBS) {
          addBlobStats(outCount++, rArea, rSumX, rSumY, rMinX, rMaxX, rMinY, rMaxY);
        }
        didSplit = true;
      }
    }

    if (!didSplit && outCount < MAX_BLOBS) {
      addBlobStats(outCount++, area, (float)sumX, (float)sumY, minX, maxX, minY, maxY);
    }
  }

  return outCount;
}

// ------------------------- Tracking Blobs ----------------------------------------

void updateTracks(int numBlobs) {
  bool blobUsed[MAX_BLOBS] = {false};
  bool trackMatched[MAX_TRACKS] = {false};

  // Match each active track using velocity-predicted position
  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!tracks[t].active) {
      continue;
    }

    float predX = tracks[t].x + tracks[t].vx;
    float predY = tracks[t].y + tracks[t].vy;

    float best = MAX_MATCH_DIST;
    int bestB = -1;

    for (int b = 0; b < numBlobs; b++) {
      if (blobUsed[b]) {
        continue;
      }
      float dx = blobs[b].cx - predX;
      float dy = blobs[b].cy - predY;
      float d = sqrtf(dx * dx + dy * dy);
      if (d < best) {
        best = d;
        bestB = b;
      }
    }

    if (bestB >= 0) {
      float instVx = blobs[bestB].cx - tracks[t].x;
      float instVy = blobs[bestB].cy - tracks[t].y;

      tracks[t].vx = 0.6f * instVx + 0.4f * tracks[t].vx;
      tracks[t].vy = 0.6f * instVy + 0.4f * tracks[t].vy;
      tracks[t].prevX = tracks[t].x;
      tracks[t].x = blobs[bestB].cx;
      tracks[t].y = blobs[bestB].cy;
      tracks[t].missed = 0;

      getTrackDirection(tracks[t]);

      blobUsed[bestB] = true;
      trackMatched[t] = true;
    }
  }

  // Age unmatched active tracks
  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!tracks[t].active || trackMatched[t]) {
      continue;
    }
    // Advance predicted position slightly while occluded/missed
    tracks[t].prevX = tracks[t].x;
    tracks[t].x += tracks[t].vx * 0.5f;
    tracks[t].y += tracks[t].vy * 0.5f;
    tracks[t].missed++;
    if (tracks[t].missed > MAX_MISSED_FRAMES) {
      tracks[t].active = false;
    }
  }

  // Create new tracks for unmatched blobs
  for (int b = 0; b < numBlobs; b++) {
    if (blobUsed[b]) {
      continue;
    }
    for (int t = 0; t < MAX_TRACKS; t++) {
      if (!tracks[t].active) {
        tracks[t].active = true;
        tracks[t].id = nextTrackId++;
        tracks[t].iX = tracks[t].prevX = tracks[t].x = blobs[b].cx;
        tracks[t].iY = tracks[t].y = blobs[b].cy;
        tracks[t].vx = 0.0f;
        tracks[t].vy = 0.0f;
        tracks[t].missed = 0;
        tracks[t].counted = false;
        break;
      }
    }
  }
}

void getTrackDirection(Track &t) {
  // Allow re-counting if a person walks well past DOOR_LINE_X and turns back across it
  if (t.counted && fabsf(t.x - DOOR_LINE_X) > 6.0f &&
      ((t.prevX - DOOR_LINE_X) * (t.x - DOOR_LINE_X) < 0.0f)) {
    t.counted = false;
  }

  if (t.counted) {
    return;
  }

  if (t.prevX < DOOR_LINE_X && t.x >= DOOR_LINE_X) {
    t.counted = true;
    Serial.print("Went In  | Count: ");
    Serial.println(++peopleTotal);
  } else if (t.prevX > DOOR_LINE_X && t.x <= DOOR_LINE_X) {
    t.counted = true;
    Serial.print("Went Out | Count: ");
    Serial.println(--peopleTotal);
  }
}

// ------------------------- Device Connections ----------------------------------------

void Device_Scan() {
  byte error, address;
  int nDevices;
  Serial.println("Scanning...");
  nDevices = 0;
  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C device found at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.print(address, HEX);
      Serial.println("  !");
      nDevices++;
    } else if (error == 4) {
      Serial.print("Unknown error at address 0x");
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

  Wire.begin();
  Wire.setClock(400000); // 400000 for 16Hz, 1000000 for 64Hz if wiring supports fast mode

  Wire.beginTransmission((uint8_t)MLX90640_address);
  if (Wire.endTransmission() != 0) {
    Serial.println("MLX90640 not detected at default I2C address. Scanning...");
    Device_Scan();
  } else {
    Serial.println("MLX90640 online!");
  }

  int status;
  uint16_t eeMLX90640[832];
  status = MLX90640_DumpEE(MLX90640_address, eeMLX90640);
  if (status != 0) Serial.println("Failed to load system parameters");
  status = MLX90640_ExtractParameters(eeMLX90640, &mlx90640);
  if (status != 0) Serial.println("Parameter extraction failed");

  MLX90640_SetRefreshRate(MLX90640_address, 0x05); // 0x05 = 16Hz, 0x06 = 32Hz, 0x07 = 64Hz
  MLX90640_SetResolution(MLX90640_address, 1);

  initBackgroundAverage(SAMPLE_FRAMES);
}

void loop() {
  WiFiClient client = server.available();

  if (readTempValues()) {
    updateBackgroundAndMask();
    updateDriftBackground();
    int n = findBlobs();
    updateTracks(n);
  }

  while (client && client.available()) {
    client.read();
    if (peopleTotal != oldPeople) {
      client.print("People In Room: ");
      client.print(peopleTotal);
      oldPeople = peopleTotal;
    }
  }
}
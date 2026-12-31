// ESP32 CYD 320x240: Hyperbolic Clock + OpenSky Radar
// 4-bit palette, safe HTTP transfer, stale data warning
// Requires config.h (WIFI_SSID, WIFI_PASS), radar_types.h (Cpx, Flight)
#include <utility>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <vector>
#include <queue>
#include <cmath>
#include <cstring>
#include <sys/time.h>
#include <esp_heap_caps.h>
#include "config.h"
#include "radar_types.h"

#define TFT_BL_PIN 21
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
TFT_eSPI tft;
TFT_eSprite spr(&tft);




// Palette indices, NOT RGB565 values. Palette changes when mode changes.
enum : uint8_t {
  P_BG=0, P_TILE_A=1, P_TILE_B=2, P_EDGE=3,
  P_BORDER=4, P_HOUR=5, P_MIN=6, P_SEC=7,
  P_TEXT=8, P_GRID=9, P_RING=10, P_PLANE=11,
  P_SEL=12, P_CITY=13, P_AIRPORT=14, P_PANEL=15
};
// Clock and radar palettes each have 16 RGB565 entries.
// Vibrant stained-glass hyperbolic clock
// RGB565 colours, indexed by the 4-bit sprite palette

const uint16_t clockPalette[16] = {
  0x080F, // 0  Background: deep midnight blue
  0x801F, // 1  Tile A: vivid purple
  0x04FF, // 2  Tile B: electric cyan-blue
  0x0000, // 3 Tile edges: BLACK
  0xFFE0, // 4  Clock border: golden yellow
  0xF800, // 5  Hour hand: bright red
  0x07FF, // 6  Minute hand: cyan
  0xF81F, // 7  Second hand: magenta
  0xFFFF, // 8  Text: white
  0x07E0, // 9  Green
  0x001F, // 10 Blue
  0xFBE0, // 11 Warm gold
  0xFFE0, // 12 Yellow
  0xFD20, // 13 Orange
  0xAFE5, // 14 Mint green
  0x780F  // 15 Dark purple
};
const uint16_t radarPalette[16] = {
  0x0864,0x1082,0x0841,0x2124,0x39E7,0xE986,0x268B,0x34DF,
  0xBDF7,0x1949,0x2A0D,0x07F0,0xFFE0,0xFD80,0x8DFF,0x1083
};
// Index zero is radar blue, so header explicitly uses P_PANEL for contrast.
bool paletteRadar = false;
void selectPalette(bool radar) {
  if (paletteRadar == radar) return;
  const uint16_t *pal = radar ? radarPalette : clockPalette;
  for (uint8_t i=0;i<16;i++) spr.setPaletteColor(i,pal[i]);
  paletteRadar=radar;
}

const uint8_t BRIGHTNESS_LEVELS[]={20,90,255};
const char* BRIGHTNESS_LABELS[]={"NIGHT","MED","HIGH"};
int brightnessIdx=0;
const int SCREEN_W=320,SCREEN_H=240,CX=195,CY=120;
const float RADIUS=114.0f;
const char* TZ_INFO="GMT0BST,M3.5.0/1,M10.5.0";
bool ntpSynced=false;
uint32_t lastWiFiAttempt=0;

Cpx mobius(Cpx z,Cpx a);
Cpx invMobius(Cpx w,Cpx a);
Cpx reflectGeodesic(Cpx z,Cpx p1,Cpx p2);
void drawThickGeodesic(Cpx z1,Cpx z2,Cpx a,uint16_t color,int thickness);
inline Cpx mobius(Cpx z,Cpx a){return (z-a)/(Cpx(1,0)-a.conj()*z);}
inline Cpx invMobius(Cpx w,Cpx a){return (w+a)/(Cpx(1,0)+a.conj()*w);}
Cpx reflectGeodesic(Cpx z,Cpx p1,Cpx p2){
  Cpx w=mobius(z,p1),p2w=mobius(p2,p1);
  float len=p2w.abs(); if(len<1e-6f)return z;
  Cpx u(p2w.r/len,p2w.i/len);
  return invMobius(w.conj()*(u*u),p1);
}
const int PTS_PER_TILE=21;
struct Tile {
  Cpx pts[PTS_PER_TILE];
  uint8_t parity;
  uint8_t level;
};
std::vector<Tile> tiles;

void free73Tiling() {
    std::vector<Tile>().swap(tiles); // Forces immediate heap deallocation
}

void generate73Tiling(int maxTiles=1000, int maxLevel=6){
    const int p=7,q=3;
  float cd=(1.0f/tanf(PI/p))*(1.0f/tanf(PI/q));
  float r0=sqrtf((cd-1)/(cd+1));
struct Node {
  Cpx v[7];
  uint8_t parity;
  uint8_t level;
};







Node root;
root.parity = 0;
root.level = 0;
  for(int i=0;i<p;i++){float a=2*PI*i/p;root.v[i]=Cpx(r0*cosf(a),r0*sinf(a));}
  tiles.clear();tiles.reserve(maxTiles);
  std::vector<uint32_t> visited;visited.reserve(maxTiles*2);
  auto makeKey=[](const Cpx v[7])->uint32_t {
    float sr=0,si=0;
    for(int i=0;i<7;i++){sr+=v[i].r;si+=v[i].i;}
    int16_t kr=(int16_t)roundf(sr/7*500),ki=(int16_t)roundf(si/7*500);
    return ((uint32_t)(uint16_t)kr<<16)|(uint16_t)ki;
  };
  std::queue<Node> bfs;bfs.push(root);visited.push_back(makeKey(root.v));
  while(!bfs.empty() && (int)tiles.size()<maxTiles){
Node cur = bfs.front();
bfs.pop();

Tile t;
t.parity = cur.parity;
t.level = cur.level;
    int idx=0;
    for(int i=0;i<p;i++){
      Cpx v1=cur.v[i],v2=cur.v[(i+1)%p],loc=mobius(v2,v1);
      for(int s=0;s<3;s++)t.pts[idx++]=invMobius(loc*(s/3.0f),v1);
    }
tiles.push_back(t);

// Stop expanding when the requested level is reached
if (cur.level >= maxLevel) {
  continue;
}

for(int i=0;i<p;i++){

  Cpx v1 = cur.v[i];
Cpx v2 = cur.v[(i+1)%p];

Node nxt;
nxt.parity = 1 - cur.parity;
nxt.level = cur.level + 1;
      float meanR=0;
      for(int j=0;j<p;j++){
        Cpx rv=reflectGeodesic(cur.v[j],v1,v2);
        nxt.v[p-1-j]=rv;meanR+=rv.abs();
      }
      if(meanR/p<0.995f){
        uint32_t k=makeKey(nxt.v);bool seen=false;
        for(uint32_t vk:visited)if(vk==k){seen=true;break;}
        if(!seen){visited.push_back(k);bfs.push(nxt);}
      }
    }
  }
  tiles.shrink_to_fit();
}
void drawThickGeodesic(Cpx z1,Cpx z2,Cpx a,uint16_t color,int thickness){
  int px=0,py=0;
  for(int i=0;i<=32;i++){
    float t=i/32.0f;Cpx zw=invMobius(z1*(1-t)+z2*t,a);
    int x=(int)(CX+zw.r*RADIUS),y=(int)(CY+zw.i*RADIUS);
    if(i)for(int j=0;j<=8;j++){
      float f=j/8.0f;
      spr.fillCircle(px+(int)((x-px)*f),py+(int)((y-py)*f),thickness/2,color);
    }
    px=x;py=y;
  }
}
bool autoOrbit=true;
Cpx manualShift(0,0);

const float LAT_MIN=52.30f,LAT_MAX=53.90f,LON_MIN=-2.55f,LON_MAX=0.25f;
struct Landmark{const char* name;float lat,lon;bool airport;};
const Landmark landmarks[]={
  {"LINCOLN",53.2307f,-0.5406f,false},{"NOTTINGHAM",52.9548f,-1.1581f,false},
  {"BIRMINGHAM",52.4862f,-1.8904f,false},{"MANCHESTER",53.4808f,-2.2426f,false},
  {"HULL",53.7676f,-0.3274f,false},{"MAN",53.3588f,-2.2727f,true},
  {"BHX",52.4539f,-1.7480f,true},{"EMA",52.8311f,-1.3281f,true},
  {"HUY",53.5744f,-0.3508f,true},{"WADDINGTON",53.1662f,-0.5238f,true}
};
const int MAX_FLIGHTS=90;
const uint32_t POLL_INTERVAL_MS=300000;

Flight sharedFlights[MAX_FLIGHTS];
Flight previousFlights[MAX_FLIGHTS];

int sharedCount = 0;
int previousCount = 0;

uint32_t interpolationStartMs = 0;
uint32_t interpolationDurationMs = POLL_INTERVAL_MS;

bool interpolationReady = false;
char sharedStatus[48]="Waiting for OpenSky...";
SemaphoreHandle_t flightMutex=nullptr;



Flight renderPrevious[MAX_FLIGHTS];
int renderPreviousCount = 0;

uint32_t renderStartMs = 0;
uint32_t renderDurationMs = POLL_INTERVAL_MS;

bool renderInterpolationReady = false;


const uint32_t STALE_MS=420000;
const uint32_t RATE_LIMIT_BACKOFF_MS=1800000;
volatile bool radarMode=false;
char selectedIcao[8]="";
uint32_t radarLastUpdateMs=0;

void latlonToScreen(float lat,float lon,int &x,int &y){
  x=(int)((lon-LON_MIN)/(LON_MAX-LON_MIN)*SCREEN_W);
  y=(int)((LAT_MAX-lat)/(LAT_MAX-LAT_MIN)*(SCREEN_H-20))+20;
}


void interpolatedPosition(
    const Flight &f,
    float &lat,
    float &lon
) {
    lat = f.lat;
    lon = f.lon;

    if (!renderInterpolationReady ||
        renderDurationMs == 0)
        return;

    const Flight *old = nullptr;

    for (int i = 0; i < renderPreviousCount; i++) {

        if (strcmp(
                renderPrevious[i].icao,
                f.icao
            ) == 0) {

            old = &renderPrevious[i];
            break;
        }
    }

    if (!old)
        return;

    uint32_t elapsed = millis() - renderStartMs;

    float t = constrain(
        (float)elapsed / (float)renderDurationMs,
        0.0f,
        1.0f
    );

    lat = old->lat + (f.lat - old->lat) * t;
    lon = old->lon + (f.lon - old->lon) * t;
}


void setRadarStatus(const char *msg){
  if(flightMutex && xSemaphoreTake(flightMutex,pdMS_TO_TICKS(100))==pdTRUE){
    snprintf(sharedStatus,sizeof(sharedStatus),"%s",msg);xSemaphoreGive(flightMutex);
  }
}

// HTTPClient handles chunked decoding; this Stream limits payload growth.
class HttpStringStream:public Stream {
public:
  String data;
  size_t maxSize;
  bool overflow=false;
  explicit HttpStringStream(size_t limit=16384):maxSize(limit){
    if(!data.reserve(4096))Serial.println("HTTP initial allocation failed");
  }
  size_t write(uint8_t c) override{return write(&c,1);}
  size_t write(const uint8_t *buffer,size_t size) override{
    if(size>maxSize-data.length()){overflow=true;return 0;}
    if(!data.concat((const char*)buffer,(unsigned int)size)){overflow=true;return 0;}
    return size;
  }
  int available() override{return 0;}
  int read() override{return -1;}
  int peek() override{return -1;}
  void flush() override{}
  using Print::write;
};

void radarFetchTask(void *unused) {

  uint32_t nextAllowedPoll = 0;
  uint32_t rateLimitUntil = 0;

  bool wasRadarMode = false;

  for (;;) {

    // --------------------------------------------
    // CLOCK MODE: No OpenSky requests
    // --------------------------------------------
    if (!radarMode) {

      wasRadarMode = false;

      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    // --------------------------------------------
    // RADAR ACTIVATED
    // --------------------------------------------
    if (!wasRadarMode) {
        wasRadarMode = true;
        // Wait briefly for Core 1 to call free73Tiling()
        while (radarMode && !tiles.empty()) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        nextAllowedPoll = millis();
        Serial.println("Radar activated");
    }

    // --------------------------------------------
    // WIFI CHECK
    // --------------------------------------------
    if (WiFi.status() != WL_CONNECTED) {

      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    // --------------------------------------------
    // POLLING AND RATE-LIMIT CHECK
    // --------------------------------------------
    uint32_t now = millis();

    if ((int32_t)(now - nextAllowedPoll) < 0 ||
        (int32_t)(now - rateLimitUntil) < 0) {

      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    // --------------------------------------------
    // Schedule next normal request
    // --------------------------------------------
    nextAllowedPoll = now + POLL_INTERVAL_MS;

    // --------------------------------------------
    // Prepare HTTPS connection
    // --------------------------------------------
    // --------------------------------------------------
    // Prepare HTTPS connection
    // --------------------------------------------------
    WiFiClientSecure client;
    client.setInsecure();
    client.setTimeout(20);

    HTTPClient http;
    http.setTimeout(20000);
    http.setConnectTimeout(15000);
    http.setReuse(false);

    const char* keys[] = {
      "Content-Length",
      "Transfer-Encoding",
      "Content-Type"
    };

    http.collectHeaders(keys, 3);

    const char* url =
      "https://opensky-network.org/api/states/all"
      "?lamin=52.30&lamax=53.90"
      "&lomin=-2.55&lomax=0.25";

    if (!http.begin(client, url)) {

      setRadarStatus("OpenSky connection failed");

    } else {

      http.addHeader(
        "User-Agent",
        "ESP32-CYD-FlightRadar/1.1"
      );

      // Do not start a request if clock mode
      // was activated during connection setup.
      if (!radarMode) {

        http.end();
        continue;
      }

      Serial.println("Requesting OpenSky aircraft data...");

int code = http.GET();

// Always record rate limiting, even if the screen changed
if (code == 429) {

  rateLimitUntil = millis() + RATE_LIMIT_BACKOFF_MS;

  setRadarStatus("OpenSky 429 - waiting 30 min");

  Serial.println("OpenSky HTTP 429: 30-minute backoff");
}

// Stop processing if clock mode is active
if (!radarMode) {

  http.end();
  continue;
}


      Serial.printf(
        "OpenSky HTTP: %d | heap: %u | largest: %u\n",
        code,
        ESP.getFreeHeap(),
        heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
      );

      // --------------------------------------------------
      // HTTP 200: Successful response
      // --------------------------------------------------
      if (code == HTTP_CODE_OK) {

        HttpStringStream response(16384);

int result = http.writeToStream(&response);

// Stop processing if user returned to clock
if (!radarMode) {
  http.end();
  continue;
}
        if (result < 0 ||
            response.overflow ||
            response.data.isEmpty() ||
            (size_t)result != response.data.length()) {

          Serial.printf(
            "Incomplete OpenSky response: transfer=%d bytes=%u overflow=%d\n",
            result,
            (unsigned)response.data.length(),
            response.overflow
          );

          setRadarStatus("OpenSky download error");

        } else {

          JsonDocument doc;

          DeserializationError err =
            deserializeJson(doc, response.data);

          if (err) {

            Serial.printf(
              "JSON error: %s\n",
              err.c_str()
            );

            setRadarStatus("JSON parsing error");

          } else {

            JsonArray states =
              doc["states"].as<JsonArray>();

            if (states.isNull()) {

              setRadarStatus("OpenSky invalid JSON");

            } else {

              static Flight incoming[MAX_FLIGHTS];
              int count = 0;

              for (JsonVariant v : states) {

                if (count >= MAX_FLIGHTS)
                  break;

                JsonArray s = v.as<JsonArray>();

                if (s.size() < 15 ||
                    s[5].isNull() ||
                    s[6].isNull() ||
                    s[8].as<bool>())
                  continue;

                float lat = s[6].as<float>();
                float lon = s[5].as<float>();

                if (!isfinite(lat) ||
                    !isfinite(lon) ||
                    lat < -90 ||
                    lat > 90 ||
                    lon < -180 ||
                    lon > 180)
                  continue;

                Flight &f = incoming[count];

                memset(&f, 0, sizeof(f));

                const char* icao =
                  s[0].as<const char*>();

                snprintf(
                  f.icao,
                  sizeof(f.icao),
                  "%s",
                  icao ? icao : ""
                );

                const char* call =
                  s[1].as<const char*>();

                snprintf(
                  f.callsign,
                  sizeof(f.callsign),
                  "%s",
                  call && *call ? call : f.icao
                );

                int n = strlen(f.callsign);

                while (n > 0 &&
                       f.callsign[n - 1] == ' ')
                  f.callsign[--n] = 0;

                const char* country =
                  s[2].as<const char*>();

                snprintf(
                  f.country,
                  sizeof(f.country),
                  "%s",
                  country ? country : "Unknown"
                );

                const char* squawk =
                  s[14].as<const char*>();

                snprintf(
                  f.squawk,
                  sizeof(f.squawk),
                  "%s",
                  squawk ? squawk : "N/A"
                );

                f.lon = lon;
                f.lat = lat;

                f.altFt = s[7].isNull()
                  ? 0
                  : (int)(s[7].as<float>() * 3.28084f);

                f.velocity = s[9].isNull()
                  ? 0
                  : s[9].as<float>();

                if (!isfinite(f.velocity) ||
                    f.velocity < 0)
                  f.velocity = 0;

                f.speedKts =
                  (int)(f.velocity * 1.94384f);

                f.heading = s[10].isNull()
                  ? 0
                  : s[10].as<float>();

                if (!isfinite(f.heading))
                  f.heading = 0;

                f.verticalFpm = s[11].isNull()
                  ? 0
                  : (int)(s[11].as<float>() * 196.85f);

                f.updatedMs = millis();

                count++;
              }

              // Only publish data while radar is active.
              if (radarMode &&
                  xSemaphoreTake(
                    flightMutex,
                    pdMS_TO_TICKS(200)
                  ) == pdTRUE) {

uint32_t updateTime = millis();

// Save previous reading
bool validPrevious =
    sharedCount > 0 &&
    radarLastUpdateMs != 0 &&
    (uint32_t)(updateTime - radarLastUpdateMs)
        <= 2 * POLL_INTERVAL_MS;

if (validPrevious) {

    memcpy(
        previousFlights,
        sharedFlights,
        sharedCount * sizeof(Flight)
    );

    previousCount = sharedCount;

    interpolationReady = true;

} else {

    previousCount = 0;
    interpolationReady = false;
}

// Publish latest reading
memcpy(
    sharedFlights,
    incoming,
    count * sizeof(Flight)
);

sharedCount = count;

// Start animation
// Determine animation duration from the preceding
// successful OpenSky polling interval.
uint32_t actualInterval =
    updateTime - radarLastUpdateMs;

interpolationDurationMs =
    (radarLastUpdateMs != 0)
    ? constrain(
        actualInterval,
        (uint32_t)60000,
        (uint32_t)600000
      )
    : POLL_INTERVAL_MS;

// Begin interpolation from previous to current reading.
interpolationStartMs = updateTime;

// Record successful update time.
radarLastUpdateMs = updateTime;

                snprintf(
                  sharedStatus,
                  sizeof(sharedStatus),
                  "LIVE %d planes",
                  count
                );

                xSemaphoreGive(flightMutex);
              }

              Serial.printf(
                "States: %u | airborne: %d\n",
                (unsigned)states.size(),
                count
              );
            }
          }
        }

      // --------------------------------------------------
      // HTTP 429: Rate limit
      // --------------------------------------------------
} else if (code == 429) {

  // setRadarStatus("OpenSky 429 - waiting 30 min");

  // // Preserve rate-limit backoff across screen changes
  // rateLimitUntil = millis() + RATE_LIMIT_BACKOFF_MS;

  // Serial.println("OpenSky rate limit reached.");
  // Serial.println("Pausing requests for 30 minutes.");
}
      else if (code == 401) {

        setRadarStatus(
          "OpenSky authentication needed"
        );

      // --------------------------------------------------
      // Other HTTP errors
      // --------------------------------------------------
      } else {

        char msg[48];

        snprintf(
          msg,
          sizeof(msg),
          "OpenSky HTTP %d",
          code
        );

        setRadarStatus(msg);

        if (code < 0) {

          Serial.printf(
            "HTTP error: %s\n",
            http.errorToString(code).c_str()
          );
        }
      }

      http.end();
    }

    vTaskDelay(pdMS_TO_TICKS(250));
  }
}


void drawRadar(const Flight *flights,int count,const char* status,bool stale){
  selectPalette(true);
  spr.fillSprite(P_BG);
  for(int x=0;x<SCREEN_W;x+=32)spr.drawFastVLine(x,20,SCREEN_H-20,P_GRID);
  for(int y=20;y<SCREEN_H;y+=32)spr.drawFastHLine(0,y,SCREEN_W,P_GRID);
  int cx,cy;latlonToScreen(53.15f,-1.25f,cx,cy);
  for(int r=36;r<=180;r+=36)spr.drawCircle(cx,cy,r,P_RING);
  int px[5],py[5];
  const float region[5][2]={{53.4808f,-2.2426f},{53.7676f,-0.3274f},
    {53.2307f,-0.5406f},{52.9548f,-1.1581f},{52.4862f,-1.8904f}};
  for(int i=0;i<5;i++)latlonToScreen(region[i][0],region[i][1],px[i],py[i]);
  for(int i=0;i<5;i++)spr.drawLine(px[i],py[i],px[(i+1)%5],py[(i+1)%5],P_RING);
  spr.setTextDatum(TL_DATUM);
  for(const Landmark &lm:landmarks){
    int x,y;latlonToScreen(lm.lat,lm.lon,x,y);
    uint8_t col=lm.airport?P_AIRPORT:P_CITY;
    if(lm.airport){spr.drawLine(x-3,y,x+3,y,col);spr.drawLine(x,y-3,x,y+3,col);}
    else spr.fillCircle(x,y,2,col);
    spr.setTextColor(col);spr.drawString(lm.name,x+4,y-5,1);
  }
  for(int i=0;i<count;i++){
    const Flight &f=flights[i];float lat,lon;interpolatedPosition(f,lat,lon);
    int x,y;latlonToScreen(lat,lon,x,y);
    if(x<2||x>=SCREEN_W-2||y<22||y>=SCREEN_H-2)continue;
    bool selected=strcmp(f.icao,selectedIcao)==0;
    uint8_t col=selected?P_SEL:P_PLANE;

float heading = f.heading;

if (renderInterpolationReady) {

    for (int j = 0; j < renderPreviousCount; j++) {

        const Flight &old = renderPrevious[j];

        if (strcmp(old.icao, f.icao) != 0)
            continue;

        float elapsed =
            millis() - renderStartMs;

        float t = constrain(
            (float)elapsed /
            (float)renderDurationMs,
            0.0f,
            1.0f
        );

        // Shortest angular rotation
        float difference = fmodf(
            f.heading - old.heading + 540.0f,
            360.0f
        ) - 180.0f;

        heading = old.heading + difference * t;

        break;
    }
}

float a = (heading - 90.0f) * PI / 180.0f;
    int nx=x+(int)(7*cosf(a)),ny=y+(int)(7*sinf(a));
    int lx=x+(int)(5*cosf(a+2.5f)),ly=y+(int)(5*sinf(a+2.5f));
    int rx=x+(int)(5*cosf(a-2.5f)),ry=y+(int)(5*sinf(a-2.5f));
    spr.fillTriangle(nx,ny,lx,ly,rx,ry,col);
    if(selected)spr.drawCircle(x,y,11,P_SEL);
    else{spr.setTextColor(col);spr.drawString(f.callsign,x+6,y-10,1);}
  }
  for(int i=0;i<count;i++)if(selectedIcao[0] && strcmp(flights[i].icao,selectedIcao)==0){
    const Flight &f=flights[i];float lat,lon;interpolatedPosition(f,lat,lon);
    spr.fillRect(2,147,316,91,P_PANEL);spr.drawRect(2,147,316,91,P_SEL);
    spr.setTextColor(P_SEL);spr.drawString(String(f.callsign)+" ["+f.icao+"]",7,150,2);
    spr.setTextColor(P_TEXT);
    spr.drawString(String(f.country)+" SQ "+f.squawk,7,168,1);
    spr.drawString(String(f.altFt)+"ft "+String(f.speedKts)+"kt HDG "+String((int)f.heading),7,179,2);
    spr.drawString("V/S "+String(f.verticalFpm)+" ft/min",7,198,2);
    spr.drawString(String(lat,3)+", "+String(lon,3),7,217,1);
    break;
  }
  spr.fillRect(0,0,SCREEN_W,20,P_PANEL);
  spr.setTextColor(P_TEXT);spr.drawString(status,4,3,2);
  if(stale){
    spr.fillRect(207,1,111,18,P_PANEL);
    spr.setTextColor(P_SEL);spr.drawString("DATA STALE",211,3,2);
  }
  spr.pushSprite(0,0);
}

void drawClock(){
  selectPalette(false);
  struct tm ti;float sec,minute,hour;char timeBuf[16];
  struct timeval tv;gettimeofday(&tv,nullptr);
  if(localtime_r(&tv.tv_sec,&ti)!=nullptr && tv.tv_sec>1700000000){
    sec=ti.tm_sec+tv.tv_usec/1000000.0f;minute=ti.tm_min+sec/60;hour=ti.tm_hour%12+minute/60;
    snprintf(timeBuf,sizeof(timeBuf),"%02d:%02d:%02d",ti.tm_hour,ti.tm_min,ti.tm_sec);
  }else{
    float total=millis()/1000.0f;sec=fmodf(total,60);minute=fmodf(total/60,60);hour=fmodf(total/3600,12);
    snprintf(timeBuf,sizeof(timeBuf),"%02d:%02d:%02d",(int)hour,(int)minute,(int)sec);
  }
  Cpx a;
  if(autoOrbit){
    float phase=fmodf(millis()*0.001f,60)/60,ang=phase*2*PI-PI/2;
    float s=sinf(phase*PI),rad=0.50f*s*s+0.12f;
    a=Cpx(rad*cosf(ang),rad*sinf(ang));
  }else a=manualShift;
  spr.fillSprite(P_BG);spr.fillCircle(CX,CY,(int)RADIUS,P_BG);
  int sx[PTS_PER_TILE],sy[PTS_PER_TILE];
// int tileIndex = 0;

for(const Tile &tile:tiles){
    for(int i=0;i<PTS_PER_TILE;i++){
      Cpx zw=invMobius(tile.pts[i],a);
      sx[i]=(int)(CX+zw.r*RADIUS);sy[i]=(int)(CY+zw.i*RADIUS);
    }
// Colourful stained-glass pattern
const uint8_t tileColours[] = {
  P_TILE_A,  // Purple
  P_TILE_B,  // Cyan-blue
  P_GRID,    // Green
  P_RING,    // Blue
  P_PLANE,   // Gold
  P_SEL,     // Yellow
  P_CITY,    // Orange
  P_AIRPORT  // Mint
};

uint8_t fill = tileColours[
  tile.level % 8
];

// tileIndex++;
for(int i=1;i<PTS_PER_TILE-1;i++){
  spr.fillTriangle(
    sx[0],sy[0],
    sx[i],sy[i],
    sx[i+1],sy[i+1],
    fill
  );
}    for(int i=0;i<PTS_PER_TILE;i++)spr.drawLine(sx[i],sy[i],sx[(i+1)%PTS_PER_TILE],sy[(i+1)%PTS_PER_TILE],P_EDGE);
  }
// Mask everything outside the circular clock

// Mask everything outside the circular clock
for (int y = 0; y < SCREEN_H; y++) {

  float dy = y - CY;

  if (fabsf(dy) >= RADIUS) {
    spr.drawFastHLine(0, y, SCREEN_W, P_BG);
    continue;
  }

  int dx = (int)sqrtf(
    RADIUS * RADIUS - dy * dy
  );

  int left = CX - dx;
  int right = CX + dx;

  if (left > 0) {
    spr.drawFastHLine(
      0, y, left, P_BG
    );
  }

  if (right < SCREEN_W - 1) {
    spr.drawFastHLine(
      right + 1,
      y,
      SCREEN_W - right - 1,
      P_BG
    );
  }
}

spr.drawCircle(CX,CY,(int)RADIUS,P_BORDER);
  spr.drawCircle(CX,CY,(int)RADIUS+1,P_BORDER);
// Large, high-contrast clock numbers
spr.setTextDatum(MC_DATUM);

for (int h = 1; h <= 12; h++) {

  float ang = h / 12.0f * 2 * PI - PI / 2;

  Cpx zw = invMobius(
    Cpx(.70f * cosf(ang), .70f * sinf(ang)), a
  );

  int x = (int)(CX + zw.r * RADIUS);
  int y = (int)(CY + zw.i * RADIUS);

  // Dark circular background
  spr.fillCircle(x, y, 13, P_BG);

  // Gold outline
  spr.drawCircle(x, y, 13, P_BORDER);

  // White numbers
  spr.setTextColor(P_TEXT);
  spr.drawNumber(h, x, y, 2);
}
  float ha=hour/12*2*PI-PI/2,ma=minute/60*2*PI-PI/2,sa=sec/60*2*PI-PI/2;
  Cpx origin;
// Black outlines improve visibility over colourful tiles
drawThickGeodesic(origin,
  Cpx(.50f*cosf(ha),.50f*sinf(ha)),a,P_BG,15);

drawThickGeodesic(origin,
  Cpx(.75f*cosf(ma),.75f*sinf(ma)),a,P_BG,12);

drawThickGeodesic(origin,
  Cpx(.88f*cosf(sa),.88f*sinf(sa)),a,P_BG,8);

// Bright clock hands
drawThickGeodesic(origin,
  Cpx(.50f*cosf(ha),.50f*sinf(ha)),a,P_HOUR,11);

drawThickGeodesic(origin,
  Cpx(.75f*cosf(ma),.75f*sinf(ma)),a,P_MIN,8);

drawThickGeodesic(origin,
  Cpx(.88f*cosf(sa),.88f*sinf(sa)),a,P_SEC,4);
  Cpx piv=invMobius(origin,a);
int pivotX = (int)(CX + piv.r * RADIUS);
int pivotY = (int)(CY + piv.i * RADIUS);

// Dark outer ring
spr.fillCircle(pivotX, pivotY, 9, P_BG);

// Bright gold centre
spr.fillCircle(pivotX, pivotY, 6, P_BORDER);

// White centre point
spr.fillCircle(pivotX, pivotY, 2, P_TEXT);
  // ============================================
  // LEFT CONTROL PANEL
  // ============================================

  spr.setTextDatum(TL_DATUM);

  // Digital time
  spr.setTextColor(P_TEXT);
  spr.drawString(timeBuf, 6, 12, 4);

  // Orbit mode
  spr.setTextColor(P_BORDER);
  spr.drawString(
    autoOrbit ? "AUTO" : "DRAG",
    6, 52, 2
  );

  spr.drawString("Tap: orbit", 6, 72, 1);

  // Divider
  spr.drawFastHLine(6, 118, 64, P_CITY);

  // Brightness control
  spr.drawString(
    BRIGHTNESS_LABELS[brightnessIdx],
    6, 132, 2
  );
  spr.drawString("Tap: dim", 6, 152, 1);

  // ============================================
  // RADAR SWITCHING INSTRUCTION
  // ============================================

  spr.setTextColor(P_BORDER);

  spr.drawString(
    "Hold here: radar",
    6, 190, 1
  );

  // ============================================
  // IP ADDRESS - SINGLE LINE AT BOTTOM
  // ============================================

  spr.setTextDatum(TL_DATUM);

  if (WiFi.status() == WL_CONNECTED) {

    spr.setTextColor(P_AIRPORT);

    spr.drawString(
      WiFi.localIP().toString(),
      6, 222, 1
    );

  } else {

    spr.setTextColor(P_SEC);

    spr.drawString(
      "WiFi offline",
      6, 222, 1
    );
  }

  // Display completed frame
  spr.pushSprite(0, 0);
}

// Touch control variables
bool wasDragging = false;


bool wasTouched=false,longHandled=false;
uint32_t touchStart=0;
int touchX=0,touchY=0;
const uint32_t LONG_PRESS_MS=900;
void shortTap(int x,int y){
  if(radarMode){
    static Flight snapshot[MAX_FLIGHTS];int count=0;
    if(flightMutex && xSemaphoreTake(flightMutex,pdMS_TO_TICKS(10))==pdTRUE){
      count=sharedCount;memcpy(snapshot,sharedFlights,count*sizeof(Flight));
   
      xSemaphoreGive(flightMutex);
    }
    float best=17.0f;selectedIcao[0]=0;
    for(int i=0;i<count;i++){
      float lat,lon;interpolatedPosition(snapshot[i],lat,lon);
      int px,py;latlonToScreen(lat,lon,px,py);
      float d=hypotf(x-px,y-py);
      if(d<best){best=d;snprintf(selectedIcao,sizeof(selectedIcao),"%s",snapshot[i].icao);}
    }
  }else if(x<75){
    if(y<120)autoOrbit=!autoOrbit;
    else{
      brightnessIdx=(brightnessIdx+1)%3;
      ledcWrite(TFT_BL_PIN,BRIGHTNESS_LEVELS[brightnessIdx]);
    }
  }else{
    autoOrbit=false;Cpx z((x-CX)/RADIUS,(y-CY)/RADIUS);
    if(z.abs()>.90f)z=z*(.90f/z.abs());manualShift=z;
  }
}


void handleTouch() {

  bool touching = ts.touched();

  if (touching) {

    TS_Point p = ts.getPoint();

    int x = constrain(
      map(p.x, 200, 3800, 0, SCREEN_W),
      0, SCREEN_W - 1
    );

    int y = constrain(
      map(p.y, 240, 3800, 0, SCREEN_H),
      0, SCREEN_H - 1
    );

    // New touch
    if (!wasTouched) {

      touchStart = millis();
      touchX = x;
      touchY = y;

      wasDragging = false;
      longHandled = false;
    }

    bool inSwitchZone =
      (touchX < 80 && touchY > 190);

    // Long press switches clock/radar
    if (!longHandled &&
        inSwitchZone &&
        millis() - touchStart >= LONG_PRESS_MS) {

      radarMode = !radarMode;
      selectedIcao[0] = 0;

      longHandled = true;

      Serial.println(
        radarMode ? "Radar mode" : "Clock mode"
      );
    }

    // Detect actual dragging
    int dx = x - touchX;
    int dy = y - touchY;

    if (dx * dx + dy * dy > 64) {
      wasDragging = true;
    }

    // Live dragging of hyperbolic clock
    if (!radarMode &&
        !inSwitchZone &&
        !longHandled &&
        x >= 80 &&
        wasDragging) {

      autoOrbit = false;

      Cpx z(
        (x - CX) / RADIUS,
        (y - CY) / RADIUS
      );

      // Keep transformation inside unit disk
      if (z.abs() > 0.90f) {
        z = z * (0.90f / z.abs());
      }

      manualShift = z;
    }

  } else if (wasTouched) {

    // Process short taps only
    if (!longHandled &&
        !wasDragging &&
        millis() - touchStart > 35) {

      shortTap(touchX, touchY);
    }
  }

  wasTouched = touching;
}

void connectWiFiAndSyncTime(){
  WiFi.mode(WIFI_STA);WiFi.begin(WIFI_SSID,WIFI_PASS);
  uint32_t start=millis();
  while(WiFi.status()!=WL_CONNECTED && millis()-start<15000)delay(250);
  if(WiFi.status()==WL_CONNECTED){
    Serial.print("WiFi IP: ");Serial.println(WiFi.localIP());
    configTzTime(TZ_INFO,"uk.pool.ntp.org","pool.ntp.org","time.google.com");
    struct tm ti;
    if(getLocalTime(&ti,10000)){ntpSynced=true;Serial.println("NTP synced");}
  }else Serial.println("WiFi unavailable; clock uses uptime");
}


void setup() {

  // ============================================
  // 1. SERIAL INITIALISATION
  // ============================================

  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("ESP32 Hyperbolic Clock + Radar");

  // ============================================
  // 2. TFT DISPLAY INITIALISATION
  // ============================================

  tft.init();
  tft.invertDisplay(true);
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  // ============================================
  // 3. BACKLIGHT INITIALISATION
  // ============================================

  ledcAttach(TFT_BL_PIN, 5000, 8);

  ledcWrite(
    TFT_BL_PIN,
    BRIGHTNESS_LEVELS[brightnessIdx]
  );

  // ============================================
  // 4. TOUCHSCREEN INITIALISATION
  // ============================================

  touchSPI.begin(
    XPT2046_CLK,
    XPT2046_MISO,
    XPT2046_MOSI,
    XPT2046_CS
  );

  ts.begin(touchSPI);
  ts.setRotation(1);

  // ============================================
  // 5. ALLOCATE DISPLAY SPRITE FIRST
  // ============================================

  Serial.printf(
    "Before sprite: free=%u largest=%u\n",
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
  );

  spr.setColorDepth(4);

  if (!spr.createSprite(SCREEN_W, SCREEN_H)) {

    Serial.println("ERROR: Sprite allocation failed");

    tft.setTextColor(TFT_RED);
    tft.drawString(
      "SPRITE MEMORY ERROR",
      20, 100, 2
    );

    while (true) {
      delay(1000);
    }
  }

  spr.createPalette(clockPalette, 16);
  paletteRadar = false;

  Serial.printf(
    "After sprite: free=%u largest=%u\n",
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
  );

  // ============================================
  // 6. GENERATE HYPERBOLIC TILES
  // ============================================

  tft.setTextColor(0xBDF7);
  tft.drawString(
    "Building {7,3} tiling...",
    12, 100, 2
  );

  // Reduced tile count to avoid memory exhaustion
  generate73Tiling(250, 6);

  // ============================================
  // 7. REPORT GENERATED LEVELS
  // ============================================

  uint8_t highestLevel = 0;

  uint16_t levelCounts[8] = {0};

  for (const Tile &tile : tiles) {

    if (tile.level > highestLevel) {
      highestLevel = tile.level;
    }

    if (tile.level < 8) {
      levelCounts[tile.level]++;
    }
  }

  Serial.printf(
    "Tiles: %u, highest level: %u\n",
    (unsigned)tiles.size(),
    (unsigned)highestLevel
  );

  for (int i = 0; i <= 6; i++) {

    Serial.printf(
      "Level %d: %u tiles\n",
      i,
      levelCounts[i]
    );
  }

  Serial.printf(
    "After tiling: free=%u largest=%u\n",
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
  );

  // ============================================
  // 8. CONNECT WIFI AND SYNCHRONISE TIME
  // ============================================

  Serial.println("Connecting WiFi...");

  connectWiFiAndSyncTime();

  Serial.printf(
    "After WiFi: free=%u largest=%u\n",
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
  );

  // ============================================
  // 9. CREATE FLIGHT MUTEX
  // ============================================

  flightMutex = xSemaphoreCreateMutex();

  if (!flightMutex) {

    Serial.println("ERROR: Flight mutex creation failed");

  } else {

    // ============================================
    // 10. START OPENSKY RADAR TASK
    // ============================================

    BaseType_t ok = xTaskCreatePinnedToCore(
      radarFetchTask,
      "OpenSky",
      10240,
      nullptr,
      1,
      nullptr,
      0
    );

    if (ok != pdPASS) {

      Serial.println("ERROR: OpenSky task creation failed");

    } else {

      Serial.println("OpenSky radar task started");
    }
  }

  // ============================================
  // 11. INITIALISATION COMPLETE
  // ============================================

  Serial.printf(
    "Setup complete: free=%u largest=%u\n",
    ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
  );

  Serial.println("Clock ready");
}


void loop(){
  static uint32_t lastFrame=0,lastWiFiAttempt=0;
  handleTouch();
  if(WiFi.status()!=WL_CONNECTED && millis()-lastWiFiAttempt>30000){
    lastWiFiAttempt=millis();WiFi.reconnect();
  }
  if(WiFi.status()==WL_CONNECTED && !ntpSynced){
    struct tm ti;if(getLocalTime(&ti,1))ntpSynced=true;
  }
  if(millis()-lastFrame<33)return;
  lastFrame=millis();

    static bool lastRadarMode = false;

    if (radarMode != lastRadarMode) {
        if (radarMode) {
            // Entering Radar Mode: free ~42 KB of tiling memory immediately
            free73Tiling();
            Serial.printf("Entered Radar | free=%u largest=%u\n",
                ESP.getFreeHeap(), heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        } else {
            // Returning to Clock Mode: rebuild tiling
            generate73Tiling(250, 6);
            Serial.printf("Entered Clock | free=%u largest=%u\n",
                ESP.getFreeHeap(), heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
        lastRadarMode = radarMode;
    }


    if (radarMode) {

    static Flight snapshot[MAX_FLIGHTS];
    static char status[48] = "Waiting for OpenSky...";

static int count = 0;
static uint32_t lastUpdate = 0;

    if (flightMutex &&
        xSemaphoreTake(
            flightMutex,
            pdMS_TO_TICKS(5)
        ) == pdTRUE) {

        count = sharedCount;

        memcpy(
            snapshot,
            sharedFlights,
            count * sizeof(Flight)
        );

        renderPreviousCount = previousCount;

        memcpy(
            renderPrevious,
            previousFlights,
            renderPreviousCount * sizeof(Flight)
        );

        renderStartMs = interpolationStartMs;
        renderDurationMs = interpolationDurationMs;
        renderInterpolationReady = interpolationReady;

        snprintf(
            status,
            sizeof(status),
            "%s",
            sharedStatus
        );

        lastUpdate = radarLastUpdateMs;

        xSemaphoreGive(flightMutex);
    }

    bool stale =
        lastUpdate != 0 &&
        (uint32_t)(millis() - lastUpdate) > STALE_MS;

    drawRadar(snapshot, count, status, stale);

} else {

    drawClock();
}

}

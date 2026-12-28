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
const uint16_t clockPalette[16] = {
  0x0000,0x1082,0x0841,0x2124,0x39E7,0xE986,0x268B,0x34DF,
  0xBDF7,0x1949,0x2A0D,0x07F0,0xFFE0,0xFD80,0x8DFF,0x1083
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
struct Tile {Cpx pts[PTS_PER_TILE];uint8_t parity;};
std::vector<Tile> tiles;
void generate73Tiling(int maxTiles=40){
  const int p=7,q=3;
  float cd=(1.0f/tanf(PI/p))*(1.0f/tanf(PI/q));
  float r0=sqrtf((cd-1)/(cd+1));
  struct Node {Cpx v[7];uint8_t parity;};
  Node root;root.parity=0;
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
    Node cur=bfs.front();bfs.pop();Tile t;t.parity=cur.parity;
    int idx=0;
    for(int i=0;i<p;i++){
      Cpx v1=cur.v[i],v2=cur.v[(i+1)%p],loc=mobius(v2,v1);
      for(int s=0;s<3;s++)t.pts[idx++]=invMobius(loc*(s/3.0f),v1);
    }
    tiles.push_back(t);
    for(int i=0;i<p;i++){
      Cpx v1=cur.v[i],v2=cur.v[(i+1)%p];Node nxt;nxt.parity=1-cur.parity;
      float meanR=0;
      for(int j=0;j<p;j++){
        Cpx rv=reflectGeodesic(cur.v[j],v1,v2);
        nxt.v[p-1-j]=rv;meanR+=rv.abs();
      }
      if(meanR/p<0.94f){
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
Flight sharedFlights[MAX_FLIGHTS];
int sharedCount=0;
char sharedStatus[48]="Waiting for OpenSky...";
SemaphoreHandle_t flightMutex=nullptr;
const uint32_t POLL_INTERVAL_MS=60000,STALE_MS=120000;
bool radarMode=false;
char selectedIcao[8]="";
uint32_t radarLastUpdateMs=0;

void latlonToScreen(float lat,float lon,int &x,int &y){
  x=(int)((lon-LON_MIN)/(LON_MAX-LON_MIN)*SCREEN_W);
  y=(int)((LAT_MAX-lat)/(LAT_MAX-LAT_MIN)*(SCREEN_H-20))+20;
}
void interpolatedPosition(const Flight &f,float &lat,float &lon){
  float dt=fminf((uint32_t)(millis()-f.updatedMs)/1000.0f,90.0f);
  float hd=f.heading*PI/180.0f;
  lat=f.lat+f.velocity*cosf(hd)*dt/111320.0f;
  float cosLat=cosf(f.lat*PI/180.0f);
  lon=f.lon+f.velocity*sinf(hd)*dt/(111320.0f*fmaxf(cosLat,0.1f));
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

void radarFetchTask(void *unused){
  uint32_t lastPoll=0;bool first=true;
  for(;;){
    if(WiFi.status()==WL_CONNECTED && (first || millis()-lastPoll>=POLL_INTERVAL_MS)){
      first=false;lastPoll=millis();
      WiFiClientSecure client;client.setInsecure();client.setTimeout(20);
      HTTPClient http;http.setTimeout(20000);http.setConnectTimeout(15000);http.setReuse(false);
      const char* keys[]={"Content-Length","Transfer-Encoding","Content-Type"};
      http.collectHeaders(keys,3);
      const char* url="https://opensky-network.org/api/states/all?lamin=52.30&lamax=53.90&lomin=-2.55&lomax=0.25";
      if(!http.begin(client,url)){
        setRadarStatus("OpenSky connection failed");
      }else{
        http.addHeader("User-Agent","ESP32-CYD-FlightRadar/1.1");
        int code=http.GET();
        Serial.printf("OpenSky HTTP: %d | heap: %u | largest: %u\n",code,
          ESP.getFreeHeap(),heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        if(code==HTTP_CODE_OK){
          HttpStringStream response(16384);
          int result=http.writeToStream(&response);
          // A successful transfer must contain the entire decoded body.
          if(result<0 || response.overflow || response.data.isEmpty() ||
             (size_t)result!=response.data.length()){
            Serial.printf("Incomplete OpenSky response: transfer=%d bytes=%u overflow=%d\n",
              result,(unsigned)response.data.length(),response.overflow);
            setRadarStatus("OpenSky download error");
          }else{
            JsonDocument doc;
            DeserializationError err=deserializeJson(doc,response.data);
            if(err){Serial.printf("JSON error: %s\n",err.c_str());setRadarStatus("JSON parsing error");}
            else{
              JsonArray states=doc["states"].as<JsonArray>();
              if(states.isNull()){
                setRadarStatus("OpenSky invalid JSON");
              }else{
                static Flight incoming[MAX_FLIGHTS];int count=0;
                for(JsonVariant v:states){
                  if(count>=MAX_FLIGHTS)break;
                  JsonArray s=v.as<JsonArray>();
                  if(s.size()<15 || s[5].isNull() || s[6].isNull() || s[8].as<bool>())continue;
                  float lat=s[6].as<float>(),lon=s[5].as<float>();
                  if(!isfinite(lat)||!isfinite(lon)||lat<-90||lat>90||lon<-180||lon>180)continue;
                  Flight &f=incoming[count];memset(&f,0,sizeof(f));
                  const char* icao=s[0].as<const char*>();
                  snprintf(f.icao,sizeof(f.icao),"%s",icao?icao:"");
                  const char* call=s[1].as<const char*>();
                  snprintf(f.callsign,sizeof(f.callsign),"%s",call&&*call?call:f.icao);
                  int n=strlen(f.callsign);
                  while(n>0 && f.callsign[n-1]==' ')f.callsign[--n]=0;
                  const char* country=s[2].as<const char*>();
                  snprintf(f.country,sizeof(f.country),"%s",country?country:"Unknown");
                  const char* squawk=s[14].as<const char*>();
                  snprintf(f.squawk,sizeof(f.squawk),"%s",squawk?squawk:"N/A");
                  f.lon=lon;f.lat=lat;
                  f.altFt=s[7].isNull()?0:(int)(s[7].as<float>()*3.28084f);
                  f.velocity=s[9].isNull()?0:s[9].as<float>();
                  if(!isfinite(f.velocity)||f.velocity<0)f.velocity=0;
                  f.speedKts=(int)(f.velocity*1.94384f);
                  f.heading=s[10].isNull()?0:s[10].as<float>();
                  if(!isfinite(f.heading))f.heading=0;
                  f.verticalFpm=s[11].isNull()?0:(int)(s[11].as<float>()*196.85f);
                  f.updatedMs=millis();count++;
                }
                if(xSemaphoreTake(flightMutex,pdMS_TO_TICKS(200))==pdTRUE){
                  memcpy(sharedFlights,incoming,count*sizeof(Flight));
                  sharedCount=count;radarLastUpdateMs=millis();
                  snprintf(sharedStatus,sizeof(sharedStatus),"LIVE %d planes",count);
                  xSemaphoreGive(flightMutex);
                }
                Serial.printf("States: %u | airborne: %d\n",(unsigned)states.size(),count);
              }
            }
          }
        }else if(code==429)setRadarStatus("OpenSky rate limit (429)");
        else if(code==401)setRadarStatus("OpenSky authentication needed");
        else{
          char msg[48];snprintf(msg,sizeof(msg),"OpenSky HTTP %d",code);
          setRadarStatus(msg);
          if(code<0)Serial.printf("HTTP error: %s\n",http.errorToString(code).c_str());
        }
        http.end();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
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
    float a=(f.heading-90)*PI/180.0f;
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
  for(const Tile &tile:tiles){
    for(int i=0;i<PTS_PER_TILE;i++){
      Cpx zw=invMobius(tile.pts[i],a);
      sx[i]=(int)(CX+zw.r*RADIUS);sy[i]=(int)(CY+zw.i*RADIUS);
    }
    uint8_t fill=tile.parity==0?P_TILE_A:P_TILE_B;
    for(int i=1;i<PTS_PER_TILE-1;i++)spr.fillTriangle(sx[0],sy[0],sx[i],sy[i],sx[i+1],sy[i+1],fill);
    for(int i=0;i<PTS_PER_TILE;i++)spr.drawLine(sx[i],sy[i],sx[(i+1)%PTS_PER_TILE],sy[(i+1)%PTS_PER_TILE],P_EDGE);
  }
  spr.drawCircle(CX,CY,(int)RADIUS,P_BORDER);
  spr.drawCircle(CX,CY,(int)RADIUS+1,P_BORDER);
  spr.setTextDatum(MC_DATUM);spr.setTextColor(P_TEXT);
  for(int h=1;h<=12;h++){
    float ang=h/12.0f*2*PI-PI/2;
    Cpx zw=invMobius(Cpx(.70f*cosf(ang),.70f*sinf(ang)),a);
    spr.drawNumber(h,(int)(CX+zw.r*RADIUS),(int)(CY+zw.i*RADIUS),1-zw.abs2()>.65f?4:2);
  }
  float ha=hour/12*2*PI-PI/2,ma=minute/60*2*PI-PI/2,sa=sec/60*2*PI-PI/2;
  Cpx origin;
  drawThickGeodesic(origin,Cpx(.50f*cosf(ha),.50f*sinf(ha)),a,P_HOUR,9);
  drawThickGeodesic(origin,Cpx(.75f*cosf(ma),.75f*sinf(ma)),a,P_MIN,6);
  drawThickGeodesic(origin,Cpx(.88f*cosf(sa),.88f*sinf(sa)),a,P_SEC,3);
  Cpx piv=invMobius(origin,a);
  spr.fillCircle((int)(CX+piv.r*RADIUS),(int)(CY+piv.i*RADIUS),6,P_TEXT);
  spr.setTextDatum(TL_DATUM);spr.setTextColor(P_TEXT);
  spr.drawString(timeBuf,6,12,4);
  spr.setTextColor(P_BORDER);spr.drawString(autoOrbit?"AUTO":"DRAG",6,52,2);
  spr.drawString("Tap: orbit",6,72,1);spr.drawFastHLine(6,118,64,P_EDGE);
  spr.drawString(BRIGHTNESS_LABELS[brightnessIdx],6,132,2);
  spr.drawString("Tap: dim",6,152,1);
  spr.drawString("Hold: radar",6,222,1);
  spr.pushSprite(0,0);
}

bool wasTouched=false,longHandled=false;
uint32_t touchStart=0;
int touchX=0,touchY=0;
const uint32_t LONG_PRESS_MS=900;
void shortTap(int x,int y){
  if(radarMode){
    static Flight snapshot[MAX_FLIGHTS];int count=0;
    if(flightMutex && xSemaphoreTake(flightMutex,pdMS_TO_TICKS(10))==pdTRUE){
      count=sharedCount;memcpy(snapshot,sharedFlights,count*sizeof(Flight));xSemaphoreGive(flightMutex);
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
void handleTouch(){
  bool touching=ts.touched();
  if(touching){
    TS_Point p=ts.getPoint();
    int x=constrain(map(p.x,200,3800,0,SCREEN_W),0,SCREEN_W-1);
    int y=constrain(map(p.y,240,3800,0,SCREEN_H),0,SCREEN_H-1);
    if(!wasTouched){touchStart=millis();touchX=x;touchY=y;longHandled=false;}
    if(!longHandled && millis()-touchStart>=LONG_PRESS_MS){
      radarMode=!radarMode;selectedIcao[0]=0;longHandled=true;
    }
  }else if(wasTouched && !longHandled && millis()-touchStart>35)shortTap(touchX,touchY);
  wasTouched=touching;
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
void setup(){
  Serial.begin(115200);
  tft.init();tft.invertDisplay(true);tft.setRotation(1);tft.fillScreen(TFT_BLACK);
  ledcAttach(TFT_BL_PIN,5000,8);
  ledcWrite(TFT_BL_PIN,BRIGHTNESS_LEVELS[brightnessIdx]);
  touchSPI.begin(XPT2046_CLK,XPT2046_MISO,XPT2046_MOSI,XPT2046_CS);
  ts.begin(touchSPI);ts.setRotation(1);
  tft.setTextColor(0xBDF7);tft.drawString("Building {7,3} tiling...",12,100,2);
  generate73Tiling(40);
  connectWiFiAndSyncTime();
  spr.setColorDepth(4);
  if(!spr.createSprite(SCREEN_W,SCREEN_H)){
    Serial.println("Sprite allocation failed");while(true)delay(1000);
  }
  spr.createPalette(clockPalette,16);
  paletteRadar=false;
  Serial.printf("After sprite: free=%u largest=%u\n",ESP.getFreeHeap(),
    heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
  flightMutex=xSemaphoreCreateMutex();
  if(flightMutex){
    BaseType_t ok=xTaskCreatePinnedToCore(radarFetchTask,"OpenSky",10240,nullptr,1,nullptr,0);
    if(ok!=pdPASS)Serial.println("OpenSky task creation failed");
  }else Serial.println("Flight mutex creation failed");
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
  if(radarMode){
    static Flight snapshot[MAX_FLIGHTS];static char status[48];
    int count=0;uint32_t lastUpdate=0;
    if(flightMutex && xSemaphoreTake(flightMutex,pdMS_TO_TICKS(5))==pdTRUE){
      count=sharedCount;memcpy(snapshot,sharedFlights,count*sizeof(Flight));
      snprintf(status,sizeof(status),"%s",sharedStatus);
      lastUpdate=radarLastUpdateMs;xSemaphoreGive(flightMutex);
    }
    bool stale=lastUpdate!=0 && (uint32_t)(millis()-lastUpdate)>STALE_MS;
    drawRadar(snapshot,count,status,stale);
  }else drawClock();
}

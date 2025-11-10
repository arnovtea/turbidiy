/*
================================================================================
  TURBIDIY – DIY Turbidity Meter (ESP32, OLED, WiFi AP, Web UI)
  Firmware untuk pendaftaran Hak Cipta (DJKI)
--------------------------------------------------------------------------------
  Hak Cipta © 2025, Novi Arisman / Pusat Riset Budidaya Laut,
  Organisasi Riset Pertanian dan Pangan, BRIN. All rights reserved.
  Kategori: Program Komputer (Firmware/Source Code)
  Deskripsi singkat:
    - ESP32 membuat WiFi Access Point (AP) “TURBIDIY”, Web UI mode terang.
    - READ non-blocking 10 detik, hasil di-HOLD; buzzer beep saat selesai.
    - OLED menampilkan status live/held & indikator “H” saat HOLD.
    - Soft RTC (UTC+8) di-set manual via web; timestamp disimpan.
    - Konversi ADC→NTU berbasis regresi linear (kalibrasi 28 Oct 2025).
  Kalibrasi 28 Oct 2025 (0/100/200/500/1000 NTU, 5× ulangan):
    NTU ≈ (-7.5338 * ADC) + 29776.3035   [optimal ~150–1000 NTU]
--------------------------------------------------------------------------------
  Endpoints HTTP:
    /           : Web UI utama (LIVE/READING/HELD)
    /data.json  : Telemetri JSON (status, RAW, NTU, uptime)
    /settime    : Form set waktu UTC+8
    /applytime  : Terapkan waktu (GET param Y,Mo,D,h,mi,s)
    /startread  : Mulai pengukuran 10s (non-blocking)
    /clear      : Hapus hasil final (kembali ke LIVE)
    /about      : Metadata (JSON) untuk identitas karya
    /license    : Lisensi ringkas (text/plain)
================================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <U8g2lib.h>

// ======================
// METADATA HAK CIPTA
// ======================
const char* APP_NAME             = "TURBIDIY";
const char* APP_TITLE            = "TURBIDIY – DIY Turbidity Meter (Firmware)";
const char* APP_VERSION          = "v1.0.0";
const char* APP_BUILD_DATE       = "2025-10-28";
const char* APP_AUTHOR           = "Novi Arisman";
const char* APP_OWNER            = "Pusat Riset Budidaya Laut, OR Pertanian & Pangan, BRIN";
const char* APP_COPYRIGHT_YEARS  = "2025";
const char* APP_LICENSE_BRIEF    =
  "All rights reserved. Penggunaan, penyalinan, atau distribusi tanpa izin pemegang hak cipta dilarang.";

// ======================
// TIPE WAKTU LOKAL
// ======================
struct LocalTimeParts {
  int Y; int Mo; int D; int h; int mi; int s;
};

// ======================
// OLED DISPLAY (SSD1306 128x64 I2C)
// SDA = 21, SCL = 22 (ESP32 default I2C)
// ======================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(
  U8G2_R0,
  U8X8_PIN_NONE,
  /* clock=*/22,
  /* data=*/21
);

// ======================
// BUZZER
// ======================
const int BUZZER_PIN = 19; // buzzer aktif (+) ke pin ini, (-) ke GND
bool          beepPending = false;
bool          beepActive  = false;
unsigned long beepStart   = 0;
const unsigned long BEEP_DURATION_MS = 100; // ~0.1 detik

// ======================
// SENSOR TURBIDITY
// ======================
const int TURBIDITY_PIN = 34; // ADC input-only
const int NUM_SAMPLES   = 10;

int   rawADC_live   = 0;
float avgADC_live   = 0.0f;
float turbNTU_live  = 0.0f;

int   rawADC_final  = 0;
float avgADC_final  = 0.0f;
float turbNTU_final = 0.0f;

// ======================
// STATE PENGUKURAN
// ======================
bool readingActive   = false;
bool hasMeasurement  = false;
unsigned long readStartTime   = 0;
const unsigned long READ_DURATION_MS = 10000UL;

double        accumADC   = 0.0;
unsigned long accumCount = 0;

long long heldEpochLocal = 0;
bool heldTimeValid = false;

// ======================
// SOFT RTC (UTC+8)
// ======================
const long TZ_OFFSET_SEC = 8L * 3600L; // UTC+8
unsigned long baseMillis = 0;
long long     baseEpochUTC = 0;

// ======================
// UTIL WAKTU
// ======================
bool isLeap(int y){ if(y%400==0) return true; if(y%100==0) return false; return (y%4==0); }
int daysInMonth(int y,int m){
  switch(m){case 1: return 31; case 2: return isLeap(y)?29:28; case 3: return 31; case 4: return 30;
    case 5: return 31; case 6: return 30; case 7: return 31; case 8: return 31; case 9: return 30;
    case 10:return 31; case 11:return 30; case 12:return 31;} return 30;
}
long long localToEpochUTC(int Y,int Mo,int D,int h,int mi,int s){
  long long days=0;
  for(int y=1970;y<Y;y++) days+= isLeap(y)?366:365;
  for(int m=1;m<Mo;m++)   days+= daysInMonth(Y,m);
  days += (D-1);
  long long epochLocal = days*86400LL + h*3600LL + mi*60LL + s;
  return epochLocal - TZ_OFFSET_SEC;
}
LocalTimeParts epochLocalToParts(long long epochLocal){
  LocalTimeParts out;
  if(epochLocal<0) epochLocal=0;
  long long days = epochLocal/86400LL;
  long long rem  = epochLocal%86400LL;
  out.h  = (int)(rem/3600LL); rem%=3600LL;
  out.mi = (int)(rem/60LL);   out.s=(int)(rem%60LL);
  int year=1970;
  while(true){
    long long dY = isLeap(year)?366:365;
    if(days>=dY){ days-=dY; year++; } else break;
  }
  out.Y=year;
  int month=1;
  while(true){
    int dim=daysInMonth(year,month);
    if(days>=dim){ days-=dim; month++; } else break;
  }
  out.Mo=month; out.D=(int)days+1;
  return out;
}
long long nowEpochUTC(){ unsigned long msNow=millis(); unsigned long deltaMs=msNow-baseMillis;
  long long deltaSec=(long long)deltaMs/1000LL; return baseEpochUTC+deltaSec; }
long long nowEpochLocal(){ return nowEpochUTC()+TZ_OFFSET_SEC; }
String formatTimestampLong(long long epochLocal){
  LocalTimeParts p=epochLocalToParts(epochLocal); char buf[32];
  snprintf(buf,sizeof(buf),"%04d-%02d-%02d %02d:%02d:%02d",p.Y,p.Mo,p.D,p.h,p.mi,p.s); return String(buf);
}
String formatTimestampShort(long long epochLocal){
  LocalTimeParts p=epochLocalToParts(epochLocal); char buf[24];
  snprintf(buf,sizeof(buf),"%02d/%02d %02d:%02d:%02d",p.D,p.Mo,p.h,p.mi,p.s); return String(buf);
}

// ======================
// WIFI AP + WEB
// ======================
const char* apSSID     = "TURBIDIY";
const char* apPassword = "12345678";
WebServer server(80);

// ======================
// KALIBRASI ADC -> NTU (Linear, 28 Oct 2025)
// ======================
float adcToNTU(float adc){
  const float A=-7.5338f, B=29776.3035f;
  float ntu=A*adc + B; if(ntu<0.0f) ntu=0.0f; return ntu;
}

// ======================
// SENSOR HELPERS
// ======================
void readTurbidityOnce(int &rawOut, float &avgOut, float &ntuOut){
  long sumADC=0;
  for(int i=0;i<NUM_SAMPLES;i++){
    int r=analogRead(TURBIDITY_PIN);
    sumADC+=r;
    delay(2);
  }
  avgOut=(float)sumADC/(float)NUM_SAMPLES;
  rawOut=(int)avgOut;
  ntuOut=adcToNTU(avgOut);
}
int remainingSeconds(){
  if(!readingActive) return 0;
  unsigned long elapsed=millis()-readStartTime;
  if(elapsed>=READ_DURATION_MS) return 0;
  unsigned long leftMs=READ_DURATION_MS-elapsed;
  return (int)(leftMs/1000UL);
}
void updateMeasurementState(){
  readTurbidityOnce(rawADC_live, avgADC_live, turbNTU_live);
  if(readingActive){
    accumADC+=avgADC_live; accumCount++;
    unsigned long elapsed=millis()-readStartTime;
    if(elapsed>=READ_DURATION_MS){
      if(accumCount>0){
        avgADC_final=accumADC/(double)accumCount;
        rawADC_final=(int)avgADC_final;
        turbNTU_final=adcToNTU(avgADC_final);
      }else{
        avgADC_final=avgADC_live; rawADC_final=rawADC_live; turbNTU_final=adcToNTU(avgADC_final);
      }
      hasMeasurement=true; readingActive=false;
      heldEpochLocal=nowEpochLocal(); heldTimeValid=true;
      beepPending=true;
    }
  }
}

// ======================
// HALAMAN WEB: MAIN (LIGHT THEME)
// ======================
String htmlPageMain(){
  updateMeasurementState();
  long long nowLocal=nowEpochLocal();
  String nowStr=formatTimestampLong(nowLocal);

  String statusText, extraInfo; int showRaw; float showNTU;
  if(readingActive){
    int leftSec=remainingSeconds();
    statusText="READING " + String(leftSec);
    extraInfo="Now: " + nowStr;
    showRaw=rawADC_live; showNTU=turbNTU_live;
  }else if(hasMeasurement){
    statusText="HELD RESULT";
    extraInfo = heldTimeValid ? ("Measured at: " + formatTimestampLong(heldEpochLocal))
                              : "Measured at: (no time)";
    showRaw=rawADC_final; showNTU=turbNTU_final;
  }else{
    statusText="LIVE"; extraInfo="Now: " + nowStr;
    showRaw=rawADC_live; showNTU=turbNTU_live;
  }

  String page=F(
    "<!DOCTYPE html><html><head>"
    "<meta charset='UTF-8'/>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'/>"
    "<title>TURBIDIY</title>"
    "<style>"
    "body{font-family:system-ui,Arial,sans-serif;background:#f5f5f5;color:#222;padding:20px;}"
    ".card{background:#ffffff;padding:16px;border-radius:16px;max-width:360px;margin:auto;"
      "box-shadow:0 10px 30px rgba(0,0,0,0.08);border:1px solid #e0e0e0;color:#222;}"
    "h1{font-size:1.1rem;margin:0 0 12px 0;text-align:center;color:#0066cc;}"
    ".row{display:flex;justify-content:space-between;margin:8px 0;font-size:1rem;}"
    ".label{color:#666;}.val{font-weight:600;color:#000;}"
    ".status{margin-top:12px;text-align:center;font-size:0.9rem;font-weight:600;color:#0066cc;line-height:1.4;}"
    ".btnrow{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin-top:16px;}"
    "a.btn{flex:1 1 auto;text-align:center;text-decoration:none;background:#ffffff;color:#000;"
      "padding:10px 12px;border-radius:10px;font-size:0.9rem;font-weight:600;"
      "box-shadow:0 4px 12px rgba(0,0,0,0.06);border:1px solid #cfcfcf;}"
    "a.btn.dis{opacity:0.4;pointer-events:none;}"
    ".footer{margin-top:16px;font-size:.72rem;text-align:center;color:#888;line-height:1.3;}"
    "</style><meta http-equiv='refresh' content='1'/>"
    "</head><body><div class='card'>"
    "<h1>TURBIDIY</h1>"
  );
  page += "<div class='row'><div class='label'>RAW ADC</div><div class='val'>" + String(showRaw) + "</div></div>";
  page += "<div class='row'><div class='label'>NTU</div><div class='val'>" + String(showNTU, 1) + "</div></div>";
  page += "<div class='row'><div class='label'>Uptime (ms)</div><div class='val'>" + String(millis()) + "</div></div>";
  page += "<div class='status'>Status: " + statusText + "<br/>" + extraInfo + "</div>";
  page += "<div class='btnrow'>";
  if(readingActive){ page += "<a class='btn dis'>READ</a>"; }
  else { page += "<a class='btn' href='/startread'>READ</a>"; }
  if(hasMeasurement && !readingActive){ page += "<a class='btn' href='/clear'>CLEAR</a>"; }
  else { page += "<a class='btn dis'>CLEAR</a>"; }
  page += "<a class='btn' href='/settime'>SET TIME</a>";
  page += "</div>";

  page += "<div class='footer'>"
          "Pusat Riset Budidaya Laut<br/>Organisasi Riset Pertanian & Pangan – BRIN<br/>"
          "Cal: 28 Oct 2025 (ADC→NTU linear, ~150–1000 NTU)<br/>"
          "Firmware: " + String(APP_VERSION) + " · Build: " + String(APP_BUILD_DATE) + "<br/>"
          "&copy; " + String(APP_COPYRIGHT_YEARS) + " " + String(APP_AUTHOR) + " — " + String(APP_OWNER) +
          "</div>";

  page += "</div></body></html>";
  return page;
}

// ======================
// HALAMAN SET TIME
// ======================
String htmlPageSetTime(){
  long long nowLocal=nowEpochLocal();
  LocalTimeParts p=epochLocalToParts(nowLocal);

  String page=F(
    "<!DOCTYPE html><html><head>"
    "<meta charset='UTF-8'/>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'/>"
    "<title>Set Time</title>"
    "<style>"
    "body{font-family:system-ui,Arial,sans-serif;background:#f5f5f5;color:#222;padding:20px;}"
    ".card{background:#ffffff;padding:16px;border-radius:16px;max-width:360px;margin:auto;"
      "box-shadow:0 10px 30px rgba(0,0,0,0.08);border:1px solid #e0e0e0;color:#222;}"
    "h2{margin:0 0 12px 0;text-align:center;color:#0066cc;font-size:1rem;}"
    "label{display:block;margin-top:12px;font-size:0.8rem;color:#0066cc;font-weight:600;}"
    "input{width:100%;padding:8px;border-radius:10px;border:1px solid #bbb;background:#fff;"
      "color:#000;font-size:1rem;box-shadow:0 2px 6px rgba(0,0,0,0.04);}"
    ".btnrow{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin-top:16px;}"
    "button{flex:1 1 auto;text-align:center;background:#ffffff;color:#000;padding:10px 12px;"
      "border-radius:10px;font-size:0.9rem;font-weight:600;border:1px solid #cfcfcf;"
      "box-shadow:0 4px 12px rgba(0,0,0,0.06);}"
    "a{color:#0066cc;text-decoration:none;display:inline-block;margin-top:16px;text-align:center;"
      "width:100%;font-size:0.9rem;font-weight:600;}"
    "</style></head><body><div class='card'>"
    "<h2>Set Time (UTC+8)</h2>"
    "<form action='/applytime' method='GET'>"
  );
  page += "<label>Year</label><input name='Y' type='number' value='" + String(p.Y) + "'/>";
  page += "<label>Month</label><input name='Mo' type='number' value='" + String(p.Mo) + "'/>";
  page += "<label>Day</label><input name='D' type='number' value='" + String(p.D) + "'/>";
  page += "<label>Hour</label><input name='h' type='number' value='" + String(p.h) + "'/>";
  page += "<label>Min</label><input name='mi' type='number' value='" + String(p.mi) + "'/>";
  page += "<label>Sec</label><input name='s' type='number' value='" + String(p.s) + "'/>";
  page += "<div class='btnrow'><button type='submit'>Save Time</button></div></form>";
  page += "<a href='/'>Back</a></div></body></html>";
  return page;
}

// ======================
// JSON & METADATA ENDPOINTS
// ======================
String jsonData(){
  updateMeasurementState();
  long long nowLocal=nowEpochLocal(); String nowStr=formatTimestampLong(nowLocal);
  String st, info; int outRaw; float outNTU;
  if(readingActive){ st="READING"; info="left="+String(remainingSeconds()); outRaw=rawADC_live; outNTU=turbNTU_live; }
  else if(hasMeasurement){ st="HELD"; info= heldTimeValid? ("Measured "+formatTimestampLong(heldEpochLocal)):"Measured (no time)";
    outRaw=rawADC_final; outNTU=turbNTU_final; }
  else { st="LIVE"; info="Now "+nowStr; outRaw=rawADC_live; outNTU=turbNTU_live; }

  String json="{";
  json += "\"app\":\"" + String(APP_NAME) + "\",";
  json += "\"version\":\"" + String(APP_VERSION) + "\",";
  json += "\"build\":\"" + String(APP_BUILD_DATE) + "\",";
  json += "\"status\":\"" + st + "\",";
  json += "\"info\":\"" + info + "\",";
  json += "\"rawADC\":" + String(outRaw) + ",";
  json += "\"ntu\":" + String(outNTU, 2) + ",";
  json += "\"uptime_ms\":" + String(millis());
  json += "}";
  return json;
}
void handleRoot(){ server.send(200,"text/html",htmlPageMain()); }
void handleJSON(){
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",jsonData());
}
void handleStartRead(){
  if(!readingActive){
    readingActive=true; hasMeasurement=false; accumADC=0.0; accumCount=0; readStartTime=millis();
  }
  server.sendHeader("Location","/"); server.send(303,"text/plain","Starting read");
}
void handleClear(){
  hasMeasurement=false; heldTimeValid=false;
  server.sendHeader("Location","/"); server.send(303,"text/plain","Cleared");
}
void handleSetTimePage(){ server.send(200,"text/html",htmlPageSetTime()); }
void handleApplyTime(){
  if(server.hasArg("Y")&&server.hasArg("Mo")&&server.hasArg("D")&&server.hasArg("h")&&server.hasArg("mi")&&server.hasArg("s")){
    int Y=server.arg("Y").toInt(); int Mo=server.arg("Mo").toInt(); int D=server.arg("D").toInt();
    int h=server.arg("h").toInt(); int mi=server.arg("mi").toInt(); int s=server.arg("s").toInt();
    long long newEpochUTC=localToEpochUTC(Y,Mo,D,h,mi,s);
    baseEpochUTC=newEpochUTC; baseMillis=millis();
    server.sendHeader("Location","/"); server.send(303,"text/plain","Time updated"); return;
  }
  server.sendHeader("Location","/settime"); server.send(303,"text/plain","Missing args");
}

// --- ABOUT (metadata JSON) ---
void handleAbout(){
  String j="{";
  j += "\"title\":\"" + String(APP_TITLE) + "\",";
  j += "\"name\":\"" + String(APP_NAME) + "\",";
  j += "\"version\":\"" + String(APP_VERSION) + "\",";
  j += "\"build_date\":\"" + String(APP_BUILD_DATE) + "\",";
  j += "\"author\":\"" + String(APP_AUTHOR) + "\",";
  j += "\"owner\":\"" + String(APP_OWNER) + "\",";
  j += "\"copyright\":\"" + String(APP_COPYRIGHT_YEARS) + "\",";
  j += "\"license\":\"" + String(APP_LICENSE_BRIEF) + "\"}";
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",j);
}
// --- LICENSE (ringkas, text/plain) ---
void handleLicense(){
  String t="TURBIDIY – DIY Turbidity Meter (Firmware)\r\n";
  t += "Version : "; t += APP_VERSION; t += "\r\n";
  t += "Build   : "; t += APP_BUILD_DATE; t += "\r\n";
  t += "Author  : "; t += APP_AUTHOR; t += "\r\n";
  t += "Owner   : "; t += APP_OWNER; t += "\r\n";
  t += "Copyright © "; t += APP_COPYRIGHT_YEARS; t += " "; t += APP_AUTHOR; t += " — "; t += APP_OWNER; t += "\r\n";
  t += "License : "; t += APP_LICENSE_BRIEF; t += "\r\n";
  server.send(200,"text/plain",t);
}

// ======================
// SETUP
// ======================
void setup(){
  Serial.begin(115200);

  // OLED & ADC
  u8g2.begin();
  analogReadResolution(12);
  analogSetPinAttenuation(TURBIDITY_PIN, ADC_11db);

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Waktu awal default (UTC+8) — silakan sesuaikan mendekati tanggal alat dinyalakan
  { int initY=2025,initMo=10,initD=28,initH=0,initMi=0,initS=0;
    baseEpochUTC=localToEpochUTC(initY,initMo,initD,initH,initMi,initS);
    baseMillis=millis();
  }

  // WiFi AP
  WiFi.mode(WIFI_AP);
  bool ap_ok=WiFi.softAP(apSSID, apPassword);
  Serial.println(ap_ok ? "AP OK" : "AP FAIL");
  Serial.print("AP SSID: "); Serial.println(apSSID);
  Serial.print("AP IP  : "); Serial.println(WiFi.softAPIP());

  // Routing HTTP
  server.on("/",          handleRoot);
  server.on("/data.json", handleJSON);
  server.on("/startread", handleStartRead);
  server.on("/clear",     handleClear);
  server.on("/settime",   handleSetTimePage);
  server.on("/applytime", handleApplyTime);
  server.on("/about",     handleAbout);
  server.on("/license",   handleLicense);

  server.begin();
  Serial.println("Web server started.");

  delay(300);
}

// ======================
// LOOP
// ======================
void loop(){
  server.handleClient();
  updateMeasurementState();

  // Buzzer handler
  if(beepPending && !beepActive){
    digitalWrite(BUZZER_PIN, HIGH);
    beepStart=millis(); beepActive=true; beepPending=false;
  }
  if(beepActive && (millis()-beepStart>=BEEP_DURATION_MS)){
    digitalWrite(BUZZER_PIN, LOW);
    beepActive=false;
  }

  // Debug serial ringkas
  if(readingActive){
    Serial.print("[READING "); Serial.print(remainingSeconds()); Serial.print("s] RAW=");
    Serial.print(rawADC_live); Serial.print(" NTU_live="); Serial.println(turbNTU_live,1);
  }else if(hasMeasurement){
    Serial.print("[HELD "); Serial.print(heldTimeValid?formatTimestampLong(heldEpochLocal):"no time");
    Serial.print("] RAW="); Serial.print(rawADC_final); Serial.print(" NTU_final="); Serial.println(turbNTU_final,1);
  }else{
    long long nowLocal=nowEpochLocal();
    Serial.print("[IDLE "); Serial.print(formatTimestampLong(nowLocal)); Serial.print("] RAW=");
    Serial.print(rawADC_live); Serial.print(" NTU_live="); Serial.println(turbNTU_live,1);
  }

  // OLED UI
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0,10,"TURBIDIY");
  u8g2.drawLine(0,12,127,12);

  char line1[32]; char line2[32]; String bottom;
  if(readingActive){
    snprintf(line1,sizeof(line1),"RAW : %4d",rawADC_live);
    snprintf(line2,sizeof(line2),"READ %2d",remainingSeconds());
    bottom=formatTimestampShort(nowEpochLocal());
  }else if(hasMeasurement){
    snprintf(line1,sizeof(line1),"RAW : %4d",rawADC_final);
    snprintf(line2,sizeof(line2),"NTU : %.1f",turbNTU_final);
    bottom = heldTimeValid ? formatTimestampShort(heldEpochLocal) : "HELD no time";
  }else{
    snprintf(line1,sizeof(line1),"RAW : %4d",rawADC_live);
    snprintf(line2,sizeof(line2),"NTU : ---");
    bottom=formatTimestampShort(nowEpochLocal());
  }
  u8g2.setFont(u8g2_font_7x13B_tf);
  u8g2.drawStr(0,28,line1);
  u8g2.drawStr(0,44,line2);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(0,60,bottom.c_str());
  if(hasMeasurement && !readingActive){ u8g2.drawStr(110,60,"H"); }
  u8g2.sendBuffer();

  delay(200);
}

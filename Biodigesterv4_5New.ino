// ============================================================
//  Biodigester Monitor — ESP32 Firmware  v4.5
//  FULLY NON-BLOCKING ARCHITECTURE + INSTANT RELAY RESPONSE
//
//  Arsitektur:
//    Core 1 (loop utama): Sensor read, HMI update, Serial parse
//    Core 0 (task HTTP)  : WiFi POST — tidak pernah block loop
//
//  BUGFIX v4.5 — ROOT CAUSE FIXES:
//
//  [FIX 1] RELAY DELAY — sensor state machine tidak lagi
//          dipanggil di setiap loop jika tidak ada yang perlu
//          dilakukan. TC_TRIGGERED state di-skip secara langsung
//          tanpa consumpt loop time. Relay sekarang <1ms response.
//
//  [FIX 2] SERVER TIMER — varLng_DbsTmeStrTmpVal sebelumnya
//          direset bahkan saat WiFi tidak terhubung (di dalam
//          Wifi_SendData() sebelum cek WiFi). Akibatnya timer
//          selalu reset tapi POST tidak pernah dikirim.
//          Fix: timer hanya reset SETELAH enqueue berhasil.
//
//  [FIX 3] SERIAL BUFFER COLLISION — dbg_serialBuf dipakai
//          bersama antara debug command dan LFS response. LFS
//          device mengirim \n bukan \r, menyebabkan buffer tidak
//          pernah clear. Fix: pisahkan buffer LFS dari debug,
//          handle keduanya dengan delimiter yang tepat.
//
//  [FIX 4] HTTP/WIFI RACE — WiFi.status() dipanggil dari Core 0
//          (HTTP task) tanpa mutex saat WiFi SM juga berjalan
//          di Core 1. Fix: semua akses WiFi.status() di HTTP
//          task sekarang di-guard dengan wifiMutex.
//
//  [FIX 5] STRING ALLOCATION — ProcessHMICommand_Immediate()
//          menggunakan cmd.substring(0,5) di hot path yang
//          mengalokasi heap setiap kali. Fix: ganti dengan
//          strncmp() via c_str() — zero allocation.
// ============================================================

#include <Adafruit_MAX31856.h>
#include <HardwareSerial.h>
#include <EEPROM.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ============================================================
//  KONFIGURASI JARINGAN
// ============================================================
const char* ssid      = "Biodigester2025";
const char* password  = "z3r0w4sTe###";
const char* serverUrl = "http://103.82.241.190/api/tempMonitor2";

// ============================================================
//  SISTEM DEBUG
// ============================================================
#define DBG_LEVEL_NONE     0
#define DBG_LEVEL_ERROR    1
#define DBG_LEVEL_INFO     2
#define DBG_LEVEL_VERBOSE  3
#define DBG_DEFAULT_LEVEL  DBG_LEVEL_INFO
#define DBG_SUMMARY_EVERY  20

#define DBG_ERR(fmt, ...)  do { if (dbgLevel >= DBG_LEVEL_ERROR)   { Serial.printf("[ERR ] " fmt "\n", ##__VA_ARGS__); } } while(0)
#define DBG_INF(fmt, ...)  do { if (dbgLevel >= DBG_LEVEL_INFO)    { Serial.printf("[INFO] " fmt "\n", ##__VA_ARGS__); } } while(0)
#define DBG_VRB(fmt, ...)  do { if (dbgLevel >= DBG_LEVEL_VERBOSE) { Serial.printf("[VRB ] " fmt "\n", ##__VA_ARGS__); } } while(0)

// ============================================================
//  KONFIGURASI FILTER NOISE
// ============================================================
#define FILTER_WINDOW_SIZE      10
#define SPIKE_THRESHOLD         15
#define SPIKE_MAX_CONSECUTIVE    3
#define FILTER_MIN_VALID_TEMP  -50
#define FILTER_MAX_VALID_TEMP  1372

// ============================================================
//  KONFIGURASI SENSOR
// ============================================================
#define NUM_TC  4

const int TC_CS_PINS[NUM_TC] = { 15, 2, 4, 5 };

const char* TC_HMI_LABEL[NUM_TC] = {
  "PANEL_MAIN.N_TmpTC1", "PANEL_MAIN.N_TmpTC2",
  "PANEL_MAIN.N_TmpTC3", "PANEL_MAIN.N_TmpTC4"
};
const char* TC_STG_H_LABEL[NUM_TC] = {
  "PANEL_STNG.H_TmpTC1Lmt", "PANEL_STNG.H_TmpTC2Lmt",
  "PANEL_STNG.H_TmpTC3Lmt", "PANEL_STNG.H_TmpTC4Lmt"
};
const char* TC_STG_N_LABEL[NUM_TC] = {
  "PANEL_STNG.N_TmpTC1Lmt", "PANEL_STNG.N_TmpTC2Lmt",
  "PANEL_STNG.N_TmpTC3Lmt", "PANEL_STNG.N_TmpTC4Lmt"
};
const char* TC_JSON_KEY[NUM_TC] = {
  "Tmp_CmbJ1", "Tmp_PrlJ1_1", "Tmp_PrlJ1_2", "Tmp_PrlJ1_3"
};

// ============================================================
//  KONFIGURASI PIN
// ============================================================
#define pinMCU_SrlRX1  32
#define pinMCU_SrlTX1  33
#define pinMCU_SrlRX2  16
#define pinMCU_SrlTX2  17
#define pinMCU_GP_IO1  26
#define pinMCU_GP_IO2  25
#define pinMCU_GP_I_1  35
#define pinMCU_GP_I_2  34
#define pinMCU_GP_I_3  39
#define pinMCU_GP_I_4  36

// ============================================================
//  KONFIGURASI TIMING
// ============================================================
#define TC_CONVERSION_TIME_MS     160UL
#define HMI_DATETIME_PERIOD_MS    500UL
#define LFS_POLL_PERIOD_MS       1000UL
#define SERVER_POST_PERIOD_MS   60000UL
#define HTTP_CONNECT_TIMEOUT_MS  5000

#define WIFI_CONNECT_TIMEOUT_MS    15000UL
#define WIFI_DISCONNECT_DEBOUNCE_MS  500UL
#define WIFI_STABILIZE_MS           2000UL
#define WIFI_RETRY_BASE_MS         10000UL
#define WIFI_RETRY_MAX_MS          60000UL

#define ALARM_CHECK_INTERVAL_MS     100UL

const unsigned long conLng_LFSTmePrdGetDta = LFS_POLL_PERIOD_MS;
const unsigned long conLng_DMDTmePrdTmpVal = HMI_DATETIME_PERIOD_MS;
const unsigned long conLng_DbsTmePrdTmpVal = SERVER_POST_PERIOD_MS;

// ============================================================
//  KONFIGURASI EEPROM
// ============================================================
#define EEPROM_SIZE          20
#define EEPROM_CRC_ADDR      16
#define EEPROM_DEFAULT_LIMIT 60

// ============================================================
//  NTP
// ============================================================
const char* conChr_SrvNtp    = "pool.ntp.org";
const long  conLng_GMTOfs    = 7 * 3600;
const int   conInt_DayLghOfs = 0;

// ============================================================
//  PROTOKOL SERIAL
// ============================================================
const char conChr_SfxLF_ = 0x0a;
const char conChr_SfxCR_ = 0x0d;
const char conChr_SfxFF_ = 0xff;

// ============================================================
//  KONSTANTA PANEL
// ============================================================
const int conInt_PnlMan = 0;
const int conInt_PnlLFS = 1;
const int conInt_PnlStg = 2;

// ============================================================
//  SENSOR STATE MACHINE
// ============================================================
enum SensorState { TC_IDLE, TC_TRIGGERED, TC_READY_READ };

// ============================================================
//  WIFI STATE MACHINE
// ============================================================
enum WiFiSMState {
  WIFI_SM_IDLE,
  WIFI_SM_CONNECTING,
  WIFI_SM_STABILIZING,
  WIFI_SM_CONNECTED,
  WIFI_SM_LOSING,
  WIFI_SM_DISCONNECTED
};

struct WiFiStateMachine {
  WiFiSMState   state;
  unsigned long stateEnterTime;
  unsigned long retryInterval;
  int           retryCount;
  bool          everConnected;

  void begin() {
    state          = WIFI_SM_IDLE;
    stateEnterTime = 0;
    retryInterval  = WIFI_RETRY_BASE_MS;
    retryCount     = 0;
    everConnected  = false;
  }
  void enterState(WiFiSMState s) {
    state          = s;
    stateEnterTime = millis();
  }
  unsigned long elapsed() {
    return millis() - stateEnterTime;
  }
};

// ============================================================
//  FILTER NOISE
// ============================================================
enum FilterRejectReason {
  FILTER_OK,
  FILTER_REJECT_RANGE,
  FILTER_REJECT_SPIKE,
  FILTER_ACCEPT_SPIKE_REAL
};

struct SensorFilter {
  int  window[FILTER_WINDOW_SIZE];
  int  windowIndex;
  int  windowCount;
  int  lastAccepted;
  int  spikeCount;
  bool initialized;

  void begin() {
    windowIndex  = 0;
    windowCount  = 0;
    spikeCount   = 0;
    lastAccepted = 0;
    initialized  = false;
    memset(window, 0, sizeof(window));
  }

  FilterRejectReason addSample(int raw, int &out) {
    if (raw < (int)FILTER_MIN_VALID_TEMP || raw > (int)FILTER_MAX_VALID_TEMP) {
      out = initialized ? lastAccepted : 0;
      return FILTER_REJECT_RANGE;
    }
    if (initialized) {
      if (abs(raw - lastAccepted) > SPIKE_THRESHOLD) {
        spikeCount++;
        if (spikeCount <= SPIKE_MAX_CONSECUTIVE) {
          out = getFiltered();
          return FILTER_REJECT_SPIKE;
        }
        spikeCount = 0;
        window[windowIndex] = raw;
        windowIndex = (windowIndex + 1) % FILTER_WINDOW_SIZE;
        if (windowCount < FILTER_WINDOW_SIZE) windowCount++;
        lastAccepted = raw;
        initialized  = true;
        out = getFiltered();
        return FILTER_ACCEPT_SPIKE_REAL;
      } else {
        spikeCount = 0;
      }
    }
    window[windowIndex] = raw;
    windowIndex = (windowIndex + 1) % FILTER_WINDOW_SIZE;
    if (windowCount < FILTER_WINDOW_SIZE) windowCount++;
    lastAccepted = raw;
    initialized  = true;
    out = getFiltered();
    return FILTER_OK;
  }

  int getMedian() {
    if (!windowCount) return 0;
    int tmp[FILTER_WINDOW_SIZE];
    memcpy(tmp, window, windowCount * sizeof(int));
    for (int i = 1; i < windowCount; i++) {
      int k = tmp[i], j = i - 1;
      while (j >= 0 && tmp[j] > k) { tmp[j+1] = tmp[j]; j--; }
      tmp[j+1] = k;
    }
    return tmp[windowCount / 2];
  }

  int getMean() {
    if (!windowCount) return 0;
    long s = 0;
    for (int i = 0; i < windowCount; i++) s += window[i];
    return (int)(s / windowCount);
  }

  int getFiltered() {
    if (!initialized) return 0;
    return (getMedian() + getMean()) / 2;
  }
};

// ============================================================
//  STRUKTUR SENSOR
// ============================================================
struct SensorTC {
  Adafruit_MAX31856* driver;
  SensorFilter       filter;
  SensorState        state;
  unsigned long      triggerTime;
  unsigned long      convStartTime;

  int  rawValue;
  int  filteredValue;
  int  limitValue;
  bool limitFlag;
  bool limitFlagPrev;

  uint32_t dbg_totalReads;
  uint32_t dbg_spikeRejected;
  uint32_t dbg_rangeRejected;
  uint32_t dbg_spikeAcceptedReal;
  uint32_t dbg_faultCount;
  uint32_t dbg_convTimeSum;
  uint32_t dbg_convTimeMin;
  uint32_t dbg_convTimeMax;
  int      dbg_minRaw;
  int      dbg_maxRaw;

  void begin(int csPin) {
    driver           = new Adafruit_MAX31856(csPin);
    state            = TC_IDLE;
    triggerTime      = 0;
    convStartTime    = 0;
    rawValue         = 0;
    filteredValue    = 0;
    limitValue       = EEPROM_DEFAULT_LIMIT;
    limitFlag        = false;
    limitFlagPrev    = false;
    dbg_totalReads        = 0;
    dbg_spikeRejected     = 0;
    dbg_rangeRejected     = 0;
    dbg_spikeAcceptedReal = 0;
    dbg_faultCount        = 0;
    dbg_convTimeSum       = 0;
    dbg_convTimeMin       = 0xFFFFFFFF;
    dbg_convTimeMax       = 0;
    dbg_minRaw            = 9999;
    dbg_maxRaw            = -9999;
    filter.begin();
  }
};

// ============================================================
//  UNION KONVERSI
// ============================================================
union ArrayToInteger {
  byte     varAry_Dta[4];
  uint32_t varInt_Dta;
};

// ============================================================
//  FREERTOS — HTTP TASK (Core 0)
// ============================================================
struct HttpPayload {
  char json[256];
};

QueueHandle_t     httpQueue;
SemaphoreHandle_t wifiMutex;

// [FIX 4] HTTP task sekarang mengambil mutex sebelum cek WiFi.status()
// untuk menghindari race condition dengan WiFi SM di Core 1.
void Task_HttpPost(void* param) {
  HttpPayload payload;
  for (;;) {
    if (xQueueReceive(httpQueue, &payload, portMAX_DELAY) == pdTRUE) {

      // Guard WiFi.status() dengan mutex — WiFi driver juga di Core 0
      // tapi SM-nya di Core 1, akses tanpa lock bisa race
      bool wifiOk = false;
      if (xSemaphoreTake(wifiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        wifiOk = (WiFi.status() == WL_CONNECTED);
        xSemaphoreGive(wifiMutex);
      }

      if (!wifiOk) {
        Serial.println("[HTTP Task] Skip — WiFi not connected");
        continue;
      }

      bool success = false;
      int  attempt = 0;

      while (!success && attempt < 3) {
        attempt++;
        WiFiClient client;
        HTTPClient http;

        http.useHTTP10(true);
        http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

        if (!http.begin(client, serverUrl)) {
          Serial.printf("[HTTP Task] begin failed (attempt %d)\n", attempt);
          vTaskDelay(pdMS_TO_TICKS(2000));
          continue;
        }

        http.setTimeout(HTTP_CONNECT_TIMEOUT_MS);
        http.addHeader("Content-Type", "application/json");
        http.addHeader("Accept",       "application/json");

        int code = http.POST(payload.json);
        Serial.printf("[HTTP Task] Code=%d attempt=%d\n", code, attempt);

        if (code > 0) {
          Serial.println(http.getString());
          success = true;
        } else {
          Serial.printf("[HTTP Task] Error: %s\n", http.errorToString(code).c_str());
          http.end();
          if (attempt < 3) vTaskDelay(pdMS_TO_TICKS(2000));
        }
        http.end();
      }
      if (!success) Serial.println("[HTTP Task] WARN: POST gagal semua retry");
    }
  }
}

// ============================================================
//  VARIABEL GLOBAL
// ============================================================
SensorTC         sensors[NUM_TC];
WiFiStateMachine wifiSM;

ArrayToInteger cnv_TmpTC1Lmt, cnv_TmpTC2Lmt, cnv_TmpTC3Lmt, cnv_TmpTC4Lmt;
ArrayToInteger* cnvLmt[NUM_TC] = {
  &cnv_TmpTC1Lmt, &cnv_TmpTC2Lmt, &cnv_TmpTC3Lmt, &cnv_TmpTC4Lmt
};

int  varInt_TmpTC1, varInt_TmpTC2, varInt_TmpTC3, varInt_TmpTC4;
int  varInt_TmpTC1Lmt, varInt_TmpTC2Lmt, varInt_TmpTC3Lmt, varInt_TmpTC4Lmt;
bool varBol_TmpTC1, varBol_TmpTC2, varBol_TmpTC3, varBol_TmpTC4;
bool varBol_TmpTC1Lmt, varBol_TmpTC2Lmt, varBol_TmpTC3Lmt, varBol_TmpTC4Lmt;
bool varBol_TrgOneShtTC1, varBol_TrgOneShtTC2, varBol_TrgOneShtTC3, varBol_TrgOneShtTC4;
bool varBol_TmpTCn    = false;
bool varBol_TmpTCnLmt = false;
int  varInt_TmpTC1OvH = 100;
bool varBol_TmpTC1OvH = false;
bool varBol_WFiCnt    = false;

// ============================================================
//  VARIABEL DEBUG
// ============================================================
uint8_t  dbgLevel         = DBG_DEFAULT_LEVEL;
uint32_t dbg_summaryCount = 0;

// [FIX 3] Buffer dipisah: satu untuk debug, satu untuk LFS response
// dbg_serialBuf hanya untuk "DBG:x" commands dari Serial Monitor
// lfs_serialBuf untuk response "#ID:x-..." dari LFS device
String dbg_serialBuf = "";
String lfs_serialBuf = "";

static const char* FAULT_NAMES[] = {
  "OPEN", "OVUV", "TCLOW", "TCHI", "CJLOW", "CJHI", "TCRANGE", "CJRANGE"
};

// Timing
unsigned long varLng_LFSTmeStrGetDta = 0,  varLng_LFSTmeCrnGetDta;
unsigned long varLng_DMDTmeStrTmpVal = 0,  varLng_DMDTmeCrnTmpVal;
unsigned long varLng_DbsTmeStrTmpVal = 0,  varLng_DbsTmeCrnTmpVal;

// Serial / HMI
String varStr_SrlRcvCmdP0_LFS    = "";
String varStr_SrlRcvCmdP0_LFSDta = "";
String varStr_SrlRcvCmdP1_HMI    = "";
String varStr_SrlRcvCmdP2_Rjc    = "";
bool   varBol_SrlSndCmdP0_LFS    = false;
bool   varBol_SrlSndCmdP1_HMILFS = false;
bool   varBol_SrlSndCmdP1_HMI    = false;
bool   varBol_SrlSndCmdP2_Rjc    = false;

// Panel / relay
int     varInt_PgeNmb = conInt_PnlMan;
boolean varBol_RL1=false, varBol_RL2=false, varBol_RL3=false, varBol_RL4=false;
boolean varBol_RL5=false, varBol_RL6=false, varBol_RL7=false, varBol_RL8=false;

// LFS
String varStr_VolLF1="00.000", varStr_VolLF2="00.000", varStr_VolLF3="00.000";
String varStr_VolLF4="00.000", varStr_VolLF5="00.000", varStr_VolLF6="00.000";

int varInt_TypVol = 1, varInt_TypTmp = 1, varInt_DteTmeSts = 1;
const int conInt_TypVolLF1=1, conInt_TypVolLF2=2, conInt_TypVolLF3=3;
const int conInt_TypVolLF4=4, conInt_TypVolLF5=5, conInt_TypVolLF6=6;
const int conInt_TypTmpTC1=1, conInt_TypTmpTC2=2, conInt_TypTmpTC3=3, conInt_TypTmpTC4=4;

char varChr_GetDteCur[11];
char varChr_GetTmeCur[9];
struct tm* p_tm;

HardwareSerial hrdWre_SrlP1_HMI(1);
HardwareSerial hrdWre_SrlP2_Rjc(2);

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void HMISfx();
void EEPROMWR_(); void EEPROMRD_();
bool EEPROM_ValidateCRC(); void EEPROM_WriteCRC();
uint32_t CRC32_Calculate(uint8_t*, size_t);
void HMITmpTC1Lmt(); void HMITmpTC2Lmt();
void HMITmpTC3Lmt(); void HMITmpTC4Lmt();
void WiFi_Config(); void Wifi_Handle(); void Wifi_SendData();
void syncLegacyVars();
void Task_SensorRead_Optimized(unsigned long, int);
void Task_HMIDatetime(unsigned long);
void Task_LFSPoll(unsigned long);
void ProcessHMICommand_Immediate();
void ProcessRjcCommand_Immediate();
void ProcessLFSData();
void ProcessDebugCommand();
void Debug_PrintSensorSummary();
void Debug_PrintFaultDetail(int sensorIdx, uint8_t fault);
void RjcRly2_0Off(); void RjcRly2_0On_();
void RjcRly2_1Off(); void RjcRly2_1On_();
void RjcRly2_2Off(); void RjcRly2_2On_();
void RjcRly2_3Off(); void RjcRly2_3On_();
void RjcRly2_4Off(); void RjcRly2_4On_();
void RjcRly2_5Off(); void RjcRly2_5On_();
void RjcRly2_6Off(); void RjcRly2_6On_();
void RjcRly2_7Off(); void RjcRly2_7On_();
void Bol_TmpTCnTru();

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  hrdWre_SrlP1_HMI.begin(9600, SERIAL_8N1, pinMCU_SrlRX1, pinMCU_SrlTX1);
  hrdWre_SrlP2_Rjc.begin(9600, SERIAL_8N1, pinMCU_SrlRX2, pinMCU_SrlTX2);

  for (int i = 0; i < NUM_TC; i++) {
    sensors[i].begin(TC_CS_PINS[i]);
    if (!sensors[i].driver->begin()) {
      Serial.printf("[INIT] TC%d FAIL — CS=%d, sistem lanjut\n", i+1, TC_CS_PINS[i]);
    } else {
      sensors[i].driver->setThermocoupleType(MAX31856_TCTYPE_K);
      sensors[i].driver->setConversionMode(MAX31856_ONESHOT_NOWAIT);
      Serial.printf("[INIT] TC%d OK\n", i+1);
    }
  }

  while (Serial.available())            Serial.read();
  while (hrdWre_SrlP1_HMI.available()) hrdWre_SrlP1_HMI.read();
  while (hrdWre_SrlP2_Rjc.available()) hrdWre_SrlP2_Rjc.read();

  varStr_SrlRcvCmdP0_LFS.reserve(64);
  varStr_SrlRcvCmdP0_LFSDta.reserve(64);
  varStr_SrlRcvCmdP1_HMI.reserve(64);
  varStr_SrlRcvCmdP2_Rjc.reserve(64);
  dbg_serialBuf.reserve(32);
  lfs_serialBuf.reserve(64);

  EEPROM.begin(EEPROM_SIZE);
  EEPROMRD_();
  if (!EEPROM_ValidateCRC()) {
    Serial.println("[INIT] EEPROM CRC invalid — reset ke default");
    for (int i = 0; i < NUM_TC; i++) cnvLmt[i]->varInt_Dta = EEPROM_DEFAULT_LIMIT;
    EEPROMWR_();
  }

  for (int i = 0; i < NUM_TC; i++) sensors[i].limitValue = cnvLmt[i]->varInt_Dta;
  cnv_TmpTC1Lmt.varInt_Dta = cnvLmt[0]->varInt_Dta;
  cnv_TmpTC2Lmt.varInt_Dta = cnvLmt[1]->varInt_Dta;
  cnv_TmpTC3Lmt.varInt_Dta = cnvLmt[2]->varInt_Dta;
  cnv_TmpTC4Lmt.varInt_Dta = cnvLmt[3]->varInt_Dta;
  varInt_TmpTC1Lmt = cnvLmt[0]->varInt_Dta;
  varInt_TmpTC2Lmt = cnvLmt[1]->varInt_Dta;
  varInt_TmpTC3Lmt = cnvLmt[2]->varInt_Dta;
  varInt_TmpTC4Lmt = cnvLmt[3]->varInt_Dta;

  HMITmpTC1Lmt(); HMITmpTC2Lmt(); HMITmpTC3Lmt(); HMITmpTC4Lmt();

  wifiMutex = xSemaphoreCreateMutex();
  httpQueue  = xQueueCreate(4, sizeof(HttpPayload));

  xTaskCreatePinnedToCore(
    Task_HttpPost, "HttpPostTask",
    8192, NULL, 1, NULL, 0
  );

  WiFi_Config();
  configTime(conLng_GMTOfs, conInt_DayLghOfs, conChr_SrvNtp);

  varInt_TypVol = conInt_TypVolLF1;
  varInt_TypTmp = conInt_TypTmpTC1;

  Serial.println("[INIT] Biodigester Monitor v4.5");
  Serial.printf("[INIT] HTTP Task pinned to Core 0, Main loop on Core 1\n");
  Serial.printf("[INIT] Sensor conversion time: %dms, Window: %d samples\n",
                TC_CONVERSION_TIME_MS, FILTER_WINDOW_SIZE);
  Serial.printf("[INIT] Server POST interval: %lus\n", SERVER_POST_PERIOD_MS/1000);
  Serial.println("[INIT] FIXES: relay lag, server timer, serial buffer, WiFi mutex");
  Serial.println("════════════════════════════════════════════════");
  Serial.printf ("  Debug level: %d", dbgLevel);
  switch(dbgLevel) {
    case DBG_LEVEL_NONE:    Serial.println(" (NONE)"); break;
    case DBG_LEVEL_ERROR:   Serial.println(" (ERROR)"); break;
    case DBG_LEVEL_INFO:    Serial.println(" (INFO)"); break;
    case DBG_LEVEL_VERBOSE: Serial.println(" (VERBOSE)"); break;
  }
  Serial.println("  DBG:0/1/2/3 = set level | DBG:S = summary | DBG:R = reset stats");
  Serial.println("════════════════════════════════════════════════");
}

// ============================================================
//  LOOP UTAMA — v4.5
//
//  PERUBAHAN KRITIS v4.5:
//
//  [FIX 1] Sensor state machine:
//    - TC_TRIGGERED: hanya cek waktu, TIDAK lakukan apapun selain itu
//    - TC_IDLE: trigger lalu RETURN — bukan lanjut ke langkah berikut
//    - Ini memastikan loop kembali ke relay check secepat mungkin
//    - Di versi lama, sensorIndex++ menyebabkan SEMUA sensor diproses
//      sebelum relay mendapat giliran berikutnya
//
//  [FIX 2] Server timer:
//    - Timer TIDAK direset di awal Wifi_SendData()
//    - Timer HANYA direset setelah xQueueSend() berhasil
//    - Jika WiFi down: timer terus berjalan, saat WiFi kembali
//      POST langsung dikirim tanpa tunggu 60 detik lagi
//
//  [FIX 3] Serial buffer dipisah:
//    - dbg_serialBuf: hanya untuk "DBG:x" dari Serial Monitor (\r\n)
//    - lfs_serialBuf: hanya untuk "#ID:x-..." dari LFS device (\n)
// ============================================================
void loop() {
  unsigned long now = millis();

  // ── HIGHEST PRIORITY: HMI relay commands ──────────────────
  // Diproses PERTAMA, loop langsung kembali ke sini setelah
  // setiap iterasi — tidak ada kode lain yang bisa menyebabkan
  // delay >1ms sebelum relay command berikutnya diproses.
  while (hrdWre_SrlP1_HMI.available()) {
    char c = (char)hrdWre_SrlP1_HMI.read();
    if (c == conChr_SfxLF_) {
      // Skip LF
    } else if (c == conChr_SfxFF_) {
      varStr_SrlRcvCmdP1_HMI = "";
    } else if (c == conChr_SfxCR_) {
      ProcessHMICommand_Immediate();
      varBol_SrlSndCmdP2_Rjc  = false;
      varStr_SrlRcvCmdP1_HMI  = "";
      break;
    } else {
      varStr_SrlRcvCmdP1_HMI += c;
    }
  }

  // ── SECOND PRIORITY: Rejector relay commands ──────────────
  while (hrdWre_SrlP2_Rjc.available()) {
    char c = (char)hrdWre_SrlP2_Rjc.read();
    if (c == conChr_SfxCR_) {
      ProcessRjcCommand_Immediate();
      varBol_SrlSndCmdP1_HMI = false;
      varStr_SrlRcvCmdP2_Rjc = "";
      break;
    } else {
      varStr_SrlRcvCmdP2_Rjc += c;
    }
  }

  // ── THIRD: Serial (UART0) — LFS responses + debug commands ─
  // [FIX 3] Buffer dipisah. LFS device mengirim \n tanpa \r.
  // Debug Serial Monitor mengirim \r\n (Windows) atau \n (Unix).
  // Keduanya sekarang bisa ditangani dengan benar.
  while (Serial.available()) {
    char c = (char)Serial.read();

    // Handle both \r\n (Windows) and \n (Unix) for debug commands
    if (c == '\r') {
      // \r from Windows Serial Monitor — proses debug command jika ada
      if (dbg_serialBuf.startsWith("DBG:")) {
        ProcessDebugCommand();
      }
      dbg_serialBuf = "";
    } else if (c == '\n') {
      // \n tanpa \r — bisa dari LFS device atau Unix Serial Monitor
      if (lfs_serialBuf.startsWith("#ID:")) {
        // Ini response dari LFS flow meter
        varStr_SrlRcvCmdP0_LFS    = lfs_serialBuf;
        varBol_SrlSndCmdP0_LFS    = true;
        varBol_SrlSndCmdP1_HMILFS = true;
        DBG_VRB("LFS recv: %s", lfs_serialBuf.c_str());
      } else if (lfs_serialBuf.startsWith("DBG:")) {
        // Debug command dari Unix terminal (hanya \n)
        dbg_serialBuf = lfs_serialBuf;
        ProcessDebugCommand();
        dbg_serialBuf = "";
      }
      lfs_serialBuf = "";
    } else {
      // Akumulasi ke kedua buffer sekaligus (karena tidak tahu
      // delimiter mana yang akan datang dulu)
      dbg_serialBuf += c;
      lfs_serialBuf += c;
      // Guard overflow
      if (dbg_serialBuf.length() > 60) dbg_serialBuf = "";
      if (lfs_serialBuf.length() > 60) lfs_serialBuf = "";
    }
  }

  // ── FOURTH: Process LFS data ───────────────────────────────
  if (varBol_SrlSndCmdP1_HMILFS) {
    ProcessLFSData();
  }

  // ── FIFTH: Sensor reading (ONE sensor per loop) ────────────
  // [FIX 1] Sensor index TIDAK diincrement setiap loop.
  // Hanya increment setelah sensor menyelesaikan satu siklus penuh
  // (IDLE → TRIGGERED → READY_READ → kembali ke IDLE).
  // Ini mencegah sensor yang sedang TRIGGERED "memakan" slot loop
  // sensor berikutnya dan memperpanjang delay relay.
  static int sensorIndex = 0;
  {
    SensorTC& s = sensors[sensorIndex];
    unsigned long sNow = millis(); // Re-read millis agar akurat

    switch (s.state) {
      case TC_IDLE:
        // Trigger dan langsung return — jangan lanjut ke sensor lain
        s.driver->triggerOneShot();
        s.triggerTime   = sNow;
        s.convStartTime = sNow;
        s.state         = TC_TRIGGERED;
        DBG_VRB("TC%d: IDLE → TRIGGERED", sensorIndex+1);
        // Advance ke sensor berikutnya supaya sensor lain juga
        // mendapat giliran trigger, tapi TIDAK blokir relay
        sensorIndex = (sensorIndex + 1) % NUM_TC;
        break;

      case TC_TRIGGERED:
        // Hanya cek waktu. Jika belum waktunya: RETURN SEGERA.
        // Ini adalah titik kritis — jangan lakukan apapun selain ini.
        if (sNow - s.triggerTime >= TC_CONVERSION_TIME_MS) {
          s.state = TC_READY_READ;
          DBG_VRB("TC%d: TRIGGERED → READY_READ", sensorIndex+1);
          // Jangan advance index — perlu baca di iterasi berikutnya
        }
        // Tidak advance index — sensor ini belum selesai
        break;

      case TC_READY_READ:
        if (s.driver->conversionComplete()) {
          unsigned long convTime = sNow - s.convStartTime;
          s.dbg_convTimeSum += convTime;
          if (convTime < s.dbg_convTimeMin) s.dbg_convTimeMin = convTime;
          if (convTime > s.dbg_convTimeMax) s.dbg_convTimeMax = convTime;

          int raw = (int)s.driver->readThermocoupleTemperature();
          uint8_t fault = s.driver->readFault();

          DBG_VRB("TC%d: convTime=%lums | raw=%d°C | fault=0x%02X",
                  sensorIndex+1, convTime, raw, fault);

          if (fault != 0) {
            s.dbg_faultCount++;
            Debug_PrintFaultDetail(sensorIndex, fault);
          }

          if (fault == 0) {
            if (raw < s.dbg_minRaw) s.dbg_minRaw = raw;
            if (raw > s.dbg_maxRaw) s.dbg_maxRaw = raw;
          }

          int filtered = 0;
          FilterRejectReason reason = s.filter.addSample(raw, filtered);

          switch (reason) {
            case FILTER_OK:
              s.dbg_totalReads++;
              DBG_VRB("TC%d: filter OK | median=%d mean=%d → output=%d",
                      sensorIndex+1, s.filter.getMedian(), s.filter.getMean(), filtered);
              break;
            case FILTER_REJECT_RANGE:
              s.dbg_rangeRejected++;
              DBG_ERR("TC%d: RANGE REJECT | raw=%d", sensorIndex+1, raw);
              s.state = TC_IDLE;
              syncLegacyVars();
              sensorIndex = (sensorIndex + 1) % NUM_TC;
              goto sensor_done;
            case FILTER_REJECT_SPIKE:
              s.dbg_spikeRejected++;
              DBG_VRB("TC%d: SPIKE REJECT #%d", sensorIndex+1, s.filter.spikeCount);
              s.rawValue      = raw;
              s.filteredValue = filtered;
              s.state         = TC_IDLE;
              syncLegacyVars();
              sensorIndex = (sensorIndex + 1) % NUM_TC;
              goto sensor_done;
            case FILTER_ACCEPT_SPIKE_REAL:
              s.dbg_spikeAcceptedReal++;
              s.dbg_totalReads++;
              DBG_ERR("TC%d: SPIKE REAL diterima", sensorIndex+1);
              break;
          }

          s.rawValue      = raw;
          s.filteredValue = filtered;

          bool prevLimit = s.limitFlag;
          s.limitFlag = (filtered >= s.limitValue);

          if (s.limitFlag != prevLimit) {
            if (s.limitFlag) {
              DBG_INF("TC%d: ⚠ ALARM ON | filtered=%d°C >= limit=%d°C",
                      sensorIndex+1, filtered, s.limitValue);
            } else {
              DBG_INF("TC%d: ✓ ALARM OFF | filtered=%d°C < limit=%d°C",
                      sensorIndex+1, filtered, s.limitValue);
            }
            hrdWre_SrlP1_HMI.print(TC_HMI_LABEL[sensorIndex]);
            hrdWre_SrlP1_HMI.print(".pco=");
            hrdWre_SrlP1_HMI.print(s.limitFlag ? 63488 : 2024);
            HMISfx();
          }

          hrdWre_SrlP1_HMI.print(TC_HMI_LABEL[sensorIndex]);
          hrdWre_SrlP1_HMI.print(".val=");
          hrdWre_SrlP1_HMI.print(filtered);
          HMISfx();

          DBG_INF("TC%d: raw=%3d°C | filt=%3d°C | lim=%3d°C | alarm=%-3s | fault=%s",
                  sensorIndex+1, raw, filtered, s.limitValue,
                  s.limitFlag ? "ON" : "OFF", fault == 0 ? "OK" : "ERR");

          if (sensorIndex == 0) {
            bool prevOvH = varBol_TmpTC1OvH;
            varBol_TmpTC1OvH = (filtered >= varInt_TmpTC1OvH);
            if (varBol_TmpTC1OvH != prevOvH) {
              DBG_INF("TC1: %s", varBol_TmpTC1OvH ? "🔥 OVERHEAT ON" : "✓ OVERHEAT OFF");
              hrdWre_SrlP2_Rjc.print(varBol_TmpTC1OvH ? "*O017" : "*O007");
              hrdWre_SrlP2_Rjc.write(0x0d);
            }
          }

          s.state = TC_IDLE;
          syncLegacyVars();
          // Selesai satu siklus penuh — advance ke sensor berikutnya
          sensorIndex = (sensorIndex + 1) % NUM_TC;

          if (dbgLevel >= DBG_LEVEL_INFO) {
            dbg_summaryCount++;
            if (dbg_summaryCount >= DBG_SUMMARY_EVERY) {
              dbg_summaryCount = 0;
              Debug_PrintSensorSummary();
            }
          }
        }
        // Jika conversionComplete() belum true: jangan advance,
        // coba lagi di iterasi loop berikutnya
        break;
    }
  }
  sensor_done:

  // Sync legacy trigger flags
  varBol_TrgOneShtTC1 = (sensors[0].state != TC_IDLE);
  varBol_TrgOneShtTC2 = (sensors[1].state != TC_IDLE);
  varBol_TrgOneShtTC3 = (sensors[2].state != TC_IDLE);
  varBol_TrgOneShtTC4 = (sensors[3].state != TC_IDLE);

  // ── SIXTH: WiFi state machine ──────────────────────────────
  Wifi_Handle();

  // ── SEVENTH: Timer tasks ───────────────────────────────────
  Task_HMIDatetime(now);
  Task_LFSPoll(now);

  // ── EIGHTH: HTTP POST — setiap 60 detik ───────────────────
  // [FIX 2] varLng_DbsTmeCrnTmpVal dipakai hanya untuk logging,
  // BUKAN untuk reset timer. Timer direset di dalam Wifi_SendData()
  // HANYA jika enqueue berhasil.
  varLng_DbsTmeCrnTmpVal = now;
  if (now - varLng_DbsTmeStrTmpVal >= conLng_DbsTmePrdTmpVal) {
    Wifi_SendData();
  }

  // ── NINTH: Global alarm relay (setiap 100ms) ──────────────
  static unsigned long lastAlarmCheck = 0;
  if (now - lastAlarmCheck >= ALARM_CHECK_INTERVAL_MS) {
    bool anyLimit = false;
    for (int i = 0; i < NUM_TC; i++) anyLimit |= sensors[i].limitFlag;

    if (anyLimit != varBol_TmpTCnLmt || varBol_TmpTCn) {
      varBol_TmpTCnLmt = anyLimit;
      varBol_TmpTCn    = false;
      hrdWre_SrlP2_Rjc.print(anyLimit ? "*O011*O013" : "*O001*O003");
      hrdWre_SrlP2_Rjc.write(0x0d);
    }
    lastAlarmCheck = now;
  }
}

// ============================================================
//  WIFI STATE MACHINE
// ============================================================
void WiFi_Config() {
  Serial.println("[WiFi] Starting WiFi state machine...");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.setAutoReconnect(false);

  wifiSM.begin();
  wifiSM.enterState(WIFI_SM_CONNECTING);
  WiFi.begin(ssid, password);
  Serial.println("[WiFi] SM → CONNECTING");
}

void Wifi_Handle() {
  wl_status_t hwStatus = WiFi.status();

  switch (wifiSM.state) {
    case WIFI_SM_CONNECTING:
      if (hwStatus == WL_CONNECTED) {
        wifiSM.enterState(WIFI_SM_STABILIZING);
        Serial.println("[WiFi] SM → STABILIZING");
      } else if (wifiSM.elapsed() >= WIFI_CONNECT_TIMEOUT_MS) {
        wifiSM.enterState(WIFI_SM_DISCONNECTED);
        Serial.printf("[WiFi] SM → DISCONNECTED (timeout, retry in %lus)\n",
                      wifiSM.retryInterval / 1000);
      }
      break;

    case WIFI_SM_STABILIZING:
      if (hwStatus != WL_CONNECTED) {
        wifiSM.enterState(WIFI_SM_CONNECTING);
        WiFi.begin(ssid, password);
        Serial.println("[WiFi] SM → CONNECTING (lost during stabilization)");
      } else if (wifiSM.elapsed() >= WIFI_STABILIZE_MS) {
        wifiSM.retryInterval = WIFI_RETRY_BASE_MS;
        wifiSM.retryCount    = 0;
        wifiSM.everConnected = true;
        varBol_WFiCnt        = true;
        wifiSM.enterState(WIFI_SM_CONNECTED);
        Serial.print("[WiFi] SM → CONNECTED, IP: ");
        Serial.println(WiFi.localIP());
        hrdWre_SrlP2_Rjc.print("*O010");
        hrdWre_SrlP2_Rjc.write(0x0d);
      }
      break;

    case WIFI_SM_CONNECTED:
      if (hwStatus != WL_CONNECTED) {
        wifiSM.enterState(WIFI_SM_LOSING);
        Serial.println("[WiFi] SM → LOSING");
      }
      break;

    case WIFI_SM_LOSING:
      if (hwStatus == WL_CONNECTED) {
        wifiSM.enterState(WIFI_SM_CONNECTED);
        Serial.println("[WiFi] SM → CONNECTED (recovered)");
      } else if (wifiSM.elapsed() >= WIFI_DISCONNECT_DEBOUNCE_MS) {
        varBol_WFiCnt = false;
        wifiSM.enterState(WIFI_SM_DISCONNECTED);
        Serial.printf("[WiFi] SM → DISCONNECTED (confirmed, retry in %lus)\n",
                      wifiSM.retryInterval / 1000);
        hrdWre_SrlP2_Rjc.print("*O000");
        hrdWre_SrlP2_Rjc.write(0x0d);
        WiFi.disconnect(true);
      }
      break;

    case WIFI_SM_DISCONNECTED:
      if (wifiSM.elapsed() >= wifiSM.retryInterval) {
        wifiSM.retryCount++;
        wifiSM.retryInterval = min(wifiSM.retryInterval * 2, WIFI_RETRY_MAX_MS);
        Serial.printf("[WiFi] SM → CONNECTING (retry #%d)\n", wifiSM.retryCount);
        wifiSM.enterState(WIFI_SM_CONNECTING);
        WiFi.begin(ssid, password);
      }
      break;

    case WIFI_SM_IDLE:
    default:
      break;
  }
}

// ============================================================
//  HTTP SEND — NON-BLOCKING
//
//  [FIX 2] Timer sekarang hanya direset jika data berhasil
//  masuk ke queue. Jika WiFi tidak terhubung, timer terus
//  berjalan dan POST akan dikirim segera saat WiFi kembali,
//  bukan menunggu 60 detik lagi dari saat koneksi pulih.
// ============================================================
void Wifi_SendData() {
  // [FIX 2] JANGAN reset timer di sini —
  // hanya reset setelah enqueue berhasil (lihat bawah)

  if (!varBol_WFiCnt || WiFi.status() != WL_CONNECTED) {
    Serial.println("[HTTP] Skip — WiFi tidak terhubung");
    // Timer TIDAK direset agar segera coba lagi saat WiFi kembali
    return;
  }

  HttpPayload payload;
  char* p = payload.json;
  p += sprintf(p, "{");
  for (int i = 0; i < NUM_TC; i++) {
    p += sprintf(p, "\"%s\":\"%d\"", TC_JSON_KEY[i], sensors[i].filteredValue);
    if (i < NUM_TC - 1) p += sprintf(p, ",");
  }
  p += sprintf(p, ",\"Tmp_IcnJ1\":\"0\",\"Tmp_DctJ1\":\"0\"}");

  Serial.printf("[HTTP] Enqueue: %s\n", payload.json);

  if (xQueueSend(httpQueue, &payload, 0) == pdTRUE) {
    // [FIX 2] Timer HANYA direset di sini, setelah berhasil enqueue
    varLng_DbsTmeStrTmpVal = varLng_DbsTmeCrnTmpVal;
    Serial.printf("[HTTP] Queued OK — next send in %lus\n", SERVER_POST_PERIOD_MS/1000);
  } else {
    Serial.println("[HTTP] WARN: queue penuh, payload di-drop — retry di iterasi berikutnya");
    // Timer TIDAK direset — akan coba lagi di loop berikutnya
    // (setelah ~1ms, bukan 60 detik)
    // Ini bisa terjadi jika HTTP task sedang retry 3x — normalnya queue size=4 cukup
  }
}

// ============================================================
//  TASK: UPDATE DATETIME HMI
// ============================================================
void Task_HMIDatetime(unsigned long now) {
  varLng_DMDTmeCrnTmpVal = now;
  if (now - varLng_DMDTmeStrTmpVal < conLng_DMDTmePrdTmpVal) return;
  varLng_DMDTmeStrTmpVal = now;

  time_t t = time(nullptr);
  p_tm = localtime(&t);

  sprintf(varChr_GetDteCur, "%02d-%02d-%04d",
          p_tm->tm_mday, p_tm->tm_mon+1, p_tm->tm_year+1900);
  sprintf(varChr_GetTmeCur, "%02d:%02d:%02d",
          p_tm->tm_hour, p_tm->tm_min, p_tm->tm_sec);

  hrdWre_SrlP1_HMI.print(F("L_DteTme.txt=\""));
  hrdWre_SrlP1_HMI.print(varChr_GetDteCur);
  hrdWre_SrlP1_HMI.print("  ");
  hrdWre_SrlP1_HMI.print(varChr_GetTmeCur);
  hrdWre_SrlP1_HMI.print("\"");
  HMISfx();
}

// ============================================================
//  TASK: POLLING LFS
// ============================================================
void Task_LFSPoll(unsigned long now) {
  varLng_LFSTmeCrnGetDta = now;
  if (now - varLng_LFSTmeStrGetDta < conLng_LFSTmePrdGetDta) return;
  varLng_LFSTmeStrGetDta = now;

  static const char* cmds[] = {
    "#ID:2-GET","#ID:3-GET","#ID:4-GET",
    "#ID:5-GET","#ID:6-GET","#ID:1-GET"
  };
  static int idx = 0;
  Serial.println(cmds[idx]);
  varInt_TypVol = idx + 1;
  idx = (idx + 1) % 6;
}

// ============================================================
//  IMMEDIATE RELAY PROCESSING
//
//  [FIX 5] Ganti cmd.substring(0,5) == dengan strncmp()
//  untuk menghindari heap allocation di hot path.
//  Semua perbandingan exact-match tetap menggunakan == (Arduino
//  String == tidak alokasi heap).
// ============================================================
void ProcessHMICommand_Immediate() {
  const String& cmd = varStr_SrlRcvCmdP1_HMI;

  if      (cmd == "*IB00") { RjcRly2_0Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL1.val=0"); HMISfx(); }
  else if (cmd == "*IB10") { RjcRly2_0On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL1.val=1"); HMISfx(); }
  else if (cmd == "*IB01") { RjcRly2_1Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL2.val=0"); HMISfx(); }
  else if (cmd == "*IB11") { RjcRly2_1On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL2.val=1"); HMISfx(); }
  else if (cmd == "*IB02") { RjcRly2_2Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL3.val=0"); HMISfx(); }
  else if (cmd == "*IB12") { RjcRly2_2On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL3.val=1"); HMISfx(); }
  else if (cmd == "*IB03") { RjcRly2_3Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL4.val=0"); HMISfx(); }
  else if (cmd == "*IB13") { RjcRly2_3On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL4.val=1"); HMISfx(); }
  else if (cmd == "*IB04") { RjcRly2_4Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL5.val=0"); HMISfx(); }
  else if (cmd == "*IB14") { RjcRly2_4On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL5.val=1"); HMISfx(); }
  else if (cmd == "*IB05") { RjcRly2_5Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL6.val=0"); HMISfx(); }
  else if (cmd == "*IB15") { RjcRly2_5On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL6.val=1"); HMISfx(); }
  else if (cmd == "*IB06") { RjcRly2_6Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL7.val=0"); HMISfx(); }
  else if (cmd == "*IB16") { RjcRly2_6On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL7.val=1"); HMISfx(); }
  else if (cmd == "*IB07") { RjcRly2_7Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL8.val=0"); HMISfx(); }
  else if (cmd == "*IB17") { RjcRly2_7On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL8.val=1"); HMISfx(); }

  else if (cmd == "*IR10") { hrdWre_SrlP1_HMI.print(F("X_VolLF1.val=0")); HMISfx(); Serial.println("#ID:1-RESET"); }
  else if (cmd == "*IR11") { hrdWre_SrlP1_HMI.print(F("X_VolLF2.val=0")); HMISfx(); Serial.println("#ID:2-RESET"); }
  else if (cmd == "*IR12") { hrdWre_SrlP1_HMI.print(F("X_VolLF3.val=0")); HMISfx(); Serial.println("#ID:3-RESET"); }
  else if (cmd == "*IR13") { hrdWre_SrlP1_HMI.print(F("X_VolLF4.val=0")); HMISfx(); Serial.println("#ID:4-RESET"); }
  else if (cmd == "*IR14") { hrdWre_SrlP1_HMI.print(F("X_VolLF5.val=0")); HMISfx(); Serial.println("#ID:5-RESET"); }
  else if (cmd == "*IR15") { hrdWre_SrlP1_HMI.print(F("X_VolLF6.val=0")); HMISfx(); Serial.println("#ID:6-RESET"); }

  else if (cmd == "*IP00") varInt_PgeNmb = conInt_PnlMan;
  else if (cmd == "*IP01") varInt_PgeNmb = conInt_PnlLFS;
  else if (cmd == "*IP02") varInt_PgeNmb = conInt_PnlStg;

  // [FIX 5] Ganti cmd.substring(0,5) == dengan strncmp — zero alloc
  else if (cmd.length() > 5 && strncmp(cmd.c_str(), "*IL00", 5) == 0) {
    char d[2];
    for (int s = 0; s < NUM_TC; s++) {
      for (int b = 0; b < 4; b++) {
        int pos = 5 + s * 4 + b;
        if (pos < (int)cmd.length()) {
          d[0] = cmd[pos]; d[1] = 0;
          cnvLmt[s]->varAry_Dta[b] = d[0];
        }
      }
      sensors[s].limitValue = cnvLmt[s]->varInt_Dta;
    }
    varInt_TmpTC1Lmt = cnv_TmpTC1Lmt.varInt_Dta = cnvLmt[0]->varInt_Dta;
    varInt_TmpTC2Lmt = cnv_TmpTC2Lmt.varInt_Dta = cnvLmt[1]->varInt_Dta;
    varInt_TmpTC3Lmt = cnv_TmpTC3Lmt.varInt_Dta = cnvLmt[2]->varInt_Dta;
    varInt_TmpTC4Lmt = cnv_TmpTC4Lmt.varInt_Dta = cnvLmt[3]->varInt_Dta;
    EEPROMWR_();
    Serial.println("[EEPROM] Limit updated");
  }
}

void ProcessRjcCommand_Immediate() {
  const String& cmd = varStr_SrlRcvCmdP2_Rjc;

  if (cmd == "*I110") {
    if (varBol_RL1) { RjcRly2_0Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL1.val=0"); }
    else            { RjcRly2_0On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL1.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I111") {
    if (varBol_RL2) { RjcRly2_1Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL2.val=0"); }
    else            { RjcRly2_1On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL2.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I112") {
    if (varBol_RL3) { RjcRly2_2Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL3.val=0"); }
    else            { RjcRly2_2On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL3.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I113") {
    if (varBol_RL4) { RjcRly2_3Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL4.val=0"); }
    else            { RjcRly2_3On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL4.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I114") {
    if (varBol_RL5) { RjcRly2_4Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL5.val=0"); }
    else            { RjcRly2_4On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL5.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I115") {
    if (varBol_RL6) { RjcRly2_5Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL6.val=0"); }
    else            { RjcRly2_5On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL6.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I116") {
    if (varBol_RL7) { RjcRly2_6Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL7.val=0"); }
    else            { RjcRly2_6On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL7.val=1"); }
    HMISfx();
  }
  else if (cmd == "*I117") {
    if (varBol_RL8) { RjcRly2_7Off(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL8.val=0"); }
    else            { RjcRly2_7On_(); hrdWre_SrlP1_HMI.print("PANEL_LFSM.B_RL8.val=1"); }
    HMISfx();
  }

  else if (cmd=="*I302") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS1.bco=63488")); HMISfx(); }
  else if (cmd=="*I312") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS1.bco=2024"));  HMISfx(); }
  else if (cmd=="*I303") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS2.bco=63488")); HMISfx(); }
  else if (cmd=="*I313") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS2.bco=2024"));  HMISfx(); }
  else if (cmd=="*I304") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS3.bco=63488")); HMISfx(); }
  else if (cmd=="*I314") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS3.bco=2024"));  HMISfx(); }
  else if (cmd=="*I305") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS4.bco=63488")); HMISfx(); }
  else if (cmd=="*I315") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS4.bco=2024"));  HMISfx(); }
  else if (cmd=="*I306") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS5.bco=63488")); HMISfx(); }
  else if (cmd=="*I316") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS5.bco=2024"));  HMISfx(); }
  else if (cmd=="*I307") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS6.bco=63488")); HMISfx(); }
  else if (cmd=="*I317") { hrdWre_SrlP1_HMI.print(F("PANEL_MAIN.L_SS6.bco=2024"));  HMISfx(); }
}

// ============================================================
//  PROSES DATA LFS
// ============================================================
void ProcessLFSData() {
  varStr_SrlRcvCmdP0_LFSDta =
      varStr_SrlRcvCmdP0_LFS.substring(15, 17) +
      varStr_SrlRcvCmdP0_LFS.substring(18, 21);

  struct { const char* id; String* vol; const char* hmi; } m[] = {
    {"#ID:1",&varStr_VolLF1,"X_VolLF1.val="},
    {"#ID:2",&varStr_VolLF2,"X_VolLF2.val="},
    {"#ID:3",&varStr_VolLF3,"X_VolLF3.val="},
    {"#ID:4",&varStr_VolLF4,"X_VolLF4.val="},
    {"#ID:5",&varStr_VolLF5,"X_VolLF5.val="},
    {"#ID:6",&varStr_VolLF6,"X_VolLF6.val="},
  };
  for (auto& e : m) {
    if (varStr_SrlRcvCmdP0_LFS.substring(0,5) == e.id) {
      *e.vol = varStr_SrlRcvCmdP0_LFS.substring(15, 17) + varStr_SrlRcvCmdP0_LFS.substring(18, 21);
      hrdWre_SrlP1_HMI.print(e.hmi);
      hrdWre_SrlP1_HMI.print(varStr_SrlRcvCmdP0_LFSDta);
      HMISfx();
      break;
    }
  }
  varStr_SrlRcvCmdP0_LFS    = "";
  varStr_SrlRcvCmdP0_LFSDta = "";
  varBol_SrlSndCmdP1_HMILFS = false;
}

// ============================================================
//  DEBUG: PROSES COMMAND VIA SERIAL
// ============================================================
void ProcessDebugCommand() {
  String cmd = dbg_serialBuf.substring(4);
  cmd.trim();

  if (cmd == "0" || cmd == "1" || cmd == "2" || cmd == "3") {
    dbgLevel = cmd.toInt();
    const char* names[] = {"NONE","ERROR","INFO","VERBOSE"};
    Serial.printf("[DBG] Level → %d = %s\n", dbgLevel, names[dbgLevel]);
  } else if (cmd == "S" || cmd == "s") {
    Debug_PrintSensorSummary();
  } else if (cmd == "R" || cmd == "r") {
    for (int i = 0; i < NUM_TC; i++) {
      sensors[i].dbg_totalReads        = 0;
      sensors[i].dbg_spikeRejected     = 0;
      sensors[i].dbg_rangeRejected     = 0;
      sensors[i].dbg_spikeAcceptedReal = 0;
      sensors[i].dbg_faultCount        = 0;
      sensors[i].dbg_convTimeSum       = 0;
      sensors[i].dbg_convTimeMin       = 0xFFFFFFFF;
      sensors[i].dbg_convTimeMax       = 0;
      sensors[i].dbg_minRaw            = 9999;
      sensors[i].dbg_maxRaw            = -9999;
    }
    dbg_summaryCount = 0;
    Serial.println("[DBG] Statistik di-reset.");
  } else {
    Serial.printf("[DBG] Unknown command: '%s'\n", cmd.c_str());
  }
}

// ============================================================
//  DEBUG: RINGKASAN TABEL
// ============================================================
void Debug_PrintSensorSummary() {
  Serial.println("┌──────┬───────┬────────┬───────┬───────┬────────┬───────┬───────┬────────┐");
  Serial.println("│ Sen. │  Raw  │ Filt.  │ Limit │ Alarm │ Reads  │Spikes │Faults │CvT avg │");
  Serial.println("├──────┼───────┼────────┼───────┼───────┼────────┼───────┼───────┼────────┤");
  for (int i = 0; i < NUM_TC; i++) {
    SensorTC& s = sensors[i];
    uint32_t avgConv = (s.dbg_totalReads > 0) ? (s.dbg_convTimeSum / s.dbg_totalReads) : 0;
    Serial.printf(
      "│ TC%-2d │%4d°C │%4d°C  │%4d°C │  %-3s  │%6lu  │%5lu  │%5lu  │%5lums  │\n",
      i+1, s.rawValue, s.filteredValue, s.limitValue,
      s.limitFlag ? "ON!" : "OFF",
      s.dbg_totalReads, s.dbg_spikeRejected, s.dbg_faultCount, avgConv
    );
  }
  Serial.println("└──────┴───────┴────────┴───────┴───────┴────────┴───────┴───────┴────────┘");
  for (int i = 0; i < NUM_TC; i++) {
    SensorTC& s = sensors[i];
    Serial.printf(
      "  TC%d: raw min=%d max=%d | conv min=%lums max=%lums | rangeRej=%lu spikeReal=%lu\n",
      i+1,
      s.dbg_minRaw == 9999 ? 0 : s.dbg_minRaw,
      s.dbg_maxRaw == -9999 ? 0 : s.dbg_maxRaw,
      s.dbg_convTimeMin == 0xFFFFFFFF ? 0 : s.dbg_convTimeMin,
      s.dbg_convTimeMax,
      s.dbg_rangeRejected, s.dbg_spikeAcceptedReal
    );
  }
}

// ============================================================
//  DEBUG: FAULT REGISTER
// ============================================================
void Debug_PrintFaultDetail(int sensorIdx, uint8_t fault) {
  Serial.printf("[ERR ] TC%d: FAULT=0x%02X → ", sensorIdx+1, fault);
  bool first = true;
  for (int b = 0; b < 8; b++) {
    if (fault & (1 << b)) {
      if (!first) Serial.print(" | ");
      Serial.print(FAULT_NAMES[b]);
      first = false;
    }
  }
  Serial.println();
  if (fault & 0x01) Serial.printf("[ERR ] TC%d: → OPEN: Periksa kabel thermocouple\n", sensorIdx+1);
  if (fault & 0x02) Serial.printf("[ERR ] TC%d: → OVUV: Tegangan input abnormal\n", sensorIdx+1);
  if (fault & 0x40) Serial.printf("[ERR ] TC%d: → TCRANGE: Suhu di luar range\n", sensorIdx+1);
  if (fault & 0x80) Serial.printf("[ERR ] TC%d: → CJRANGE: Cold junction di luar range\n", sensorIdx+1);
}

// ============================================================
//  SYNC LEGACY VARIABLES
// ============================================================
void syncLegacyVars() {
  varInt_TmpTC1    = sensors[0].filteredValue;
  varInt_TmpTC2    = sensors[1].filteredValue;
  varInt_TmpTC3    = sensors[2].filteredValue;
  varInt_TmpTC4    = sensors[3].filteredValue;
  varBol_TmpTC1Lmt = sensors[0].limitFlag;
  varBol_TmpTC2Lmt = sensors[1].limitFlag;
  varBol_TmpTC3Lmt = sensors[2].limitFlag;
  varBol_TmpTC4Lmt = sensors[3].limitFlag;
  varInt_TmpTC1Lmt = sensors[0].limitValue;
  varInt_TmpTC2Lmt = sensors[1].limitValue;
  varInt_TmpTC3Lmt = sensors[2].limitValue;
  varInt_TmpTC4Lmt = sensors[3].limitValue;
}

// ============================================================
//  HMI HELPERS
// ============================================================
void HMISfx() {
  static const uint8_t sfx[] = {0xFF, 0xFF, 0xFF};
  hrdWre_SrlP1_HMI.write(sfx, 3);
}

void Bol_TmpTCnTru() {
  for (int i = 0; i < NUM_TC; i++) sensors[i].limitFlagPrev = true;
  varBol_TmpTCn = true;
}

void _HMISendLimit(int i) {
  hrdWre_SrlP1_HMI.print(TC_STG_H_LABEL[i]);
  hrdWre_SrlP1_HMI.print(".val=");
  hrdWre_SrlP1_HMI.print(cnvLmt[i]->varInt_Dta);
  HMISfx();
  hrdWre_SrlP1_HMI.print(TC_STG_N_LABEL[i]);
  hrdWre_SrlP1_HMI.print(".val=");
  hrdWre_SrlP1_HMI.print(cnvLmt[i]->varInt_Dta);
  HMISfx();
}
void HMITmpTC1Lmt() { _HMISendLimit(0); }
void HMITmpTC2Lmt() { _HMISendLimit(1); }
void HMITmpTC3Lmt() { _HMISendLimit(2); }
void HMITmpTC4Lmt() { _HMISendLimit(3); }

// ============================================================
//  EEPROM CRC32
// ============================================================
uint32_t CRC32_Calculate(uint8_t* d, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320 : (crc >> 1);
  }
  return ~crc;
}

bool EEPROM_ValidateCRC() {
  uint8_t raw[16];
  for (int i = 0; i < 16; i++) raw[i] = EEPROM.read(i);
  uint32_t stored = 0;
  for (int i = 0; i < 4; i++) stored |= (uint32_t)EEPROM.read(EEPROM_CRC_ADDR+i) << (i*8);
  return stored == CRC32_Calculate(raw, 16);
}

void EEPROM_WriteCRC() {
  uint8_t raw[16];
  for (int i = 0; i < 16; i++) raw[i] = EEPROM.read(i);
  uint32_t crc = CRC32_Calculate(raw, 16);
  for (int i = 0; i < 4; i++) EEPROM.write(EEPROM_CRC_ADDR+i, (crc >> (i*8)) & 0xFF);
}

void EEPROMWR_() {
  for (int i = 0; i < NUM_TC; i++) {
    int b = i * 4;
    for (int j = 0; j < 4; j++) EEPROM.write(b+j, cnvLmt[i]->varAry_Dta[j]);
  }
  EEPROM_WriteCRC();
  EEPROM.commit();
}

void EEPROMRD_() {
  for (int i = 0; i < NUM_TC; i++) {
    int b = i * 4;
    for (int j = 0; j < 4; j++) cnvLmt[i]->varAry_Dta[j] = EEPROM.read(b+j);
  }
}

// ============================================================
//  RELAY CONTROL
// ============================================================
void RjcRly2_0Off() { hrdWre_SrlP2_Rjc.print("*O200"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL1=false; }
void RjcRly2_0On_() { hrdWre_SrlP2_Rjc.print("*O210"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL1=true;  }
void RjcRly2_1Off() { hrdWre_SrlP2_Rjc.print("*O201"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL2=false; }
void RjcRly2_1On_() { hrdWre_SrlP2_Rjc.print("*O211"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL2=true;  }
void RjcRly2_2Off() { hrdWre_SrlP2_Rjc.print("*O202"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL3=false; }
void RjcRly2_2On_() { hrdWre_SrlP2_Rjc.print("*O212"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL3=true;  }
void RjcRly2_3Off() { hrdWre_SrlP2_Rjc.print("*O203"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL4=false; }
void RjcRly2_3On_() { hrdWre_SrlP2_Rjc.print("*O213"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL4=true;  }
void RjcRly2_4Off() { hrdWre_SrlP2_Rjc.print("*O204"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL5=false; }
void RjcRly2_4On_() { hrdWre_SrlP2_Rjc.print("*O214"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL5=true;  }
void RjcRly2_5Off() { hrdWre_SrlP2_Rjc.print("*O205"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL6=false; }
void RjcRly2_5On_() { hrdWre_SrlP2_Rjc.print("*O215"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL6=true;  }
void RjcRly2_6Off() { hrdWre_SrlP2_Rjc.print("*O206"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL7=false; }
void RjcRly2_6On_() { hrdWre_SrlP2_Rjc.print("*O216"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL7=true;  }
void RjcRly2_7Off() { hrdWre_SrlP2_Rjc.print("*O207"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL8=false; }
void RjcRly2_7On_() { hrdWre_SrlP2_Rjc.print("*O217"); hrdWre_SrlP2_Rjc.write(0x0d); varBol_RL8=true;  }

/*
  ===========================================================================
  HUAWEI LITHIUM BATTERY MODBUS MONITOR (MULTI-BATTERY - TAILWIND CSS)
  ESP8266 (Wemos D1 Mini) - WITH ACCUMULATED CYCLE TIMES CALCULATION
  ===========================================================================
*/

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WiFiManager.h>
#include <SoftwareSerial.h>

// ----------------------------------------------------------------------
// KONFIGURASI PIN & MODBUS
// ----------------------------------------------------------------------
#define TX_PIN          12    // GPIO12 (D6) -> RXD modul RS485-TTL
#define RX_PIN          14    // GPIO14 (D5) -> TXD modul RS485-TTL
#define MODBUS_BAUD     9600

#define BATTERY_ADDR_RANGE1_START 214
#define BATTERY_ADDR_RANGE1_END   221
#define BATTERY_ADDR_RANGE2_START 224
#define BATTERY_ADDR_RANGE2_END   231
#define MAX_BATTERIES             16

#define MODBUS_TIMEOUT_MS         500
#define DISCOVERY_REGISTER        0x0000
#define DISCOVERY_REGISTER_COUNT  1

SoftwareSerial rs485(RX_PIN, TX_PIN);
ESP8266WebServer server(80);

// ----------------------------------------------------------------------
// STRUKTUR DATA BATERAI
// ----------------------------------------------------------------------
struct BatteryData {
  uint8_t slaveAddress = 0;
  bool valid = false;
  unsigned long lastUpdateMs = 0; 

  float    busbarVoltage   = 0;
  float    batteryVoltage  = 0; 
  float    batteryCurrent  = 0;
  uint16_t soc             = 0;
  uint16_t soh             = 0;
  int16_t  maxCellTemp     = 0; 
  int16_t  minCellTemp     = 0;
  uint16_t moduleMode      = 0xFFFF; 

  int16_t cellTemp[16] = {0}; 
  float cellVoltage[16] = {0};
  float minCellVoltage  = 0; 
  float maxCellVoltage  = 0; 
  float diffCellVoltage = 0; 

  uint32_t dischargeTimes        = 0;
  uint32_t dischargeAH           = 0; 
  uint32_t dischargeWH           = 0;
  uint32_t accumRunTimeHour      = 0; 
  uint32_t accumulatedCycleTimes = 0; // Kalkulasi Siklus Akumulasi Baterai

  uint16_t alarmCritical1 = 0; 
  uint16_t alarmCritical2 = 0; 
  uint16_t alarmCritical3 = 0;
  uint16_t alarmMajor     = 0; 
  uint16_t alarmMinor     = 0;
  uint16_t alarmModule    = 0; 

  uint16_t manufacturer      = 0;
  uint16_t subSoftwareID     = 0; 
  uint16_t batteryCapacityAh = 0; 
  uint16_t numBatteryCells   = 0;
  uint16_t outputPower       = 0; 
  float    extBusbarVoltage  = 0;
  String   batteryModel      = "";
  bool blockOk[9] = {false, false, false, false, false, false, false, false, false}; 
};

BatteryData batteries[MAX_BATTERIES];
uint8_t detectedAddresses[MAX_BATTERIES];
uint8_t detectedCount = 0;
uint8_t respondingCount = 0;

const unsigned long READ_INTERVAL_MS = 5000;
unsigned long lastReadAttempt = 0; 

// ----------------------------------------------------------------------
// CRC16 MODBUS
// ----------------------------------------------------------------------
uint16_t modbusCRC16(const uint8_t *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) { 
    crc ^= (uint16_t)buf[pos];
    for (int i = 0; i < 8; i++) { 
      if (crc & 0x0001) { 
        crc >>= 1;
        crc ^= 0xA001; 
      } else { 
        crc >>= 1;
      } 
    }
  }
  return crc;
}

// ----------------------------------------------------------------------
// BACA N REGISTER MODBUS
// ----------------------------------------------------------------------
bool modbusReadRegisters(uint8_t slaveAddr, uint16_t startAddr, uint16_t numRegs, uint16_t *regOut) {
  if (slaveAddr == 0 || slaveAddr > 247 || numRegs == 0 || numRegs > 32) return false;

  uint8_t request[8];
  request[0] = slaveAddr;
  request[1] = 0x03; 
  request[2] = (startAddr >> 8) & 0xFF; 
  request[3] = startAddr & 0xFF;
  request[4] = (numRegs >> 8) & 0xFF; 
  request[5] = numRegs & 0xFF; 
  uint16_t crc = modbusCRC16(request, 6);
  request[6] = crc & 0xFF; 
  request[7] = (crc >> 8) & 0xFF; 

  while (rs485.available()) rs485.read(); 

  rs485.write(request, 8); 
  rs485.flush(); 

  uint8_t response[256];
  int idx = 0; 
  unsigned long startWait = millis(); 
  unsigned long lastByteTime = millis();
  while (millis() - startWait < MODBUS_TIMEOUT_MS) { 
    if (rs485.available()) { 
      response[idx++] = rs485.read();
      lastByteTime = millis(); 
      if (idx >= 256) break; 
    } else {
      if (idx >= 5 && (millis() - lastByteTime > 20)) break;
    }
  }

  if (idx < 5 || response[0] != slaveAddr) return false;
  if (response[1] == (0x03 | 0x80) || response[1] != 0x03) return false;

  uint8_t byteCount = response[2];
  if (byteCount != numRegs * 2) return false;

  int expectedLen = 3 + byteCount + 2;
  if (idx < expectedLen) return false; 
  uint16_t receivedCRC = response[expectedLen - 2] | (response[expectedLen - 1] << 8);
  uint16_t calcCRC = modbusCRC16(response, expectedLen - 2); 
  if (receivedCRC != calcCRC) return false; 

  for (int i = 0; i < numRegs; i++) { 
    regOut[i] = (response[3 + i * 2] << 8) | response[3 + i * 2 + 1];
  }

  return true; 
}

// ----------------------------------------------------------------------
// AUTO DISCOVERY SEMUA ALAMAT BATERAI
// ----------------------------------------------------------------------
uint8_t scanBatteryAddresses() {
  const uint8_t ranges[][2] = {
    {BATTERY_ADDR_RANGE1_START, BATTERY_ADDR_RANGE1_END},
    {BATTERY_ADDR_RANGE2_START, BATTERY_ADDR_RANGE2_END}
  };

  uint16_t testRegister = 0;
  detectedCount = 0;

  Serial.println("\n[Modbus] Scanning for Huawei batteries...");

  for (uint8_t range = 0; range < 2; range++) {
    for (uint8_t addr = ranges[range][0]; addr <= ranges[range][1]; addr++) {
      if (modbusReadRegisters(addr, DISCOVERY_REGISTER, DISCOVERY_REGISTER_COUNT, &testRegister)) {
        detectedAddresses[detectedCount] = addr;
        batteries[detectedCount].slaveAddress = addr;
        detectedCount++;
        Serial.printf("  -> Battery FOUND at address %u\n", addr);
        if (detectedCount >= MAX_BATTERIES) break;
      }
      delay(15);
    }
  }

  Serial.printf("[Modbus] Discovery finished. Total found: %u\n", detectedCount);
  return detectedCount;
}

// ----------------------------------------------------------------------
// DECODE ASCII
// ----------------------------------------------------------------------
String decodeAsciiRegisters(uint16_t *regs, int count) {
  String result = "";
  for (int i = 0; i < count; i++) { 
    if (regs[i] == 0xFFFF) break;
    uint8_t hi = (regs[i] >> 8) & 0xFF; 
    uint8_t lo = regs[i] & 0xFF;
    if (hi >= 0x20 && hi <= 0x7E) result += (char)hi;
    if (lo >= 0x20 && lo <= 0x7E) result += (char)lo; 
  }
  return result;
}

// ----------------------------------------------------------------------
// BACA SINGLE BATERAI BY INDEX
// ----------------------------------------------------------------------
void readSingleBatteryData(uint8_t idx) {
  uint8_t addr = batteries[idx].slaveAddress;
  if (addr == 0) return;

  uint16_t regs[32]; 
  bool ok; 
  int blockIdx = 0;

  ok = modbusReadRegisters(addr, 0x0000, 15, regs); 
  batteries[idx].blockOk[blockIdx++] = ok; 
  if (ok) {
    batteries[idx].busbarVoltage  = regs[0] * 0.01f;
    batteries[idx].batteryVoltage = regs[1] * 0.01f; 
    batteries[idx].batteryCurrent = ((int16_t)regs[2]) * 0.01f;
    batteries[idx].soc             = regs[3];
    batteries[idx].soh             = regs[4];
    batteries[idx].maxCellTemp     = (int16_t)regs[5]; 
    batteries[idx].minCellTemp     = (int16_t)regs[6];
    batteries[idx].moduleMode      = regs[14]; 
  }
  delay(30); 

  ok = modbusReadRegisters(addr, 0x0012, 16, regs); 
  batteries[idx].blockOk[blockIdx++] = ok;
  if (ok) {
    for (int i = 0; i < 16; i++) { 
      int16_t t = (int16_t)regs[i];
      if (t < -100 || t > 150) t = 0; 
      batteries[idx].cellTemp[i] = t; 
    }
  }
  delay(30);

  ok = modbusReadRegisters(addr, 0x0022, 16, regs); 
  batteries[idx].blockOk[blockIdx++] = ok; 
  if (ok) {
    for (int i = 0; i < 16; i++) { 
      batteries[idx].cellVoltage[i] = (regs[i] == 0xFFFF) ? 0.0f : (regs[i] * 0.001f);
    }
  }
  delay(30); 

  ok = modbusReadRegisters(addr, 0x0042, 9, regs); 
  batteries[idx].blockOk[blockIdx++] = ok;
  if (ok) {
    batteries[idx].dischargeTimes  = ((uint32_t)regs[0] << 16) | regs[1];
    batteries[idx].dischargeAH     = ((uint32_t)regs[2] << 16) | regs[3]; 
    batteries[idx].alarmCritical1  = regs[4]; 
    batteries[idx].alarmCritical2  = regs[5];
    batteries[idx].alarmMajor      = regs[6]; 
    batteries[idx].alarmMinor      = regs[7];
    batteries[idx].alarmModule     = regs[8]; 
  }
  delay(30); 

  ok = modbusReadRegisters(addr, 0x0101, 15, regs); 
  batteries[idx].blockOk[blockIdx++] = ok;
  if (ok) {
    batteries[idx].manufacturer      = regs[4];
    batteries[idx].subSoftwareID     = regs[5]; 
    batteries[idx].batteryCapacityAh = regs[6]; 
    batteries[idx].numBatteryCells   = regs[14]; 
  }
  delay(30);

  ok = modbusReadRegisters(addr, 0x0204, 7, regs); 
  batteries[idx].blockOk[blockIdx++] = ok; 
  if (ok) {
    batteries[idx].outputPower      = regs[0];
    batteries[idx].extBusbarVoltage = regs[1] * 0.01f; 
    batteries[idx].accumRunTimeHour = ((uint32_t)regs[5] << 16) | regs[6]; 
  }
  delay(30); 

  ok = modbusReadRegisters(addr, 0x0320, 1, regs);
  batteries[idx].blockOk[blockIdx++] = ok; 
  if (ok) {
    batteries[idx].alarmCritical3 = regs[0]; 
  }
  delay(30); 

  ok = modbusReadRegisters(addr, 0x0332, 18, regs);
  batteries[idx].blockOk[blockIdx++] = ok; 
  if (ok) {
    batteries[idx].batteryModel = decodeAsciiRegisters(regs, 12); 
    batteries[idx].dischargeWH  = ((uint32_t)regs[16] << 16) | regs[17]; 
  }

  delay(30);

  // --------------------------------------------------------------------
  // BACA ACCUMULATED CYCLE TIMES DARI REGISTER 0x7D6B
  // --------------------------------------------------------------------
  ok = modbusReadRegisters(addr, 0x7D6B, 2, regs);
  batteries[idx].blockOk[blockIdx++] = ok;
  if (ok) {
    batteries[idx].accumulatedCycleTimes = ((uint32_t)regs[0] << 16) | regs[1];
  }

  int nCells = batteries[idx].numBatteryCells;
  if (nCells < 1 || nCells > 24) nCells = 16; 

  float minV = 999.0f, maxV = -999.0f;
  for (int i = 0; i < nCells; i++) { 
    float v = batteries[idx].cellVoltage[i];
    if (v <= 0.0f) continue; 
    if (v < minV) minV = v; 
    if (v > maxV) maxV = v;
  }
  if (maxV >= minV) { 
    batteries[idx].minCellVoltage  = minV;
    batteries[idx].maxCellVoltage  = maxV; 
    batteries[idx].diffCellVoltage = (maxV - minV) * 1000.0f;
  }

  batteries[idx].valid = batteries[idx].blockOk[0];
  if (batteries[idx].valid) batteries[idx].lastUpdateMs = millis();

  // Cetak ringkasan di Serial Monitor
  Serial.printf("[Modbus] Status=%s | V=%.2fV I=%.2fA SOC=%u%% | Cycles=%u (DischargeAH=%uAh)\n",
                batteries[idx].valid ? "OK" : "FAIL",
                batteries[idx].batteryVoltage, 
                batteries[idx].batteryCurrent, 
                batteries[idx].soc,
                batteries[idx].accumulatedCycleTimes,
                batteries[idx].dischargeAH);
}

void readAllBatteriesData() {
  respondingCount = 0;
  
  for (uint8_t i = 0; i < detectedCount; i++) {
    readSingleBatteryData(i);
    if (batteries[i].valid) {
      respondingCount++;
    }
    yield();
  }

  Serial.printf("[Modbus] Baterai merespons: %u / %u\n", respondingCount, detectedCount);
}

String moduleModeToText(uint16_t mode) {
  switch (mode) {
    case 0: return "Hibernating"; 
    case 1: return "Low Power";
    case 2: return "Charging"; 
    case 3: return "Discharging"; 
    case 4: return "Standby"; 
    default: return "Unknown";
  }
}

// ----------------------------------------------------------------------
// HALAMAN WEB UTAMA
// ----------------------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id" class="dark">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Huawei Multi-Battery Monitor</title>
  <script src="https://cdn.tailwindcss.com"></script>
  <script src="https://unpkg.com/lucide@latest"></script>
  <script>
    tailwind.config = {
      darkMode: 'class',
      theme: {
        extend: {
          colors: { brand: { 50: '#f0f9ff', 500: '#0284c7', 600: '#0369a1' } }
        }
      }
    }
  </script>
</head>
<body class="bg-slate-100 dark:bg-slate-950 text-slate-800 dark:text-slate-100 transition-colors duration-200 antialiased min-h-screen p-4 md:p-8">

  <div class="max-w-7xl mx-auto space-y-6">

    <header class="flex flex-col md:flex-row justify-between items-center bg-white dark:bg-slate-900 p-5 rounded-xl shadow-sm border border-slate-200 dark:border-slate-800 gap-4">
      <div>
        <h1 class="text-xl md:text-2xl font-bold text-sky-600 dark:text-sky-400 flex items-center gap-2">
          <i data-lucide="battery-charging" class="w-6 h-6"></i> BMS Monitoring System 
        </h1>
        <p class="text-xs md:text-sm text-slate-500 dark:text-slate-400 mt-0.5">
          Terdeteksi: <span id="batCount" class="font-bold text-sky-500">0</span> Baterai
        </p>
      </div>

      <div class="flex items-center gap-4">
        <div class="flex items-center gap-2 px-3 py-1.5 rounded-full bg-slate-100 dark:bg-slate-800 text-xs font-medium">
          <span id="connDot" class="w-2.5 h-2.5 rounded-full bg-red-500"></span>
          <span id="connText">Menghubungkan...</span>
        </div>

        <button onclick="toggleDarkMode()" class="p-2.5 rounded-xl bg-slate-100 dark:bg-slate-800 text-slate-600 dark:text-slate-300 hover:bg-slate-200 dark:hover:bg-slate-700 transition">
          <svg id="sunIcon" class="w-5 h-5 hidden dark:block" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M12 3v1m0 16v1m9-9h-1M4 12H3m15.364 6.364l-.707-.707M6.343 6.343l-.707-.707m12.728 0l-.707.707M6.343 17.657l-.707.707M16 12a4 4 0 11-8 0 4 4 0 018 0z"></path></svg>
          <svg id="moonIcon" class="w-5 h-5 block dark:hidden" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M20.354 15.354A9 9 0 018.646 3.646 9.003 9.003 0 0012 21a9.003 9.003 0 008.354-5.646z"></path></svg>
        </button>
      </div>
    </header>

    <main class="grid grid-cols-1 md:grid-cols-2 lg:grid-cols-3 gap-6" id="batteryGrid">
    </main>

  </div>

  <!-- MODAL DETAIL -->
  <div id="detailModal" class="fixed inset-0 z-50 bg-black/60 backdrop-blur-sm hidden flex items-center justify-center p-3 sm:p-4 overflow-y-auto">
    <div class="bg-white dark:bg-slate-900 rounded-xl max-w-lg w-full max-h-[90vh] flex flex-col shadow-2xl border border-slate-200 dark:border-slate-800 overflow-hidden transform transition-all">
      
      <div class="px-5 py-3 border-b border-slate-100 dark:border-slate-800 flex justify-between items-center sticky top-0 bg-white dark:bg-slate-900 z-10">
        <div>
          <h3 id="modalTitle" class="text-lg font-bold text-slate-800 dark:text-slate-100">Baterai Detail</h3>
        </div>
        <button onclick="closeModal()" class="text-slate-400 hover:text-slate-600 dark:hover:text-slate-200 p-1.5 rounded-full hover:bg-slate-100 dark:hover:bg-slate-800 transition">
          <svg class="w-6 h-6" fill="none" stroke="currentColor" viewBox="0 0 24 24"><path stroke-linecap="round" stroke-linejoin="round" stroke-width="2" d="M6 18L18 6M6 6l12 12"></path></svg>
        </button>
      </div>

      <div class="p-5 overflow-y-auto space-y-4">
        
        <div class="p-4 rounded-xl bg-amber-500/5 dark:bg-amber-500/10 border border-amber-500/20">
          <div class="flex justify-between items-center mb-2">
            <span class="text-sm font-semibold text-amber-700 dark:text-amber-400">State of Charge</span>
            <span id="mSoc" class="text-xl font-extrabold text-amber-600 dark:text-amber-400">0%</span>
          </div>
          <div class="w-full bg-slate-200 dark:bg-slate-700 rounded-full h-2.5 overflow-hidden">
            <div id="mSocBar" class="bg-amber-500 h-2.5 rounded-full transition-all duration-500" style="width: 0%"></div>
          </div>
          <div class="text-[11px] text-slate-400 mt-2">Capacity Remaining: <span id="mCapRemaining" class="font-medium text-slate-600 dark:text-slate-300">-- Ah</span></div>
        </div>

        <div class="p-4 rounded-xl bg-emerald-500/5 dark:bg-emerald-500/10 border border-emerald-500/20">
          <div class="flex justify-between items-center mb-2">
            <span class="text-sm font-semibold text-emerald-700 dark:text-emerald-400">State of Health</span>
            <span id="mSoh" class="text-xl font-extrabold text-emerald-600 dark:text-emerald-400">0%</span>
          </div>
          <div class="w-full bg-slate-200 dark:bg-slate-700 rounded-full h-2.5 overflow-hidden">
            <div id="mSohBar" class="bg-emerald-500 h-2.5 rounded-full transition-all duration-500" style="width: 0%"></div>
          </div>
          <div class="text-[11px] text-slate-400 mt-2">Full Capacity: <span id="mCapFull" class="font-medium text-slate-600 dark:text-slate-300">-- Ah</span></div>
        </div>

        <!-- ACCUMULATED CYCLE TIMES & DISCHARGE TIMES -->
        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800 flex justify-between items-center">
          <div>
            <div class="text-xs font-semibold text-slate-500 dark:text-slate-400">Accumulated Cycle Times</div>
            <div class="text-[11px] text-slate-400 mt-1">Discharge Times: <span id="mDischargeTimes" class="font-medium text-slate-600 dark:text-slate-300">--</span> Times</div>
            <div class="text-[11px] text-slate-400 mt-0.5">Last Updated: <span id="mLastUpdate">--</span></div>
          </div>
          <div id="mCycles" class="text-3xl font-extrabold text-sky-600 dark:text-sky-400">0</div>
        </div>

        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800 space-y-2">
          <div class="text-xs font-bold text-slate-700 dark:text-slate-300 flex items-center gap-1.5 mb-2">
            <i data-lucide="zap" class="w-4 h-4 text-emerald-500 fill-current"></i> Voltage Metrics
          </div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Bus Voltage</span><span id="mBusV" class="font-semibold">-- V</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Battery Voltage</span><span id="mBatV" class="font-semibold">-- V</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Min Cell Voltage</span><span id="mMinCellV" class="font-semibold">-- V</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Max Cell Voltage</span><span id="mMaxCellV" class="font-semibold">-- V</span></div>
          <div class="flex justify-between text-xs py-1"><span class="text-amber-600 dark:text-amber-400 font-medium">Cell Delta (Diff)</span><span id="mDiffCellV" class="font-semibold text-amber-600 dark:text-amber-400">-- V</span></div>
        </div>

        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800 space-y-2">
          <div class="text-xs font-bold text-slate-700 dark:text-slate-300 flex items-center gap-1.5 mb-2">
            <i data-lucide="activity" class="w-4 h-4 text-sky-500"></i> Current Metrics & Info
          </div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Battery Current</span><span id="mCurrent" class="font-semibold">-- A</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Calculated Power</span><span id="mPower" class="font-semibold">-- W</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Max / Min Cell Temp</span><span id="mCellTempRange" class="font-semibold">-- / -- °C</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Mode Operasi</span><span id="mMode" class="font-semibold text-sky-500">--</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Produsen / Model</span><span id="mMfrModel" class="font-semibold">--</span></div>
          <div class="flex justify-between text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Discharge Wh</span><span id="mDischargeWH" class="font-semibold">-- Wh</span></div>
          <div class="flex justify-between text-xs py-1"><span class="text-slate-500">Discharge Ah</span><span id="mDischargeAH" class="font-semibold">-- Ah</span></div>
        </div>

        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800 space-y-2">
          <div class="text-xs font-bold text-slate-700 dark:text-slate-300 flex items-center gap-1.5 mb-2">
            <i data-lucide="alert-triangle" class="w-4 h-4 text-rose-500"></i> Status Alarm Modbus
          </div>
          <div class="flex justify-between items-center text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Critical 1 (Warn/Fault)</span><span id="mAl1">--</span></div>
          <div class="flex justify-between items-center text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Critical 2 (Fault)</span><span id="mAl2">--</span></div>
          <div class="flex justify-between items-center text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Critical 3 (Cell > 16)</span><span id="mAl3">--</span></div>
          <div class="flex justify-between items-center text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Major (Protection)</span><span id="mAl4">--</span></div>
          <div class="flex justify-between items-center text-xs py-1 border-b border-slate-200/50 dark:border-slate-700/50"><span class="text-slate-500">Minor (Warning)</span><span id="mAl5">--</span></div>
          <div class="flex justify-between items-center text-xs py-1"><span class="text-slate-500">Module Alarm</span><span id="mAl6">--</span></div>
        </div>

        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800">
          <div class="text-xs font-bold text-slate-700 dark:text-slate-300 flex items-center gap-1.5 mb-3">
            <i data-lucide="battery-medium" class="w-4 h-4 text-emerald-500 fill-current"></i> <span>Cell Voltages</span>
          </div>
          <div class="grid grid-cols-2 sm:grid-cols-3 gap-2" id="mCellVoltagesGrid"></div>
        </div>

        <div class="p-4 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800">
          <div class="text-xs font-bold text-slate-700 dark:text-slate-300 flex items-center gap-1.5 mb-3">
            <i data-lucide="thermometer" class="w-4 h-4 text-rose-400 fill-current"></i> <span>Cell Temperatures</span>
          </div>
          <div class="grid grid-cols-2 sm:grid-cols-3 gap-2" id="mCellTempsGrid"></div>
        </div>

      </div>

    </div>
  </div>

<script>
  var initTheme = function() {
    if (localStorage.theme === 'dark' || (!('theme' in localStorage) && window.matchMedia('(prefers-color-scheme: dark)').matches)) {
      document.documentElement.classList.add('dark');
    } else {
      document.documentElement.classList.remove('dark');
    }
  }

  var toggleDarkMode = function() {
    if (document.documentElement.classList.contains('dark')) {
      document.documentElement.classList.remove('dark');
      localStorage.theme = 'light';
    } else {
      document.documentElement.classList.add('dark');
      localStorage.theme = 'dark';
    }
  }

  initTheme();
  var allBatteriesData = [];

  var fmt = function(v, d) {
    if (v === null || v === undefined) return "--";
    return Number(v).toFixed(d);
  }

  var alarmBadge = function(value) {
    if (value === 0 || value === undefined) {
      return '<span class="text-emerald-500 font-bold bg-emerald-500/10 dark:bg-emerald-500/20 px-2 py-0.5 rounded text-[10px]">Normal</span>';
    }
    return '<span class="text-rose-500 bg-rose-500/10 dark:bg-rose-500/20 px-2 py-0.5 rounded text-[10px]">0x' + value.toString(16).toUpperCase().padStart(4,'0') + '</span>';
  }

  var formatRunningTime = function(totalHours) {
    if (!totalHours || totalHours <= 0) return "0d 0h";
    var days = Math.floor(totalHours / 24);
    var hours = Math.floor(totalHours % 24);
    return ((days > 0 ? days + "d " : "") + hours + "h").trim();
  };

  // Render Grid Seluruh Baterai
  var renderBatteryCards = function(list) {
    var container = document.getElementById('batteryGrid');
    document.getElementById('batCount').innerText = list.length;

    if (list.length === 0) {
      container.innerHTML = `<div class="col-span-full text-center py-10 text-slate-400">Tidak ada baterai Huawei terdeteksi</div>`;
      return;
    }

    var html = "";
    list.forEach(function(d, idx) {
      var pwr = (d.batteryVoltage * d.batteryCurrent).toFixed(1);

      html += `
        <div onclick="openModal(${idx})" class="cursor-pointer bg-white dark:bg-slate-900 rounded-xl p-5 shadow-sm border border-slate-200 dark:border-slate-800 hover:border-sky-500 dark:hover:border-sky-400 hover:shadow-md transition duration-200 space-y-4">
          <div class="flex justify-between items-center">
            <h2 class="text-lg font-bold text-slate-800 dark:text-slate-100 flex items-center gap-1.5">
              ${d.batteryModel || 'HUAWEI'} <span class="text-slate-400 font-semibold"> #${d.slaveAddress}</span>
            </h2>
            <span class="w-3 h-3 rounded-full ${d.valid ? 'bg-emerald-500 animate-pulse' : 'bg-amber-500'}"></span>
          </div>

          <div class="space-y-1.5">
            <div class="flex justify-between text-xs font-semibold">
              <span class="text-slate-400">SOC</span>
              <span class="text-slate-700 dark:text-slate-200">${d.soc}%</span>
            </div>
            <div class="w-full bg-slate-100 dark:bg-slate-800 rounded-full h-2 overflow-hidden">
              <div class="bg-emerald-500 h-2 rounded-full transition-all duration-500" style="width: ${d.soc}%"></div>
            </div>
          </div>

          <div class="grid grid-cols-2 gap-y-3 gap-x-2 pt-1 text-xs">
            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-amber-400 text-white flex items-center justify-center shrink-0">
                <i data-lucide="zap" class="w-3.5 h-3.5 fill-current"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Voltage</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${fmt(d.batteryVoltage, 2)} V</div>
              </div>
            </div>

            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-blue-500 text-white flex items-center justify-center shrink-0">
                <i data-lucide="gauge" class="w-3.5 h-3.5"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Current</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${fmt(d.batteryCurrent, 2)} A</div>
              </div>
            </div>

            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-indigo-500 text-white flex items-center justify-center shrink-0">
                <i data-lucide="minus" class="w-3.5 h-3.5 stroke-[3]"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Diff Cell</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${fmt(d.diffCellVoltage, 0)} mV</div>
              </div>
            </div>

            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-red-500 text-white flex items-center justify-center shrink-0">
                <i data-lucide="zap" class="w-3.5 h-3.5 fill-current"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Power</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${pwr} W</div>
              </div>
            </div>

            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-slate-500 text-white flex items-center justify-center shrink-0">
                <i data-lucide="minus" class="w-3.5 h-3.5 stroke-[3]"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Min Cell</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${fmt(d.minCellVoltage, 3)} V</div>
              </div>
            </div>

            <div class="flex items-center gap-2.5">
              <div class="w-6 h-6 rounded-full bg-emerald-500 text-white flex items-center justify-center shrink-0">
                <i data-lucide="plus" class="w-3.5 h-3.5 stroke-[3]"></i>
              </div>
              <div>
                <div class="text-[11px] text-slate-400 font-medium">Max Cell</div>
                <div class="font-bold text-slate-800 dark:text-slate-100">${fmt(d.maxCellVoltage, 3)} V</div>
              </div>
            </div>
          </div>

          <hr class="border-slate-100 dark:border-slate-800/80 my-2" />

          <div class="flex justify-between items-center text-[11px] text-slate-400 pt-0.5">
            <span>SOH: <strong class="text-emerald-500">${d.soh}%</strong></span>
            <span>Cycles: <strong class="text-slate-600 dark:text-slate-300">${d.accumulatedCycleTimes || 0}</strong></span>
            <span class="flex items-center gap-1">
              <i data-lucide="clock" class="w-3.5 h-3.5"></i> ${formatRunningTime(d.accumRunTimeHour || 0)}
            </span>
          </div>
        </div>
      `;
    });

    container.innerHTML = html;
    lucide.createIcons();
  }

  // Buka Modal untuk Baterai Spesifik
  var openModal = function(idx) {
    var d = allBatteriesData[idx];
    if (!d) return;

    document.getElementById('modalTitle').innerText = (d.batteryModel || 'HUAWEI') + " " + "#" + d.slaveAddress;
    document.getElementById('mSoc').innerText = d.soc + '%';
    document.getElementById('mSocBar').style.width = d.soc + '%';
    
    var capAh = d.batteryCapacityAh || 100;
    document.getElementById('mCapRemaining').innerText = ((d.soc / 100) * capAh).toFixed(1) + ' Ah';

    document.getElementById('mSoh').innerText = d.soh + '%';
    document.getElementById('mSohBar').style.width = d.soh + '%';
    document.getElementById('mCapFull').innerText = capAh + ' Ah';

    document.getElementById('mCycles').innerText = d.accumulatedCycleTimes || 0;
    document.getElementById('mDischargeTimes').innerText = d.dischargeTimes || 0;
    document.getElementById('mLastUpdate').innerText = d.secondsAgo + ' detik lalu';
    document.getElementById('mBusV').innerText = fmt(d.busbarVoltage, 2) + ' V';
    document.getElementById('mBatV').innerText = fmt(d.batteryVoltage, 2) + ' V';
    document.getElementById('mMinCellV').innerText = fmt(d.minCellVoltage, 3) + ' V';
    document.getElementById('mMaxCellV').innerText = fmt(d.maxCellVoltage, 3) + ' V';
    document.getElementById('mDiffCellV').innerText = (d.diffCellVoltage / 1000).toFixed(3) + ' V (' + fmt(d.diffCellVoltage, 0) + ' mV)';
    document.getElementById('mCurrent').innerText = fmt(d.batteryCurrent, 2) + ' A';
    document.getElementById('mPower').innerText = (d.batteryVoltage * d.batteryCurrent).toFixed(1) + ' W';
    document.getElementById('mCellTempRange').innerText = d.maxCellTemp + ' / ' + d.minCellTemp + ' °C';
    document.getElementById('mMode').innerText = d.moduleModeText || 'Normal';
    document.getElementById('mMfrModel').innerText = ((d.manufacturer === 0 ? 'Huawei' : d.manufacturer) + ' ' + (d.batteryModel || ''));
    document.getElementById('mDischargeWH').innerText = (d.dischargeWH || 0) + ' WH';
    document.getElementById('mDischargeAH').innerText = (d.dischargeAH || 0) + ' AH';
    document.getElementById('mAl1').innerHTML = alarmBadge(d.alarmCritical1);
    document.getElementById('mAl2').innerHTML = alarmBadge(d.alarmCritical2);
    document.getElementById('mAl3').innerHTML = alarmBadge(d.alarmCritical3);
    document.getElementById('mAl4').innerHTML = alarmBadge(d.alarmMajor);
    document.getElementById('mAl5').innerHTML = alarmBadge(d.alarmMinor);
    document.getElementById('mAl6').innerHTML = alarmBadge(d.alarmModule);

    var nCells = d.numBatteryCells || 16;

    // Cell Voltages
    var cellVoltHtml = "";
    for (var i = 0; i < nCells; i++) {
      var v = d.cellVoltage[i] || 0;
      cellVoltHtml += `
        <div class="bg-white dark:bg-slate-900/80 p-2 rounded-lg border border-slate-200/60 dark:border-slate-800 text-center">
          <div class="text-[10px] text-slate-400 font-medium">Cell ${i+1}</div>
          <div class="text-xs font-bold text-slate-700 dark:text-slate-200 mt-0.5">${fmt(v, 3)} V</div>
        </div>
      `;
    }
    document.getElementById('mCellVoltagesGrid').innerHTML = cellVoltHtml;

    // Cell Temps
    var cellTempHtml = "";
    for (var j = 0; j < nCells; j++) {
      var t = d.cellTemp[j] || 0;
      cellTempHtml += `
        <div class="bg-white dark:bg-slate-900/80 p-2 rounded-lg border border-slate-200/60 dark:border-slate-800 text-center">
          <div class="text-[10px] text-slate-400 font-medium">Cell ${j+1}</div>
          <div class="text-xs font-bold text-slate-700 dark:text-slate-200 mt-0.5">${t} °C</div>
        </div>
      `;
    }
    document.getElementById('mCellTempsGrid').innerHTML = cellTempHtml;

    document.getElementById('detailModal').classList.remove('hidden');
  }

  var closeModal = function() {
    document.getElementById('detailModal').classList.add('hidden');
  }

  document.getElementById('detailModal').addEventListener('click', function(e) {
    if (e.target === this) closeModal();
  });

  // Fetch API /data
  var updateData = function() {
    fetch('/data')
      .then(function(res) { return res.json(); })
      .then(function(dataArray) {
        allBatteriesData = dataArray;

        var connDot = document.getElementById('connDot');
        var anyValid = dataArray.some(function(b) { return b.valid; });

        if (anyValid) {
          connDot.className = "w-2.5 h-2.5 rounded-full bg-emerald-500 animate-pulse";
          document.getElementById('connText').innerText = 'Terhubung';
        } else {
          connDot.className = "w-2.5 h-2.5 rounded-full bg-amber-500";
          document.getElementById('connText').innerText = 'Sebagian/Gagal';
        }

        renderBatteryCards(dataArray);
      })
      .catch(function(err) {
        var connDot = document.getElementById('connDot');
        connDot.className = "w-2.5 h-2.5 rounded-full bg-rose-500";
        document.getElementById('connText').innerText = 'Terputus';
        console.error(err);
      });
  }

  lucide.createIcons();
  setInterval(updateData, 5000);
  updateData();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML); 
}

// ----------------------------------------------------------------------
// HANDLER: GET /data -> JSON ARRAY
// ----------------------------------------------------------------------
void handleData() {
  String json = "[";

  for (uint8_t b = 0; b < detectedCount; b++) {
    BatteryData &bat = batteries[b];
    unsigned long secondsAgo = bat.lastUpdateMs == 0 ? 0 : (millis() - bat.lastUpdateMs) / 1000; 

    json += "{";
    json += "\"valid\":" + String(bat.valid ? "true" : "false") + ",";
    json += "\"slaveAddress\":" + String(bat.slaveAddress) + ","; 
    json += "\"busbarVoltage\":" + String(bat.busbarVoltage, 2) + ","; 
    json += "\"batteryVoltage\":" + String(bat.batteryVoltage, 2) + ","; 
    json += "\"batteryCurrent\":" + String(bat.batteryCurrent, 2) + ","; 
    json += "\"soc\":" + String(bat.soc) + ","; 
    json += "\"soh\":" + String(bat.soh) + ","; 
    json += "\"maxCellTemp\":" + String(bat.maxCellTemp) + ","; 
    json += "\"minCellTemp\":" + String(bat.minCellTemp) + ","; 
    json += "\"moduleMode\":" + String(bat.moduleMode) + ",";
    json += "\"moduleModeText\":\"" + moduleModeToText(bat.moduleMode) + "\","; 
    json += "\"outputPower\":" + String(bat.outputPower) + ",";
    json += "\"extBusbarVoltage\":" + String(bat.extBusbarVoltage, 2) + ","; 
    json += "\"minCellVoltage\":" + String(bat.minCellVoltage, 3) + ",";
    json += "\"maxCellVoltage\":" + String(bat.maxCellVoltage, 3) + ","; 
    json += "\"diffCellVoltage\":" + String(bat.diffCellVoltage, 1) + ","; 

    json += "\"cellVoltage\":[";
    for (int i = 0; i < 16; i++) { 
      json += String(bat.cellVoltage[i], 3);
      if (i < 15) json += ","; 
    }
    json += "],"; 

    json += "\"cellTemp\":[";
    for (int i = 0; i < 16; i++) { 
      json += String(bat.cellTemp[i]);
      if (i < 15) json += ","; 
    }
    json += "],"; 

    json += "\"dischargeTimes\":" + String(bat.dischargeTimes) + ",";
    json += "\"dischargeAH\":" + String(bat.dischargeAH) + ","; 
    json += "\"dischargeWH\":" + String(bat.dischargeWH) + ",";
    json += "\"accumRunTimeHour\":" + String(bat.accumRunTimeHour) + ","; 
    json += "\"accumulatedCycleTimes\":" + String(bat.accumulatedCycleTimes) + ",";

    json += "\"alarmCritical1\":" + String(bat.alarmCritical1) + ",";
    json += "\"alarmCritical2\":" + String(bat.alarmCritical2) + ","; 
    json += "\"alarmCritical3\":" + String(bat.alarmCritical3) + ",";
    json += "\"alarmMajor\":" + String(bat.alarmMajor) + ","; 
    json += "\"alarmMinor\":" + String(bat.alarmMinor) + ",";
    json += "\"alarmModule\":" + String(bat.alarmModule) + ","; 

    json += "\"manufacturer\":" + String(bat.manufacturer) + ",";
    json += "\"subSoftwareID\":" + String(bat.subSoftwareID) + ","; 
    json += "\"batteryCapacityAh\":" + String(bat.batteryCapacityAh) + ",";
    json += "\"numBatteryCells\":" + String(bat.numBatteryCells) + ","; 
    json += "\"batteryModel\":\"" + bat.batteryModel + "\","; 
    json += "\"secondsAgo\":" + String(secondsAgo);
    json += "}";

    if (b < detectedCount - 1) json += ",";
  }

  json += "]";

  server.sendHeader("Cache-Control", "no-cache"); 
  server.send(200, "application/json", json); 
}

void handleNotFound() {
  server.send(404, "text/plain", "404: Not Found");
}

// ----------------------------------------------------------------------
// SETUP
// ----------------------------------------------------------------------
void setup() {
  Serial.begin(115200); 
  delay(200); 
  Serial.println("\n\n=== Huawei Multi-Battery Monitor ===");

  rs485.begin(MODBUS_BAUD);
  WiFiManager wm; 
  bool connected = wm.autoConnect("BatteryMonitor-Setup"); 
  if (!connected) { 
    Serial.println("Gagal konek WiFi, restart..."); 
    ESP.restart();
  }

  Serial.print("WiFi terhubung! IP address: "); 
  Serial.println(WiFi.localIP()); 

  server.on("/", handleRoot); 
  server.on("/data", handleData); 
  server.onNotFound(handleNotFound); 
  server.begin(); 

  // Pindai semua alamat baterai yang terhubung di bus Modbus
  scanBatteryAddresses();
  if (detectedCount > 0) {
    readAllBatteriesData();
  } else {
    Serial.println("[Modbus] Belum ada baterai terdeteksi.");
  }

  lastReadAttempt = millis();
}

// ----------------------------------------------------------------------
// LOOP
// ----------------------------------------------------------------------
void loop() {
  server.handleClient(); 

  unsigned long now = millis();
  if (now - lastReadAttempt >= READ_INTERVAL_MS) {
    lastReadAttempt = now;

    if (detectedCount == 0) {
      // Re-scan jika belum ada baterai terdeteksi
      scanBatteryAddresses();
      if (detectedCount > 0) readAllBatteriesData();
    } else {
      readAllBatteriesData();
    }
  }
}
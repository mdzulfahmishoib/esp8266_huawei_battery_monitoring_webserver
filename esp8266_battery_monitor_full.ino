/*
  ===========================================================================
  HUAWEI LITHIUM BATTERY MODBUS MONITOR (FULL - ALL COLLECTING SIGNALS)
  ESP8266 (Wemos D1 Mini)
  ===========================================================================
  Berdasarkan dokumen: "Lithium Battery Modbus Communications Protocol"
                        Issue 1.02 (2019-10-15), Huawei
                        Model: ESM-4850A1 / ESM-48100A1
                        Tabel 8.1 "Collecting Signals" (SEMUA parameter)

  Konfigurasi HASIL TESTING:
  - Slave address           : 214 (default)
  - RS485 A                 : kabel BIRU
  - RS485 B                 : kabel PUTIH-BIRU
  - Baud                    : 9600 bps, 8N1

  Wiring:
    Modul RS485-TTL   ->  Wemos D1 Mini
    ---------------------------------------
    TXD (dari modul)  ->  GPIO14 (D5)  [RX_PIN]
    RXD (ke modul)    ->  GPIO12 (D6)  [TX_PIN]
    VCC                -> 3V3 (JANGAN 5V - bisa merusak GPIO ESP8266!)
    GND                -> GND
    A                   -> kabel BIRU dari bus RS485 baterai
    B                   -> kabel PUTIH-BIRU dari bus RS485 baterai

  Library yang dibutuhkan:
  - WiFiManager by tzapu   (https://github.com/tzapu/WiFiManager)
  - ESP8266WiFi, ESP8266WebServer, SoftwareSerial (bundled board ESP8266)
  ===========================================================================
*/

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WiFiManager.h>
#include <SoftwareSerial.h>

// ----------------------------------------------------------------------
// KONFIGURASI PIN & MODBUS
// ----------------------------------------------------------------------
#define TX_PIN            12    // GPIO12 (D6) -> RXD modul RS485-TTL
#define RX_PIN            14    // GPIO14 (D5) -> TXD modul RS485-TTL
#define MODBUS_BAUD       9600
#define SLAVE_ADDRESS     214   // hasil testing: 214 (0xD6)
#define MODBUS_TIMEOUT_MS 500

SoftwareSerial rs485(RX_PIN, TX_PIN);
ESP8266WebServer server(80);

// ----------------------------------------------------------------------
// STRUKTUR DATA - SELURUH TABEL 8.1 COLLECTING SIGNALS
// ----------------------------------------------------------------------
struct BatteryData {
  bool valid = false;
  unsigned long lastUpdateMs = 0;

  // --- Basic readings (0x0000-0x000E) ---
  float    busbarVoltage   = 0;   // V,   0x0000, x0.01
  float    batteryVoltage  = 0;   // V,   0x0001, x0.01
  float    batteryCurrent  = 0;   // A,   0x0002, x0.01, signed
  uint16_t soc              = 0;  // %,   0x0003
  uint16_t soh              = 0;  // %,   0x0004
  int16_t  maxCellTemp      = 0;  // C,   0x0005
  int16_t  minCellTemp      = 0;  // C,   0x0006
  uint16_t moduleMode       = 0xFFFF; // 0x000E

  // --- Cell temperature 1-16 (0x0012-0x0021) ---
  int16_t cellTemp[16] = {0};     // index 0 = Cell1 ... index 15 = Cell16

  // --- Cell voltage 1-16 (0x0022-0x0031) ---
  float cellVoltage[16] = {0};    // V, x0.001

  // --- Dihitung dari cellVoltage[] (TIDAK ADA register khusus di dokumen) ---
  float minCellVoltage  = 0;      // V, nilai terkecil dari cellVoltage[]
  float maxCellVoltage  = 0;      // V, nilai terbesar dari cellVoltage[]
  float diffCellVoltage = 0;      // mV, (maxCellVoltage - minCellVoltage) * 1000

  // --- Statistics ---
  uint32_t dischargeTimes   = 0;  // Times, 0x0042-0x0043
  uint32_t dischargeAH      = 0;  // AH,    0x0044-0x0045
  uint32_t dischargeWH      = 0;  // WH,    0x0342-0x0343
  uint32_t accumRunTimeHour = 0;  // Hour,  0x0209-0x020A

  // --- Alarms (bit-mapped) ---
  uint16_t alarmCritical1 = 0;    // 0x0046
  uint16_t alarmCritical2 = 0;    // 0x0047
  uint16_t alarmCritical3 = 0;    // 0x0320 (hanya valid jika numCells>16)
  uint16_t alarmMajor     = 0;    // 0x0048
  uint16_t alarmMinor     = 0;    // 0x0049
  uint16_t alarmModule    = 0;    // 0x004A

  // --- Device info ---
  uint16_t manufacturer      = 0; // 0x0105 (0=Huawei)
  uint16_t subSoftwareID     = 0; // 0x0106
  uint16_t batteryCapacityAh = 0; // 0x0107
  uint16_t numBatteryCells   = 0; // 0x010F
  uint16_t outputPower       = 0; // 0x0204, W
  float    extBusbarVoltage  = 0; // 0x0205, V, x0.01
  String   batteryModel      = ""; // 0x0332-0x033D, ASCII

  // status tiap blok pembacaan, untuk debugging di web
  bool blockOk[8] = {false, false, false, false, false, false, false, false};
};

BatteryData battery;

const unsigned long READ_INTERVAL_MS = 5000;  // 5 detik (banyak register dibaca)
unsigned long lastReadAttempt = 0;

// ----------------------------------------------------------------------
// CRC16 MODBUS
// ----------------------------------------------------------------------
uint16_t modbusCRC16(const uint8_t *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (int i = 0; i < 8; i++) {
      if (crc & 0x0001) { crc >>= 1; crc ^= 0xA001; }
      else { crc >>= 1; }
    }
  }
  return crc;
}

// ----------------------------------------------------------------------
// BACA N REGISTER MULAI DARI startAddr, SIMPAN KE regOut. RETURN true/false.
// ----------------------------------------------------------------------
bool modbusReadRegisters(uint16_t startAddr, uint16_t numRegs, uint16_t *regOut) {
  uint8_t request[8];
  request[0] = SLAVE_ADDRESS;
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

  if (idx < 5) return false;
  if (response[1] == (0x03 | 0x80)) return false;  // exception response
  if (response[1] != 0x03) return false;

  uint8_t byteCount = response[2];
  int expectedLen = 3 + byteCount + 2;
  if (idx < expectedLen) return false;

  uint16_t receivedCRC = response[expectedLen - 2] | (response[expectedLen - 1] << 8);
  uint16_t calcCRC = modbusCRC16(response, expectedLen - 2);
  if (receivedCRC != calcCRC) return false;

  int numRegsReceived = byteCount / 2;
  for (int i = 0; i < numRegsReceived && i < numRegs; i++) {
    uint16_t hi = response[3 + i * 2];
    uint16_t lo = response[3 + i * 2 + 1];
    regOut[i] = (hi << 8) | lo;
  }

  return true;
}

// ----------------------------------------------------------------------
// DECODE STRING ASCII DARI REGISTER (untuk "Report battery model")
// ----------------------------------------------------------------------
String decodeAsciiRegisters(uint16_t *regs, int count) {
  String result = "";
  for (int i = 0; i < count; i++) {
    if (regs[i] == 0xFFFF) break;  // padding/terminator
    uint8_t hi = (regs[i] >> 8) & 0xFF;
    uint8_t lo = regs[i] & 0xFF;
    if (hi >= 0x20 && hi <= 0x7E) result += (char)hi;
    if (lo >= 0x20 && lo <= 0x7E) result += (char)lo;
  }
  return result;
}

// ----------------------------------------------------------------------
// BACA SELURUH DATA BATERAI (9 BLOK MODBUS) & UPDATE STRUCT battery
// ----------------------------------------------------------------------
void readBatteryData() {
  uint16_t regs[32];
  bool ok;
  int blockIdx = 0;

  // --- Blok 1: 0x0000-0x000E (15 reg) - basic readings + module mode ---
  ok = modbusReadRegisters(0x0000, 15, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.busbarVoltage  = regs[0] * 0.01f;
    battery.batteryVoltage = regs[1] * 0.01f;
    battery.batteryCurrent = ((int16_t)regs[2]) * 0.01f;
    battery.soc             = regs[3];
    battery.soh             = regs[4];
    battery.maxCellTemp     = (int16_t)regs[5];
    battery.minCellTemp     = (int16_t)regs[6];
    battery.moduleMode      = regs[14];
  }
  delay(50);

  // --- Blok 2: 0x0012-0x0021 (16 reg) - Cell 1-16 temperature ---
  ok = modbusReadRegisters(0x0012, 16, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    for (int i = 0; i < 16; i++) {
      int16_t t = (int16_t)regs[i];
      if (t < -100 || t > 150) t = 0; // Filter nilai dummy/error (misal -999) menjadi 0
      battery.cellTemp[i] = t;
    }
  }
  delay(50);

  // --- Blok 3: 0x0022-0x0031 (16 reg) - Cell 1-16 voltage ---
  ok = modbusReadRegisters(0x0022, 16, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    for (int i = 0; i < 16; i++) {
      if (regs[i] == 0xFFFF) {
        battery.cellVoltage[i] = 0.0f; // Filter nilai tak hingga/terputus (0xFFFF = open circuit)
      } else {
        battery.cellVoltage[i] = regs[i] * 0.001f;
      }
    }
  }
  delay(50);

  // --- Blok 4: 0x0042-0x004A (9 reg) - statistik + alarm 1,2,major,minor,module ---
  ok = modbusReadRegisters(0x0042, 9, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.dischargeTimes  = ((uint32_t)regs[0] << 16) | regs[1];
    battery.dischargeAH     = ((uint32_t)regs[2] << 16) | regs[3];
    battery.alarmCritical1  = regs[4];
    battery.alarmCritical2  = regs[5];
    battery.alarmMajor      = regs[6];
    battery.alarmMinor      = regs[7];
    battery.alarmModule     = regs[8];
  }
  delay(50);

  // --- Blok 5: 0x0101-0x010F (15 reg) - versi, device info, kapasitas, jumlah cell ---
  ok = modbusReadRegisters(0x0101, 15, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.manufacturer      = regs[4];  // 0x0105
    battery.subSoftwareID     = regs[5];  // 0x0106
    battery.batteryCapacityAh = regs[6];  // 0x0107
    battery.numBatteryCells   = regs[14]; // 0x010F
  }
  delay(50);

  // --- Blok 6: 0x0204-0x020A (7 reg) - output power, ext busbar V, running time ---
  ok = modbusReadRegisters(0x0204, 7, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.outputPower      = regs[0];         // 0x0204
    battery.extBusbarVoltage = regs[1] * 0.01f;  // 0x0205
    battery.accumRunTimeHour = ((uint32_t)regs[5] << 16) | regs[6]; // 0x0209-0x020A
  }
  delay(50);

  // Blok 7 (0x0300-0x0317) untuk Cell 17-24 dihapus sesuai permintaan
  // langsung lanjut ke blok selanjutnya

  // --- Blok 8: 0x0320 (1 reg) - critical alarm status 3 ---
  ok = modbusReadRegisters(0x0320, 1, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.alarmCritical3 = regs[0];
  }
  delay(50);

  // --- Blok 9: 0x0332-0x0343 (18 reg) - battery model (ASCII) + discharge WH ---
  ok = modbusReadRegisters(0x0332, 18, regs);
  battery.blockOk[blockIdx++] = ok;
  if (ok) {
    battery.batteryModel = decodeAsciiRegisters(regs, 12);          // 0x0332-0x033D
    battery.dischargeWH  = ((uint32_t)regs[16] << 16) | regs[17];   // 0x0342-0x0343
  }

  // --- Hitung Min Cell / Max Cell / Diff Cell dari array cellVoltage[] ---
  // Tidak ada register khusus di dokumen untuk nilai ini, jadi dihitung
  // di sini dari seluruh cell voltage yang valid (sesuai numBatteryCells).
  {
    int nCells = battery.numBatteryCells;
    if (nCells < 1 || nCells > 24) nCells = 16;  // fallback jika register 0x010F belum terbaca

    float minV = 999.0f, maxV = -999.0f;
    for (int i = 0; i < nCells; i++) {
      float v = battery.cellVoltage[i];
      if (v <= 0.0f) continue;  // lewati cell yang belum terbaca (masih 0)
      if (v < minV) minV = v;
      if (v > maxV) maxV = v;
    }
    if (maxV >= minV) {
      battery.minCellVoltage  = minV;
      battery.maxCellVoltage  = maxV;
      battery.diffCellVoltage = (maxV - minV) * 1000.0f;  // ke mV
    }
  }

  // valid jika minimal blok utama (basic + cell data) berhasil
  battery.valid = battery.blockOk[0] && battery.blockOk[1] && battery.blockOk[2];
  if (battery.valid) battery.lastUpdateMs = millis();

  Serial.print("[Modbus] Blocks OK: ");
  for (int i = 0; i < 8; i++) Serial.print(battery.blockOk[i] ? "1" : "0");
  Serial.printf(" | V=%.2fV I=%.2fA SOC=%u%% Cells=%u Model=%s\n",
                battery.batteryVoltage, battery.batteryCurrent, battery.soc,
                battery.numBatteryCells, battery.batteryModel.c_str());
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
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Huawei Lithium Battery Monitor - Full Data</title>
<style>
  * { box-sizing: border-box; }
  body {
    font-family: 'Segoe UI', Arial, sans-serif;
    background: #0f172a;
    color: #e2e8f0;
    margin: 0;
    padding: 16px;
  }
  h1 { text-align: center; font-size: 20px; color: #38bdf8; margin-bottom: 2px; }
  .subtitle { text-align: center; color: #94a3b8; font-size: 12px; margin-bottom: 16px; }
  .status-bar { text-align: center; margin-bottom: 18px; font-size: 12px; }
  .dot { display:inline-block; width:9px; height:9px; border-radius:50%; margin-right:6px; background:#ef4444; }
  .dot.online { background: #22c55e; }
  .container { max-width: 1000px; margin: 0 auto; }
  .section {
    background: #1e293b;
    border: 1px solid #334155;
    border-radius: 12px;
    padding: 14px 16px;
    margin-bottom: 14px;
  }
  .section h2 {
    font-size: 14px;
    color: #38bdf8;
    margin: 0 0 10px 0;
    text-transform: uppercase;
    letter-spacing: 0.5px;
  }
  .grid-cards {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(130px, 1fr));
    gap: 10px;
  }
  .card {
    background: #0f172a;
    border-radius: 10px;
    padding: 10px;
    text-align: center;
    border: 1px solid #334155;
  }
  .card .label { font-size: 10.5px; color: #94a3b8; text-transform: uppercase; margin-bottom: 4px; }
  .card .value { font-size: 20px; font-weight: 700; color: #f1f5f9; }
  .card .unit { font-size: 11px; color: #64748b; margin-left: 2px; }

  .cell-grid {
    display: grid;
    grid-template-columns: repeat(auto-fill, minmax(70px, 1fr));
    gap: 6px;
  }
  .cell-item {
    background: #0f172a;
    border: 1px solid #334155;
    border-radius: 8px;
    padding: 6px 4px;
    text-align: center;
  }
  .cell-item .cnum { font-size: 9px; color: #64748b; }
  .cell-item .cval { font-size: 13px; font-weight: 600; color: #f1f5f9; }

  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  table td, table th { padding: 6px 8px; border-bottom: 1px solid #334155; text-align: left; }
  table th { color: #94a3b8; font-weight: 600; font-size: 11px; text-transform: uppercase; }

  .badge-ok { color: #22c55e; font-weight: 600; }
  .badge-alarm { color: #ef4444; font-weight: 700; }
  .footer { text-align: center; color: #475569; font-size: 11px; margin-top: 18px; }
</style>
</head>
<body>
  <h1>🔋 Huawei Lithium Battery Monitor</h1>
  <div class="subtitle">Full Collecting Signals (Tabel 8.1) &middot; Modbus RTU RS485</div>

  <div class="status-bar">
    <span id="connDot" class="dot"></span>
    <span id="connText">Menghubungkan...</span>
    &nbsp;|&nbsp; Update terakhir: <span id="lastUpdate">-</span>
  </div>

  <div class="container">

    <div class="section">
      <h2>Ringkasan Utama</h2>
      <div class="grid-cards">
        <div class="card"><div class="label">Tegangan Baterai</div><div class="value"><span id="vBattery">--</span><span class="unit">V</span></div></div>
        <div class="card"><div class="label">Tegangan Busbar</div><div class="value"><span id="vBusbar">--</span><span class="unit">V</span></div></div>
        <div class="card"><div class="label">Arus</div><div class="value"><span id="current">--</span><span class="unit">A</span></div></div>
        <div class="card"><div class="label">SOC</div><div class="value"><span id="soc">--</span><span class="unit">%</span></div></div>
        <div class="card"><div class="label">SOH</div><div class="value"><span id="soh">--</span><span class="unit">%</span></div></div>
        <div class="card"><div class="label">Suhu Max Cell</div><div class="value"><span id="tMax">--</span><span class="unit">°C</span></div></div>
        <div class="card"><div class="label">Suhu Min Cell</div><div class="value"><span id="tMin">--</span><span class="unit">°C</span></div></div>
        <div class="card"><div class="label">Mode</div><div class="value" style="font-size:16px" id="mode">--</div></div>
        <div class="card"><div class="label">Output Power</div><div class="value"><span id="outputPower">--</span><span class="unit">W</span></div></div>
        <div class="card"><div class="label">Ext. Busbar V</div><div class="value"><span id="extBusbar">--</span><span class="unit">V</span></div></div>
        <div class="card"><div class="label">Diff Cell</div><div class="value"><span id="diffCell">--</span><span class="unit">mV</span></div></div>
        <div class="card"><div class="label">Min Cell</div><div class="value"><span id="minCell">--</span><span class="unit">V</span></div></div>
        <div class="card"><div class="label">Max Cell</div><div class="value"><span id="maxCell">--</span><span class="unit">V</span></div></div>
      </div>
    </div>

    <div class="section">
      <h2>Tegangan Tiap Cell (V)</h2>
      <div class="cell-grid" id="cellVoltageGrid"></div>
    </div>

    <div class="section">
      <h2>Suhu Tiap Cell (°C)</h2>
      <div class="cell-grid" id="cellTempGrid"></div>
    </div>

    <div class="section">
      <h2>Statistik</h2>
      <div class="grid-cards">
        <div class="card"><div class="label">Discharge Times</div><div class="value"><span id="dischargeTimes">--</span></div></div>
        <div class="card"><div class="label">Discharge AH</div><div class="value"><span id="dischargeAH">--</span><span class="unit">AH</span></div></div>
        <div class="card"><div class="label">Discharge WH</div><div class="value"><span id="dischargeWH">--</span><span class="unit">WH</span></div></div>
        <div class="card"><div class="label">Running Time</div><div class="value" style="font-size: 15px;"><span id="runTime">--</span></div></div>
      </div>
    </div>

    <div class="section">
      <h2>Status Alarm</h2>
      <table>
        <tr><th>Nama</th><th>Register</th><th>Status</th></tr>
        <tr><td>Critical Alarm 1 (warning/fault)</td><td>0x0046</td><td id="al1">--</td></tr>
        <tr><td>Critical Alarm 2 (fault)</td><td>0x0047</td><td id="al2">--</td></tr>
        <tr><td>Critical Alarm 3 (fault, cell>16)</td><td>0x0320</td><td id="al3">--</td></tr>
        <tr><td>Major Alarm (protection)</td><td>0x0048</td><td id="al4">--</td></tr>
        <tr><td>Minor Alarm (warning)</td><td>0x0049</td><td id="al5">--</td></tr>
        <tr><td>Module Alarm</td><td>0x004A</td><td id="al6">--</td></tr>
      </table>
    </div>

    <div class="section">
      <h2>Informasi Perangkat</h2>
      <table>
        <tr><td>Model Baterai</td><td id="model">--</td></tr>
        <tr><td>Jumlah Cell</td><td id="numCells">-- Cell</td></tr>
        <tr><td>Kapasitas Baterai</td><td id="capacity">-- Ah</td></tr>
        <tr><td>Manufacturer</td><td id="mfr">--</td></tr>
      </table>
    </div>  

  </div>

  <div class="footer">ESP8266 Wemos D1 Mini &middot; Slave Address 214 &middot; Refresh 5 detik</div>

<script>
function fmt(v, d) { if (v === null || v === undefined) return "--"; return Number(v).toFixed(d); }
function alarmBadge(value) {
  if (value === 0) return '<span class="badge-ok">Normal</span>';
  return '<span class="badge-alarm">ALARM (0x' + value.toString(16).toUpperCase().padStart(4,'0') + ')</span>';
}

function buildCellGrid(containerId, arr, unit, decimals) {
  var el = document.getElementById(containerId);
  var html = "";
  for (var i = 0; i < arr.length; i++) {
    html += '<div class="cell-item"><div class="cnum">Cell ' + (i+1) + '</div><div class="cval">' + Number(arr[i]).toFixed(decimals) + unit + '</div></div>';
  }
  el.innerHTML = html;
}

function updateData() {
  fetch('/data')
    .then(function(res) { return res.json(); })
    .then(function(d) {
      document.getElementById('connDot').classList.toggle('online', d.valid);
      document.getElementById('connText').innerText = d.valid ? 'Terhubung ke Baterai' : 'Sebagian/Semua Blok Gagal Dibaca';

      document.getElementById('vBattery').innerText = fmt(d.batteryVoltage, 2);
      document.getElementById('vBusbar').innerText  = fmt(d.busbarVoltage, 2);
      document.getElementById('current').innerText  = fmt(d.batteryCurrent, 2);
      document.getElementById('soc').innerText      = d.soc;
      document.getElementById('soh').innerText      = d.soh;
      document.getElementById('tMax').innerText     = d.maxCellTemp;
      document.getElementById('tMin').innerText     = d.minCellTemp;
      document.getElementById('mode').innerText     = d.moduleModeText;
      document.getElementById('outputPower').innerText = d.outputPower;
      document.getElementById('extBusbar').innerText = fmt(d.extBusbarVoltage, 2);
      document.getElementById('diffCell').innerText = fmt(d.diffCellVoltage, 1);
      document.getElementById('minCell').innerText = fmt(d.minCellVoltage, 3);
      document.getElementById('maxCell').innerText = fmt(d.maxCellVoltage, 3);

      buildCellGrid('cellVoltageGrid', d.cellVoltage, 'V', 3);
      buildCellGrid('cellTempGrid', d.cellTemp, '°C', 0);

      document.getElementById('dischargeTimes').innerText = d.dischargeTimes;
      document.getElementById('dischargeAH').innerText = d.dischargeAH;
      document.getElementById('dischargeWH').innerText = d.dischargeWH;
      
      var jamTotal = d.accumRunTimeHour;
      var hari = Math.floor(jamTotal / 24);
      var jam = jamTotal % 24;
      document.getElementById('runTime').innerText = hari + " Hari, " + jam + " Jam, 0 Mnt";

      document.getElementById('al1').innerHTML = alarmBadge(d.alarmCritical1);
      document.getElementById('al2').innerHTML = alarmBadge(d.alarmCritical2);
      document.getElementById('al3').innerHTML = alarmBadge(d.alarmCritical3);
      document.getElementById('al4').innerHTML = alarmBadge(d.alarmMajor);
      document.getElementById('al5').innerHTML = alarmBadge(d.alarmMinor);
      document.getElementById('al6').innerHTML = alarmBadge(d.alarmModule);

      document.getElementById('model').innerText = d.batteryModel || '--';
      document.getElementById('numCells').innerText = d.numBatteryCells;
      document.getElementById('capacity').innerText = d.batteryCapacityAh + ' Ah';
      document.getElementById('mfr').innerText = (d.manufacturer === 0) ? 'Huawei' : d.manufacturer;

      document.getElementById('lastUpdate').innerText = d.secondsAgo + ' detik lalu';
    })
    .catch(function(err) {
      document.getElementById('connDot').classList.remove('online');
      document.getElementById('connText').innerText = 'Koneksi ke ESP8266 terputus';
      console.error(err);
    });
}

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
// HANDLER: GET /data -> JSON lengkap
// ----------------------------------------------------------------------
void handleData() {
  unsigned long secondsAgo = battery.lastUpdateMs == 0 ? 0 : (millis() - battery.lastUpdateMs) / 1000;

  String json = "{";
  json += "\"valid\":" + String(battery.valid ? "true" : "false") + ",";
  json += "\"busbarVoltage\":" + String(battery.busbarVoltage, 2) + ",";
  json += "\"batteryVoltage\":" + String(battery.batteryVoltage, 2) + ",";
  json += "\"batteryCurrent\":" + String(battery.batteryCurrent, 2) + ",";
  json += "\"soc\":" + String(battery.soc) + ",";
  json += "\"soh\":" + String(battery.soh) + ",";
  json += "\"maxCellTemp\":" + String(battery.maxCellTemp) + ",";
  json += "\"minCellTemp\":" + String(battery.minCellTemp) + ",";
  json += "\"moduleMode\":" + String(battery.moduleMode) + ",";
  json += "\"moduleModeText\":\"" + moduleModeToText(battery.moduleMode) + "\",";
  json += "\"outputPower\":" + String(battery.outputPower) + ",";
  json += "\"extBusbarVoltage\":" + String(battery.extBusbarVoltage, 2) + ",";
  json += "\"minCellVoltage\":" + String(battery.minCellVoltage, 3) + ",";
  json += "\"maxCellVoltage\":" + String(battery.maxCellVoltage, 3) + ",";
  json += "\"diffCellVoltage\":" + String(battery.diffCellVoltage, 1) + ",";

  json += "\"cellVoltage\":[";
  for (int i = 0; i < 16; i++) {
    json += String(battery.cellVoltage[i], 3);
    if (i < 15) json += ",";
  }
  json += "],";

  json += "\"cellTemp\":[";
  for (int i = 0; i < 16; i++) {
    json += String(battery.cellTemp[i]);
    if (i < 15) json += ",";
  }
  json += "],";

  json += "\"dischargeTimes\":" + String(battery.dischargeTimes) + ",";
  json += "\"dischargeAH\":" + String(battery.dischargeAH) + ",";
  json += "\"dischargeWH\":" + String(battery.dischargeWH) + ",";
  json += "\"accumRunTimeHour\":" + String(battery.accumRunTimeHour) + ",";

  json += "\"alarmCritical1\":" + String(battery.alarmCritical1) + ",";
  json += "\"alarmCritical2\":" + String(battery.alarmCritical2) + ",";
  json += "\"alarmCritical3\":" + String(battery.alarmCritical3) + ",";
  json += "\"alarmMajor\":" + String(battery.alarmMajor) + ",";
  json += "\"alarmMinor\":" + String(battery.alarmMinor) + ",";
  json += "\"alarmModule\":" + String(battery.alarmModule) + ",";

  json += "\"manufacturer\":" + String(battery.manufacturer) + ",";
  json += "\"subSoftwareID\":" + String(battery.subSoftwareID) + ",";
  json += "\"batteryCapacityAh\":" + String(battery.batteryCapacityAh) + ",";
  json += "\"numBatteryCells\":" + String(battery.numBatteryCells) + ",";
  json += "\"batteryModel\":\"" + battery.batteryModel + "\",";

  json += "\"blockOk\":[";
  for (int i = 0; i < 8; i++) {
    json += battery.blockOk[i] ? "true" : "false";
    if (i < 7) json += ",";
  }
  json += "],";

  json += "\"secondsAgo\":" + String(secondsAgo);
  json += "}";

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
  Serial.println("\n\n=== Huawei Lithium Battery Modbus Monitor (Full Data) ===");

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
  Serial.println("Web server dimulai. Buka http://" + WiFi.localIP().toString() + " di browser.");

  readBatteryData();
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
    readBatteryData();
  }
}

// =====================================================================
// monitoring_ph_lele.ino  -  SATU FILE (Perbaikan Sensor Suhu)
// Monitoring pH + suhu kolam lele (ESP32, Firebase RTDB)
// Logika alarm: suhu air > 35 C  ->  buzzer bunyi putus-putus
// Library: OneWire, DallasTemperature, LiquidCrystal_I2C, ArduinoJson v7
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <algorithm>
#include <cmath>

// ======================= RAHASIA (ISI SENDIRI) =======================
#define WIFI_SSID    "MHS-PNM"
#define WIFI_PASS    "sustainability"
#define FB_API_KEY   "AIzaSyATiti3Falo2eX_4X1OJ90O3I7PbqH146E"
#define FB_EMAIL     "esp32-kolam@example.com"
#define FB_PASSWORD  "kelompok-3IOT"
#define FB_DB_URL    "https://monitoring-ph-lele-default-rtdb.asia-southeast1.firebasedatabase.app"  // tanpa "/" di akhir

// ============================== CONFIG ===============================
#define NL "\n"
const char* const DEVICE_ID = "kolam-01";

// Pin
const uint8_t PIN_PH     = 34;
const uint8_t PIN_SUHU   = 4;
const uint8_t PIN_BUZZER = 25;
const uint8_t PIN_LED    = 2;
const uint8_t PIN_SDA    = 21;
const uint8_t PIN_SCL    = 22;

// LCD
const uint8_t LCD_ALAMAT = 0x27;
const uint8_t LCD_KOLOM  = 16;
const uint8_t LCD_BARIS  = 2;

// Waktu
const unsigned long INTERVAL_KIRIM_MS  = 15000;
const unsigned long BATAS_AMBIL_MS     = 300000;
const unsigned long WIFI_COBA_ULANG_MS = 10000;
const unsigned long WIFI_RESTART_MS    = 600000;
const uint16_t      HTTP_TIMEOUT_MS    = 10000;
const uint8_t       RIWAYAT_SETIAP     = 4;

// pH
const int   JUMLAH_SAMPEL = 30;
const int   BUANG_SAMPEL  = 5;
const float RASIO_PEMBAGI = 1.5f;
const float TEGANGAN_MIN  = 0.10f;
const float TEGANGAN_MAX  = 4.50f;
const float KAL_BAWAAN_V1 = 2.50f, KAL_BAWAAN_PH1 = 6.86f;
const float KAL_BAWAAN_V2 = 3.04f, KAL_BAWAAN_PH2 = 4.01f;

// Batas kualitas air
const float PH_MIN_LOKAL   = 6.5f;
const float PH_MAX_LOKAL   = 10.5f;
const float MARGIN_WASPADA = 0.3f;
const float SUHU_MIN_LOKAL = 20.0f;   // boleh diubah dari Firebase (suhu_min)

// ---------- ALARM SUHU ----------
const float         SUHU_ALARM_C       = 35.0f;  // di ATAS ini buzzer bunyi (tetap, tidak ikut Firebase)
const float         SUHU_HISTERESIS    = 0.5f;   // buzzer baru mati saat suhu <= 34.5 C
const uint8_t       SUHU_KONFIRMASI    = 2;      // 2 pembacaan berturut-turut (~2 detik)
const unsigned long SUHU_INTERVAL_MS   = 1000;   // suhu dicek tiap 1 detik di loop()
const unsigned long BUZZER_PERIODE_MS  = 500;    // bunyi 0,5 dtk, diam 0,5 dtk

// 0 = buzzer NPN (HIGH = bunyi). Isi 1 HANYA jika modul buzzer bunyi saat pin LOW.
#define BUZZER_AKTIF_LOW 0
// false = buzzer HANYA untuk suhu > 35 C. true = pH di luar batas juga membunyikan buzzer.
#define BUZZER_UNTUK_PH  false

// ============================ VARIABEL ===============================
static volatile bool  alarmAktif   = false;   // true = buzzer harus bunyi
static volatile bool  tesBuzzer    = false;   // perintah Serial 't'
static volatile bool  alarmPhAktif = false;   // dipakai hanya bila BUZZER_UNTUK_PH true

// Suhu (dibaca sinkron di loop, sama seperti sensor_suhu.h)
static bool          adaSuhuNow      = false;
static float         suhuNow         = 0.0f;
static uint8_t       suhuCntAtas     = 0;
static uint8_t       suhuGagal       = 0;
static unsigned long terakhirCekSuhu = 0;

// Batas dari Firebase
static String        idToken    = "";
static unsigned long tokenHabis = 0;
static float         phMin      = PH_MIN_LOKAL;
static float         phMax      = PH_MAX_LOKAL;
static float         suhuMin    = SUHU_MIN_LOKAL;

// Wi-Fi
static unsigned long wifiCobaTerakhir = 0;
static unsigned long wifiPutusSejak   = 0;

// LCD
static uint8_t alamatAktif = LCD_ALAMAT;
static LiquidCrystal_I2C lcd(LCD_ALAMAT, LCD_KOLOM, LCD_BARIS);
static bool lcdSiap = false;

// Sensor
static OneWire           oneWire(PIN_SUHU);
static DallasTemperature sensorSuhu(&oneWire);

struct Kalibrasi { float v1, ph1, v2, ph2; bool tersimpan; };
static Kalibrasi   kal;
static Preferences prefs;

// Siklus
unsigned long terakhirKirim    = 0;
unsigned long terakhirBatas    = 0;
bool          batasPernahAmbil = false;
uint16_t      nomorSiklus      = 0;
char          statusLalu[8]    = "normal";

// ============================= BUZZER ================================
static inline uint8_t levelBuzzer(bool bunyi) {
#if BUZZER_AKTIF_LOW
  return bunyi ? LOW : HIGH;
#else
  return bunyi ? HIGH : LOW;
#endif
}

// Task sendiri: pola bunyi tetap jalan walau loop() sedang menunggu HTTPS
static void tugasBuzzer(void*) {
  for (;;) {
    bool aktif = alarmAktif || tesBuzzer;
#if BUZZER_UNTUK_PH
    aktif = aktif || alarmPhAktif;
#endif
    bool nyala;
    if (tesBuzzer) nyala = true;
    else           nyala = aktif && ((millis() / BUZZER_PERIODE_MS) % 2 == 0);
    digitalWrite(PIN_BUZZER, levelBuzzer(nyala));
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

static void alarmTes() {
  Serial.printf("Tes buzzer: GPIO%d, aktif-LOW=%d, bunyi 1 detik..." NL,
                (int)PIN_BUZZER, (int)BUZZER_AKTIF_LOW);
  tesBuzzer = true;
  delay(1000);
  tesBuzzer = false;
  Serial.println("Tes selesai. Buzzer harus diam sekarang.");
}

// ========================== SENSOR SUHU ==============================
// Disamakan dengan sensor_suhu.h (sinkron tanpa task FreeRTOS)
static void suhuMulai() {
  sensorSuhu.begin();
  sensorSuhu.setResolution(10);    // 10 bit: konversi ~190 ms, akurasi 0,25 C
  Serial.printf("DS18B20: GPIO%d, terdeteksi: %u" NL, (int)PIN_SUHU, sensorSuhu.getDeviceCount());
  if (PIN_SUHU >= 6 && PIN_SUHU <= 11)
    Serial.printf("PERINGATAN: GPIO%d dipakai flash ESP32, JANGAN dipakai untuk sensor." NL, (int)PIN_SUHU);
  if (PIN_SUHU >= 34 && PIN_SUHU <= 39)
    Serial.printf("PERINGATAN: GPIO%d hanya input dan tidak bisa untuk OneWire." NL, (int)PIN_SUHU);
}

static bool suhuBaca(float &celsius) {
  const char* alasan = "belum dibaca";
  for (uint8_t i = 0; i < 3; i++) {
    sensorSuhu.requestTemperatures();
    float c = sensorSuhu.getTempCByIndex(0);
    if (c == DEVICE_DISCONNECTED_C)        alasan = "tidak terdeteksi (-127): cek kabel, resistor 4,7k, pin";
    else if (c == 85.0f)                   alasan = "nilai reset 85: daya atau kabel tidak stabil";
    else if (c < -50.0f || c > 80.0f)      alasan = "di luar rentang wajar";
    else { celsius = c; return true; }
    delay(100);
  }
  Serial.printf("Sensor suhu gagal: %s" NL, alasan);
  return false;
}

// Dipanggil berkala di loop() tiap 1 detik
static void suhuJaga() {
  if (millis() - terakhirCekSuhu < SUHU_INTERVAL_MS) return;
  terakhirCekSuhu = millis();

  float c;
  if (suhuBaca(c)) {
    suhuGagal  = 0;
    suhuNow    = c;
    adaSuhuNow = true;
    if (c > SUHU_ALARM_C) {
      if (suhuCntAtas < 255) suhuCntAtas++;
      if (suhuCntAtas >= SUHU_KONFIRMASI) alarmAktif = true;
    } else {
      suhuCntAtas = 0;
      if (c <= SUHU_ALARM_C - SUHU_HISTERESIS) alarmAktif = false;
    }
  } else {
    if (suhuGagal < 255) suhuGagal++;
    if (suhuGagal >= 3) adaSuhuNow = false;
  }
}

// ========================== SENSOR pH ================================
static void kalMuat() {
  if (prefs.isKey("v1") && prefs.isKey("p1") && prefs.isKey("v2") && prefs.isKey("p2")) {
    float v1 = prefs.getFloat("v1", NAN), p1 = prefs.getFloat("p1", NAN);
    float v2 = prefs.getFloat("v2", NAN), p2 = prefs.getFloat("p2", NAN);
    if (!std::isnan(v1) && !std::isnan(p1) && !std::isnan(v2) && !std::isnan(p2) &&
        fabsf(v2 - v1) >= 0.05f) {
      kal = {v1, p1, v2, p2, true};
      return;
    }
  }
  kal = {KAL_BAWAAN_V1, KAL_BAWAAN_PH1, KAL_BAWAAN_V2, KAL_BAWAAN_PH2, false};
}

static void phMulai() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_PH, ADC_11db);
  prefs.begin("kal-ph", false);
  kalMuat();
}

static float bacaTegangan() {
  int mv[JUMLAH_SAMPEL];
  for (int i = 0; i < JUMLAH_SAMPEL; i++) {
    mv[i] = analogReadMilliVolts(PIN_PH);
    delay(10);
  }
  std::sort(mv, mv + JUMLAH_SAMPEL);
  long jumlah = 0;
  for (int i = BUANG_SAMPEL; i < JUMLAH_SAMPEL - BUANG_SAMPEL; i++) jumlah += mv[i];
  float rataMv = jumlah / float(JUMLAH_SAMPEL - 2 * BUANG_SAMPEL);
  return (rataMv / 1000.0f) * RASIO_PEMBAGI;
}

static bool teganganValid(float v) { return v >= TEGANGAN_MIN && v <= TEGANGAN_MAX; }

static float teganganKePh(float v) {
  float kemiringan = (kal.ph2 - kal.ph1) / (kal.v2 - kal.v1);
  return kal.ph1 + kemiringan * (v - kal.v1);
}

static void kalTampil() {
  Serial.printf("Kalibrasi (%s)" NL, kal.tersimpan ? "milik sendiri" : "BAWAAN - belum dikalibrasi!");
  Serial.printf("  Titik 1: pH %.2f = %.3f V" NL, kal.ph1, kal.v1);
  Serial.printf("  Titik 2: pH %.2f = %.3f V" NL, kal.ph2, kal.v2);
}

static void kalSimpan(int n, float phBuffer, float v) {
  if (!teganganValid(v)) {
    Serial.println("Tegangan tidak valid. Periksa sensor, lalu ulangi.");
    return;
  }
  prefs.putFloat(n == 1 ? "v1" : "v2", v);
  prefs.putFloat(n == 1 ? "p1" : "p2", phBuffer);
  Serial.printf("Titik %d tersimpan: pH %.2f = %.3f V" NL, n, phBuffer, v);
  kalMuat();
  if (!kal.tersimpan) {
    Serial.println("Lanjutkan dengan titik satunya lagi.");
  } else if (fabsf(kal.v2 - kal.v1) < 0.05f || fabsf(kal.ph2 - kal.ph1) < 1.0f) {
    Serial.println("PERINGATAN: dua titik terlalu berdekatan. Ulangi dengan buffer berbeda.");
    prefs.clear();
    kalMuat();
  } else {
    Serial.println("Kalibrasi lengkap dan aktif.");
    kalTampil();
  }
}

static void kalReset() {
  prefs.clear();
  kalMuat();
  Serial.println("Kalibrasi dihapus, kembali ke nilai bawaan.");
}

// ============================ Wi-Fi ==================================
static void wifiMulai() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Menghubungkan Wi-Fi");
  unsigned long mulai = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - mulai < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("Terhubung, IP %s, sinyal %d dBm" NL, WiFi.localIP().toString().c_str(), WiFi.RSSI());
  else
    Serial.println("Belum terhubung. Akan dicoba lagi otomatis.");
}

static void wifiJaga() {
  bool tersambung = (WiFi.status() == WL_CONNECTED);
  digitalWrite(PIN_LED, tersambung ? HIGH : LOW);
  unsigned long sekarang = millis();
  if (tersambung) { wifiPutusSejak = 0; return; }
  if (wifiPutusSejak == 0) wifiPutusSejak = sekarang;

  if (sekarang - wifiCobaTerakhir >= WIFI_COBA_ULANG_MS) {
    wifiCobaTerakhir = sekarang;
    Serial.println("Wi-Fi putus, mencoba menyambung ulang...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
  if (sekarang - wifiPutusSejak >= WIFI_RESTART_MS) {
    Serial.println("Wi-Fi putus lebih dari 10 menit, restart perangkat.");
    delay(200);
    ESP.restart();
  }
}

// ============================== LCD ==================================
static bool cekAlamatI2C(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

static uint8_t cariAlamatI2C() {
  if (cekAlamatI2C(LCD_ALAMAT)) return LCD_ALAMAT;
  if (cekAlamatI2C(0x27)) return 0x27;
  if (cekAlamatI2C(0x3F)) return 0x3F;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++)
    if (cekAlamatI2C(addr)) return addr;
  return 0;
}

static void pasangInstanceLcd(uint8_t addr) {
  alamatAktif = addr;
  lcd = LiquidCrystal_I2C(addr, LCD_KOLOM, LCD_BARIS);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcdSiap = true;
}

static void lcdMulai() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  uint8_t ditemukan = cariAlamatI2C();
  if (ditemukan != 0) {
    pasangInstanceLcd(ditemukan);
    Serial.printf("LCD 16x2 aktif di alamat I2C: 0x%02X" NL, alamatAktif);
  } else {
    lcdSiap = false;
    Serial.println("LCD 16x2 tidak terdeteksi di bus I2C. Cek SDA(21), SCL(22), VCC, GND.");
  }
}

static bool pastikanLcdAktif() {
  if (!lcdSiap || !cekAlamatI2C(alamatAktif)) {
    uint8_t ditemukan = cariAlamatI2C();
    if (ditemukan == 0) { lcdSiap = false; return false; }
    pasangInstanceLcd(ditemukan);
  }
  lcd.backlight();
  return true;
}

static void lcdPesan(const char* b1, const char* b2 = "") {
  if (!pastikanLcdAktif()) return;
  char baris1[17], baris2[17];
  snprintf(baris1, sizeof(baris1), "%-16.16s", b1 ? b1 : "");
  snprintf(baris2, sizeof(baris2), "%-16.16s", b2 ? b2 : "");
  lcd.setCursor(0, 0); lcd.print(baris1);
  lcd.setCursor(0, 1); lcd.print(baris2);
}

static const char* labelStatus(const char* st) {
  if (!st) return "NORMAL";
  if (strcmp(st, "danger") == 0)  return "BAHAYA!";
  if (strcmp(st, "warning") == 0) return "WASPADA";
  return "NORMAL";
}

static void lcdData(float ph, bool adaSuhu, float suhu, const char* status,
                    bool wifiOk, bool fbOk, bool suhuTinggi) {
  if (!pastikanLcdAktif()) return;
  char s[8], b1[17], b2[17];
  if (adaSuhu) snprintf(s, sizeof(s), "%4.1f", suhu);
  else         snprintf(s, sizeof(s), "--.-");
  snprintf(b1, sizeof(b1), "pH:%-5.2f T:%sC", ph, s);
  if (suhuTinggi) snprintf(b2, sizeof(b2), "SUHU TINGGI!    ");
  else            snprintf(b2, sizeof(b2), "%-8s%s %s ", labelStatus(status),
                           wifiOk ? "WiFi" : "----", fbOk ? "FB" : "--");
  lcd.setCursor(0, 0); lcd.print(b1);
  lcd.setCursor(0, 1); lcd.print(b2);
}

// ============================ FIREBASE ===============================
static int httpsKirim(const char* metode, const String& url, const String& isi, String& balasan) {
  WiFiClientSecure klien;
  klien.setInsecure();   // HANYA PENGEMBANGAN
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  if (!http.begin(klien, url)) return -1;
  int kode;
  if (strcmp(metode, "GET") == 0) {
    kode = http.GET();
  } else {
    http.addHeader("Content-Type", "application/json");
    kode = http.sendRequest(metode, isi);
  }
  if (kode > 0) balasan = http.getString();
  http.end();
  return kode;
}

static bool fbLogin() {
  String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") + FB_API_KEY;
  JsonDocument req;
  req["email"] = FB_EMAIL;
  req["password"] = FB_PASSWORD;
  req["returnSecureToken"] = true;
  String isi, balas;
  serializeJson(req, isi);

  int kode = httpsKirim("POST", url, isi, balas);
  if (kode != 200) {
    Serial.printf("Login Firebase gagal (kode %d). Cek API key, email, password." NL, kode);
    return false;
  }
  JsonDocument res;
  if (deserializeJson(res, balas)) return false;
  const char* tok = res["idToken"] | "";
  idToken = tok;
  if (idToken.length() == 0) {
    Serial.println("Login Firebase gagal: idToken kosong.");
    return false;
  }
  long detik = res["expiresIn"].as<String>().toInt();
  if (detik <= 300) detik = 3600;
  tokenHabis = millis() + (unsigned long)(detik - 300) * 1000UL;
  Serial.println("Login Firebase berhasil.");
  return true;
}

static bool fbSiap() {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (idToken.length() == 0 || (long)(millis() - tokenHabis) >= 0) return fbLogin();
  return true;
}

static String fbUrl(const char* path) {
  return String(FB_DB_URL) + "/devices/" + DEVICE_ID + "/" + path + ".json?auth=" + idToken;
}

static bool fbTulis(const char* metode, const char* path, JsonDocument& d) {
  if (!fbSiap()) return false;
  String isi, balas;
  serializeJson(d, isi);
  int kode = httpsKirim(metode, fbUrl(path), isi, balas);
  if (kode == 401 || kode == 403) {
    idToken = "";
    Serial.println("Firebase menolak tulis. Cek Rules dan UID akun ESP32.");
  } else if (kode != 200) {
    Serial.printf("Firebase gagal (kode %d)" NL, kode);
  }
  return kode == 200;
}

static bool fbAmbilBatas() {
  if (!fbSiap()) return false;
  String balas;
  int kode = httpsKirim("GET", fbUrl("config"), "", balas);
  if (kode != 200) return false;
  if (balas == "null") return true;

  JsonDocument d;
  if (deserializeJson(d, balas)) return false;
  float a = d["ph_min"].isNull() ? phMin : d["ph_min"].as<float>();
  float b = d["ph_max"].isNull() ? phMax : d["ph_max"].as<float>();
  if (a >= 0 && b <= 14 && a < b) { phMin = a; phMax = b; }
  float sa = d["suhu_min"].isNull() ? suhuMin : d["suhu_min"].as<float>();
  if (sa > -10 && sa < SUHU_ALARM_C) suhuMin = sa;
  Serial.printf("Batas: pH %.2f - %.2f | suhu %.1f - %.1f C (alarm tetap)" NL,
                phMin, phMax, suhuMin, SUHU_ALARM_C);
  return true;
}

static bool fbKirimLatest(float ph, float v, bool adaSuhu, float suhu, const char* status, bool alarm) {
  JsonDocument d;
  d["ph"]      = roundf(ph * 100) / 100.0f;
  d["voltage"] = roundf(v * 1000) / 1000.0f;
  if (adaSuhu) d["suhu"] = roundf(suhu * 10) / 10.0f;
  d["rssi"]    = WiFi.RSSI();
  d["status"]  = status;
  d["alarm"]   = alarm;
  d["ts"][".sv"] = "timestamp";
  return fbTulis("PUT", "latest", d);
}

static bool fbKirimRiwayat(float ph, bool adaSuhu, float suhu, const char* status) {
  JsonDocument d;
  d["ph"] = roundf(ph * 100) / 100.0f;
  if (adaSuhu) d["suhu"] = roundf(suhu * 10) / 10.0f;
  d["status"] = status;
  d["ts"][".sv"] = "timestamp";
  return fbTulis("POST", "readings", d);
}

static bool fbKirimAlert(const char* level, float ph, const char* pesan) {
  JsonDocument d;
  d["level"]   = level;
  d["ph"]      = roundf(ph * 100) / 100.0f;
  d["message"] = pesan;
  d["ts"][".sv"] = "timestamp";
  return fbTulis("POST", "alerts", d);
}

// ============================ LOGIKA UTAMA ===========================
static const char* hitungStatus(float ph, bool adaSuhu, float suhu) {
  if (ph < phMin || ph > phMax) return "danger";
  if (adaSuhu && (suhu > SUHU_ALARM_C || suhu < suhuMin)) return "danger";
  if (ph < phMin + MARGIN_WASPADA || ph > phMax - MARGIN_WASPADA) return "warning";
  return "normal";
}

static void tampilBantuan() {
  Serial.println("Perintah: v | 1 <pH buffer> | 2 <pH buffer> | c | r | t (tes buzzer)");
}

static void perintahSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  s.replace(',', '.');
  if (s.length() == 0) return;
  char c = s.charAt(0);
  if (c == 'v') {
    float v = bacaTegangan();
    Serial.printf("Tegangan modul: %.3f V | pH: %.2f" NL, v, teganganKePh(v));
  } else if (c == '1' || c == '2') {
    uint16_t awal = 1;
    while (awal < s.length() && !isDigit(s.charAt(awal))) awal++;
    float phBuffer = s.substring(awal).toFloat();
    if (phBuffer <= 0 || phBuffer >= 14) {
      Serial.println("Format: 1 6.86  atau  2 9.18");
      return;
    }
    kalSimpan(c - '0', phBuffer, bacaTegangan());
  } else if (c == 'c') {
    kalTampil();
  } else if (c == 'r') {
    kalReset();
  } else if (c == 't') {
    alarmTes();
  } else {
    tampilBantuan();
  }
}

static void siklusPengukuran() {
  // 1. Segarkan batas dari Firebase
  if (!batasPernahAmbil || millis() - terakhirBatas >= BATAS_AMBIL_MS) {
    if (fbAmbilBatas()) { batasPernahAmbil = true; terakhirBatas = millis(); }
  }

  // Baca suhu terbaru secara langsung agar selalu sinkron saat kirim data
  float c;
  if (suhuBaca(c)) {
    suhuGagal  = 0;
    suhuNow    = c;
    adaSuhuNow = true;
    if (c > SUHU_ALARM_C) {
      if (suhuCntAtas < 255) suhuCntAtas++;
      if (suhuCntAtas >= SUHU_KONFIRMASI) alarmAktif = true;
    } else {
      suhuCntAtas = 0;
      if (c <= SUHU_ALARM_C - SUHU_HISTERESIS) alarmAktif = false;
    }
  }

  bool  adaSuhu    = adaSuhuNow;
  float suhu       = suhuNow;
  bool  suhuTinggi = alarmAktif;

  // 2. Ukur pH
  float v = bacaTegangan();
  if (!teganganValid(v)) {
    alarmPhAktif = false;
    Serial.printf("Sensor pH tidak terbaca (%.3f V). Periksa kabel dan BNC." NL, v);
    lcdPesan("Sensor pH ERROR", suhuTinggi ? "SUHU TINGGI!" : "Cek kabel BNC");
    return;
  }
  float ph = teganganKePh(v);
  if (ph < 0 || ph > 14) {
    alarmPhAktif = false;
    Serial.printf("pH %.2f di luar 0-14. Periksa kalibrasi." NL, ph);
    lcdPesan("pH di luar 0-14", suhuTinggi ? "SUHU TINGGI!" : "Cek kalibrasi");
    return;
  }

  // 3. Status
  const char* status = hitungStatus(ph, adaSuhu, suhu);
#if BUZZER_UNTUK_PH
  alarmPhAktif = (ph < phMin || ph > phMax);
#endif

  // 4. Kirim ke Firebase
  bool wifiOk = (WiFi.status() == WL_CONNECTED);
  bool fbOk = false;
  if (wifiOk) {
    fbOk = fbKirimLatest(ph, v, adaSuhu, suhu, status, suhuTinggi);
    if (fbOk && nomorSiklus % RIWAYAT_SETIAP == 0) fbKirimRiwayat(ph, adaSuhu, suhu, status);
    if (fbOk) {
      char pesan[80];
      bool bahayaBaru = strcmp(status, "danger") == 0 && strcmp(statusLalu, "danger") != 0;
      bool waspadaBaru = strcmp(status, "warning") == 0 && strcmp(statusLalu, "warning") != 0;
      if (bahayaBaru) {
        if (adaSuhu && suhu > SUHU_ALARM_C)
          snprintf(pesan, sizeof(pesan), "BAHAYA: suhu %.1f C di atas %.0f C", suhu, SUHU_ALARM_C);
        else if (adaSuhu && suhu < suhuMin)
          snprintf(pesan, sizeof(pesan), "BAHAYA: suhu %.1f C di bawah %.1f C", suhu, suhuMin);
        else
          snprintf(pesan, sizeof(pesan), "BAHAYA: pH %.2f di luar batas %.1f-%.1f", ph, phMin, phMax);
        fbKirimAlert("danger", ph, pesan);
      } else if (waspadaBaru) {
        snprintf(pesan, sizeof(pesan), "Waspada: pH %.2f mendekati batas %.1f-%.1f", ph, phMin, phMax);
        fbKirimAlert("warning", ph, pesan);
      }
      strlcpy(statusLalu, status, sizeof(statusLalu));
    }
  }

  // 5. Tampilkan
  lcdData(ph, adaSuhu, suhu, status, wifiOk, fbOk, suhuTinggi);
  char tStr[8];
  if (adaSuhu) snprintf(tStr, sizeof(tStr), "%.1f", suhu); else strcpy(tStr, "-");
  Serial.printf("V=%.3f pH=%.2f T=%s | status=%s | firebase=%s | buzzer=%s" NL,
                v, ph, tStr, status, fbOk ? "OK" : "GAGAL", suhuTinggi ? "BUNYI" : "mati");
  nomorSiklus++;
}

// =============================== SETUP ===============================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== Monitoring pH & Suhu Kolam Lele (Firebase) ===");

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_BUZZER, levelBuzzer(false));
  digitalWrite(PIN_LED, LOW);

  lcdMulai();
  lcdPesan("Monitoring pH", "Kolam Lele");
  phMulai();
  suhuMulai();

  // Pembacaan suhu awal sebelum masuk loop()
  float cAwal;
  if (suhuBaca(cAwal)) {
    suhuNow    = cAwal;
    adaSuhuNow = true;
    Serial.printf("Suhu awal terbaca: %.1f C" NL, cAwal);
  }

  // Hanya buzzer yang pakai task sendiri (prioritas 1 agar tidak mengganggu OneWire)
  xTaskCreatePinnedToCore(tugasBuzzer, "buzzer", 2048, NULL, 1, NULL, 1);

  kalTampil();
  tampilBantuan();
  lcdPesan("Menyambung WiFi");
  wifiMulai();
  lcdPesan(WiFi.status() == WL_CONNECTED ? "WiFi tersambung" : "WiFi belum siap",
           "Mulai mengukur");
  delay(1000);
  terakhirKirim = millis() - INTERVAL_KIRIM_MS;
}

void loop() {
  wifiJaga();
  perintahSerial();
  suhuJaga();
  if (millis() - terakhirKirim >= INTERVAL_KIRIM_MS) {
    terakhirKirim = millis();
    siklusPengukuran();
  }
  delay(10);
}
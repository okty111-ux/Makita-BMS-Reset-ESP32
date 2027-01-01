#include <Arduino.h>
/*
  Reseter BMS Makita LXT 18 V (BL18xx) i 14,4 V (BL14xx) wbudowany w ladowarke
  Plytki: ESP32 D1 Mini (Arduino IDE: "ESP32 Dev Module")
          ESP32-C3 Super Mini (Arduino IDE: "ESP32C3 Dev Module", USB CDC On Boot: Enabled)
  Arduino IDE: Narzedzia -> Partition Scheme -> "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)"
          (inaczej aktualizacja z GitHuba zglosi "za malo miejsca")
  Bez zewnetrznych bibliotek.

  Protokol i mapa ramki na podstawie projektow spolecznosci:
    - Open Battery Information (Martin Jansson, MIT) - komendy, czasy 1-Wire Makity
    - PocketOBI (TheRepairForge), drakosha/makita-battery-tools - opis pol ramki

  Dzialanie:
    - normalnie przekaznik w spoczynku -> ladowarka rozmawia z bateria jak fabrycznie
    - po wlozeniu baterii: DIAGNOZA (tylko odczyt)
    - krotkie wcisniecie przycisku: KASOWANIE bledu BMS (tylko przy dobrych ogniwach i temperaturze)
    - przytrzymanie przycisku 2 s (obie diody sie zapala): WiFi "Makita-Reset", strona 192.168.4.1
      (odczyt i kasowanie z telefonu, podglad transmisji ladowarka<->bateria);
      WiFi gasnie po 5 min bez uzycia lub po wcisnieciu przycisku
    - ALWAYS_ON (domyslnie): po wlozeniu baterii diagnoza, potem WiFi i podsluch caly czas,
      krotki przycisk = kasowanie (ESP32 nie zasypia)
    - potem przekaznik oddaje linie ladowarce, ESP32 zasypia

  Diody (5 s):
    zielona swieci              -> blad BMS skasowany
    zielona miga                -> bateria OK, nie zablokowana
    czerwona miga wolno         -> blad BMS (blokada) - wcisnij przycisk, zeby skasowac
    czerwona swieci             -> ogniwa / temperatura poza zakresem - NIC nie kasuje
    obie swieca                 -> blokada ladowarki w ramce (nybble 34 / sumy kontrolne)
                                   tego ten reseter NIE zdejmuje (wymaga zapisu ramki)
    czerwona miga szybko        -> brak komunikacji z bateria
    zielona/czerwona na zmiane  -> starszy BMS (F0513) - tylko odczyt

  przygotowal Okty
*/

#include "driver/gpio.h"
#include "esp_idf_version.h"
#include "soc/soc_caps.h"
#include "esp_sleep.h"
#if !CONFIG_IDF_TARGET_ESP32C3
#include "driver/rtc_io.h"
#endif

// ---------- PINY (ESP32 D1 Mini) ----------
#if CONFIG_IDF_TARGET_ESP32C3
// ---------- PINY (ESP32-C3 Super Mini) ----------
// Omijamy GPIO2/8/9 (piny startowe; 8 = niebieska dioda, 9 = przycisk BOOT).
#define PIN_OW       6   // DATA baterii (przez BSS138/BS170)
#define PIN_EN       7   // ENABLE baterii (przez BSS138/BS170)
#define PIN_RELAY   10   // przekaznik (przez BC337)
#define PIN_BUTTON   3   // przycisk do GND (GPIO0-5 budza z glebokiego snu)
#define PIN_LED_G    0
#define PIN_LED_R    1
#define PIN_SNIFF    4   // podsluch DATA (dzielnik 22k/33k)
#else
// ---------- PINY (ESP32 D1 Mini) ----------
#define PIN_OW      16   // DATA baterii (przez BSS138/BS170)
#define PIN_EN      17   // ENABLE baterii (przez BSS138/BS170)
#define PIN_RELAY   26   // przekaznik (przez BC337)
#define PIN_BUTTON  27   // przycisk do GND
#define PIN_LED_G   32
#define PIN_LED_R   33
#define PIN_SNIFF   34   // podsluch DATA (dzielnik 22k/33k), tylko wejscie
#endif

// Gotowy modul przekaznika sterowany stanem niskim -> zmien na LOW
#define RELAY_ON    HIGH
#define RELAY_OFF   (!RELAY_ON)

// Diagnoza po wlozeniu baterii. Jesli ladowarka po niej zglasza blad - ustaw false.
#define AUTO_DIAG   true

// PODSLUCH transmisji bateria <-> ladowarka (PIN_SNIFF przez dzielnik 22k/33k z DATA baterii).
// Dziala, gdy ESP32 nie spi: w trybie WiFi albo stale przy ALWAYS_ON.
// ALWAYS_ON true = po wlozeniu baterii ESP32 robi diagnoze i NIE zasypia: WiFi "Makita-Reset"
// dziala caly czas (stan baterii na 192.168.4.1), podsluch caly czas, krotki przycisk = kasowanie.
// Pobor ok. 80-100 mA z baterii -> 7805 potrzebuje radiatora (albo MP1584),
// a bateria zostawiona w odlaczonej ladowarce bedzie sie powoli rozladowywac.
// false = tryb oszczedny: diagnoza, sen, WiFi tylko po przytrzymaniu przycisku 2 s.
#define ALWAYS_ON   true
// Granica dlugosci impulsu niskiego: krocej = bit 1, dluzej = bit 0 (do kalibracji, patrz /api/sniff)
#define SNIFF_BIT_THRESHOLD_US  35
#define SNIFF_RESET_US          400

// ---------- PROGI BEZPIECZENSTWA ----------
const uint16_t MIN_CELL_MV = 3000;   // ponizej - nie kasujemy (ogniwo zbyt rozladowane)
const uint16_t MAX_CELL_MV = 4250;   // powyzej - podejrzany odczyt
const uint16_t MAX_DIFF_MV = 100;    // max roznica miedzy ogniwami
const float    MIN_TEMP_C  = -10.0;  // temperatura poza zakresem = nie kasujemy
const float    MAX_TEMP_C  = 60.0;

// ---------- 1-WIRE W WERSJI MAKITY (czasy wg Open Battery Information) ----------
class MakitaWire {
  gpio_num_t pin;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  inline void low() { gpio_set_level(pin, 0); }
  inline void rel() { gpio_set_level(pin, 1); }   // open-drain: 1 = zwolnij linie
  inline int  get() { return gpio_get_level(pin); }
public:
  explicit MakitaWire(uint8_t p) : pin((gpio_num_t)p) {}
  void begin() {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);      // slabe podciaganie wewn.; wlasciwe = zewnetrzne
    rel();
  }
  // BMS Makity NIE daje standardowego impulsu obecnosci - wynik tylko informacyjny
  void reset() {
    rel();
    for (int i = 0; i < 125 && !get(); i++) delayMicroseconds(2);
    low(); delayMicroseconds(750);                  // Makita: 750 us (standard 480)
    rel(); delayMicroseconds(70);
    delayMicroseconds(410);
  }
  void writeBit(uint8_t b) {
    portENTER_CRITICAL(&mux);
    if (b) { low(); delayMicroseconds(12);  rel(); }
    else   { low(); delayMicroseconds(100); rel(); }
    portEXIT_CRITICAL(&mux);
    delayMicroseconds(b ? 120 : 30);
  }
  uint8_t readBit() {
    portENTER_CRITICAL(&mux);
    low(); delayMicroseconds(10);
    rel(); delayMicroseconds(10);
    uint8_t r = get();
    portEXIT_CRITICAL(&mux);
    delayMicroseconds(53);
    return r;
  }
  void write(uint8_t v) { delayMicroseconds(90); for (uint8_t i = 0; i < 8; i++) writeBit((v >> i) & 1); }
  uint8_t read() { delayMicroseconds(90); uint8_t v = 0; for (uint8_t i = 0; i < 8; i++) if (readBit()) v |= 1 << i; return v; }
};

MakitaWire mw(PIN_OW);

// ---------- KOMENDY ----------
// Kazda komenda: ENABLE w gore, 400 ms, reset, prefiks (0x33 z ROM lub 0xCC), dane, odpowiedz, ENABLE w dol.
// Sukces = odpowiedz nie jest samymi 0xFF.
static bool sendCmd(uint8_t prefix, const uint8_t *data, uint8_t len,
                    uint8_t *out, uint8_t outLen, uint8_t *rom = nullptr) {
  digitalWrite(PIN_EN, HIGH);
  delay(400);
  mw.reset();
  delayMicroseconds(400);
  mw.write(prefix);
  if (prefix == 0x33) {
    uint8_t r[8];
    for (uint8_t i = 0; i < 8; i++) r[i] = mw.read();
    if (rom) memcpy(rom, r, 8);
  }
  for (uint8_t i = 0; i < len; i++) mw.write(data[i]);
  for (uint8_t i = 0; i < outLen; i++) out[i] = mw.read();
  digitalWrite(PIN_EN, LOW);
  delay(30);
  if (outLen == 0) return true;
  bool allFF = true, all00 = true;                 // same 0xFF lub same 0x00 = brak baterii
  for (uint8_t i = 0; i < outLen; i++) { if (out[i] != 0xFF) allFF = false; if (out[i] != 0x00) all00 = false; }
  return !allFF && !all00;
}

static bool sendCmdRetry(uint8_t prefix, const uint8_t *d, uint8_t len,
                         uint8_t *out, uint8_t outLen, uint8_t *rom = nullptr) {
  for (uint8_t i = 0; i < 3; i++) if (sendCmd(prefix, d, len, out, outLen, rom)) return true;
  return false;
}

// Starszy BMS F0513: reset, CC 99, 400 ms, reset, 0x31 -> 2 bajty modelu
static bool f0513Model(uint8_t *b1, uint8_t *b2) {
  digitalWrite(PIN_EN, HIGH);
  delay(400);
  mw.reset(); delayMicroseconds(400);
  mw.write(0xCC); mw.write(0x99);
  delay(400);
  mw.reset(); delayMicroseconds(400);
  mw.write(0x31);
  *b1 = mw.read(); *b2 = mw.read();
  digitalWrite(PIN_EN, LOW);
  return !(*b1 == 0xFF && *b2 == 0xFF) && !(*b1 == 0 && *b2 == 0);
}

// ---------- DANE BATERII ----------
struct Battery {
  uint8_t rom[8];
  uint8_t msg[32];
  bool    msgOk = false;
  bool    liveOk = false;
  bool    bmsError = false;     // msg[20] mlodszy nybble != 0 - kasowane komenda DA 04
  uint8_t lockCauses = 0;       // blokada ladowarki: bit0 CS0, bit1 CS1, bit2 CS2, bit3 nybble 34
  uint16_t cycles = 0;
  uint8_t errorCode = 0;
  uint8_t errNib = 0;           // kod bledu BMS (nybble 40); 0xF = BMS uznal baterie za uszkodzona
  uint8_t odPct = 0, olPct = 0; // liczniki zuzycia: nadmierne rozladowania / przeciazenia
  uint16_t packMv = 0, cellMv[5] = {0};
  uint8_t cellCount = 5;        // 5 = 18 V (BL18xx), 4 = 14,4 V (BL14xx)
  float   t1 = NAN, t2 = NAN;
};

static uint8_t nswap(uint8_t b) { return (b >> 4) | (b << 4); }
static uint8_t nyb(const uint8_t *d, uint8_t n) { return (n & 1) ? (d[n >> 1] >> 4) : (d[n >> 1] & 0x0F); }
static uint8_t csum(const uint8_t *d, uint8_t s, uint8_t e) {
  uint8_t x = 0; for (uint8_t i = s; i <= e; i++) x += nyb(d, i); return x & 0x0F;
}
static uint16_t le16(const uint8_t *b, int i) { return b[i] | (b[i + 1] << 8); }

static bool readMsg(Battery &b) {
  const uint8_t c[] = { 0xAA, 0x00 };
  b.msgOk = sendCmdRetry(0x33, c, 2, b.msg, 32, b.rom);
  if (!b.msgOk) return false;
  b.bmsError  = (b.msg[20] & 0x0F) != 0;
  b.lockCauses = 0;
  if (nyb(b.msg, 41) != csum(b.msg, 0, 15))  b.lockCauses |= 1;
  if (nyb(b.msg, 42) != csum(b.msg, 16, 31)) b.lockCauses |= 2;
  if (nyb(b.msg, 43) != csum(b.msg, 32, 40)) b.lockCauses |= 4;
  if (nyb(b.msg, 34) != 0)                   b.lockCauses |= 8;
  b.cycles    = ((nswap(b.msg[26]) << 8) | nswap(b.msg[27])) & 0x0FFF;
  b.errorCode = b.msg[19];
  b.errNib    = b.msg[20] & 0x0F;
  uint8_t ol  = nswap(b.msg[25]);
  b.olPct     = (ol & 0xE0) ? (uint8_t)((ol & 0x1F) * 5) : 0;
  b.odPct     = (uint8_t)((((uint8_t)~b.msg[24]) >> 4) * 5.33f + 0.5f);
  return true;
}

static bool readLive(Battery &b) {
  const uint8_t c[] = { 0xD7, 0x00, 0x00, 0xFF };
  uint8_t p[29];
  b.liveOk = sendCmdRetry(0xCC, c, 4, p, 29);
  if (!b.liveOk) return false;
  b.packMv = le16(p, 0);
  for (uint8_t i = 0; i < 5; i++) b.cellMv[i] = le16(p, 2 + 2 * i);
  // baterie 14,4 V (BL1415, BL1430...) maja 4 ogniwa - piaty odczyt jest wtedy ~0
  b.cellCount = (b.cellMv[4] < 1000 && b.cellMv[3] >= 1000) ? 4 : 5;
  b.t1 = le16(p, 14) / 10.0f - 273.15f;   // 1/10 K
  b.t2 = le16(p, 16) / 10.0f - 273.15f;
  for (uint8_t i = 0; i < b.cellCount; i++) if (b.cellMv[i] > 5000 || b.cellMv[i] == 0) { b.liveOk = false; return false; }
  return true;
}

static void printBattery(const Battery &b) {
  Serial.printf("ROM: %02X%02X%02X%02X%02X%02X%02X%02X  data prod.: 20%02u-%02u-%02u\n",
                b.rom[0], b.rom[1], b.rom[2], b.rom[3], b.rom[4], b.rom[5], b.rom[6], b.rom[7],
                b.rom[0], b.rom[1], b.rom[2]);
  Serial.printf("Liczba ladowan: %u   kod statusu: 0x%02X\n", b.cycles, b.errorCode);
  Serial.printf("Blad BMS: %s   blokada ladowarki: %s (0x%X)\n",
                b.bmsError ? "TAK" : "nie", b.lockCauses ? "TAK" : "nie", b.lockCauses);
  if (b.liveOk) {
    Serial.printf("Bateria: %u mV\n", b.packMv);
    Serial.printf("Bateria %s V (%u ogniwa)\n", b.cellCount == 4 ? "14,4" : "18", b.cellCount);
    for (uint8_t i = 0; i < b.cellCount; i++) Serial.printf("  Ogniwo %u: %u mV\n", i + 1, b.cellMv[i]);
    Serial.printf("Temperatury: %.1f C / %.1f C\n", b.t1, b.t2);
  }
}

static bool healthOk(const Battery &b) {
  if (!b.liveOk) return false;
  uint16_t mn = 0xFFFF, mx = 0;
  for (uint8_t i = 0; i < b.cellCount; i++) { mn = min(mn, b.cellMv[i]); mx = max(mx, b.cellMv[i]); }
  bool cells = mn >= MIN_CELL_MV && mx <= MAX_CELL_MV && (mx - mn) <= MAX_DIFF_MV;
  bool temps = b.t1 > MIN_TEMP_C && b.t1 < MAX_TEMP_C && b.t2 > MIN_TEMP_C && b.t2 < MAX_TEMP_C;
  Serial.printf("Roznica ogniw: %u mV  -> ogniwa %s, temperatura %s\n",
                mx - mn, cells ? "OK" : "ZLE", temps ? "OK" : "ZLA");
  return cells && temps;
}

static bool resetBmsError() {
  uint8_t r[1], rom[8];
  const uint8_t tm[]  = { 0xD9, 0x96, 0xA5 };   // test mode
  const uint8_t rst[] = { 0xDA, 0x04 };         // kasowanie rejestru bledow
  const uint8_t ex[]  = { 0xD9, 0xFF, 0xFF };   // wyjscie z test mode
  sendCmd(0x33, tm, 3, r, 1, rom);
  bool ok = sendCmd(0x33, rst, 2, r, 1, rom);
  sendCmd(0xCC, ex, 3, r, 0);
  return ok;
}

// ---------- SYGNALIZACJA ----------
enum Result { RES_RESET_OK, RES_BAD_HEALTH, RES_NO_COMM, RES_F0513, RES_OK, RES_CHARGER_LOCK, RES_BMS_ERROR };

static void leds(bool g, bool r) { digitalWrite(PIN_LED_G, g); digitalWrite(PIN_LED_R, r); }

static void showResult(Result code) {
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    unsigned long t = millis() - t0;
    bool fast = (t / 125) % 2, slow = (t / 500) % 2, mid = (t / 250) % 2;
    switch (code) {
      case RES_RESET_OK:     leds(1, 0);       break;
      case RES_OK:           leds(mid, 0);     break;
      case RES_BMS_ERROR:    leds(0, slow);    break;
      case RES_BAD_HEALTH:   leds(0, 1);       break;
      case RES_CHARGER_LOCK: leds(1, 1);       break;
      case RES_NO_COMM:      leds(0, fast);    break;
      case RES_F0513:        leds(mid, !mid);  break;
    }
    delay(10);
  }
  leds(0, 0);
}

// ---------- PODSLUCH 1-WIRE (tylko nasluch, nic nie nadaje) ----------
static volatile uint32_t snBuf[512];          // dlugosci impulsow niskich w us
static volatile uint16_t snHead = 0, snTail = 0;
static volatile int64_t  snFall = 0;
static volatile bool     snPaused = false;

static void IRAM_ATTR snIsr() {
  int64_t t = esp_timer_get_time();
  if (!gpio_get_level((gpio_num_t)PIN_SNIFF)) { snFall = t; return; }
  if (snPaused || !snFall) return;
  uint16_t n = (snHead + 1) & 511;
  if (n != snTail) { snBuf[snHead] = (uint32_t)(t - snFall); snHead = n; }
}

struct SniffFrame { uint8_t data[48]; uint8_t len; uint32_t ms; };
static SniffFrame snFrames[16];
static uint8_t    snFrameIdx = 0, snFrameCount = 0;
static SniffFrame snCur;
static uint8_t    snBits = 0, snByte = 0;
static uint32_t   snMinW = 0xFFFFFFFF, snMaxW = 0;     // do kalibracji progu
static Battery    snLive;                              // ostatnie dane z odczytu D7 przez ladowarke
static bool       snLiveValid = false;
static uint32_t   snLiveMs = 0;

static void snFinishFrame() {
  if (snCur.len == 0) return;
  snCur.ms = millis();
  // ladowarka czytala dane biezace (CC D7 ..): po 5 bajtach komendy 29 bajtow danych
  if (snCur.len >= 5 + 18 && snCur.data[0] == 0xCC && snCur.data[1] == 0xD7) {
    const uint8_t *p = snCur.data + 5;
    snLive.packMv = le16(p, 0);
    for (uint8_t i = 0; i < 5; i++) snLive.cellMv[i] = le16(p, 2 + 2 * i);
    snLive.cellCount = (snLive.cellMv[4] < 1000 && snLive.cellMv[3] >= 1000) ? 4 : 5;
    snLive.t1 = le16(p, 14) / 10.0f - 273.15f;
    snLive.t2 = le16(p, 16) / 10.0f - 273.15f;
    snLiveValid = true; snLiveMs = millis();
  }
  snFrames[snFrameIdx] = snCur;
  snFrameIdx = (snFrameIdx + 1) & 15;
  if (snFrameCount < 16) snFrameCount++;
  snCur.len = 0; snBits = 0; snByte = 0;
}

static void sniffBegin() {
  pinMode(PIN_SNIFF, INPUT);                    // IO34: tylko wejscie, bez podciagania
  attachInterrupt(digitalPinToInterrupt(PIN_SNIFF), snIsr, CHANGE);
}

static void sniffPoll() {
  while (snTail != snHead) {
    uint32_t w = snBuf[snTail];
    snTail = (snTail + 1) & 511;
    if (w >= SNIFF_RESET_US) { snFinishFrame(); continue; }
    if (w < snMinW) snMinW = w;
    if (w > snMaxW) snMaxW = w;
    uint8_t bit = (w < SNIFF_BIT_THRESHOLD_US) ? 1 : 0;
    snByte |= bit << snBits;
    if (++snBits == 8) {
      if (snCur.len < sizeof(snCur.data)) snCur.data[snCur.len++] = snByte;
      snBits = 0; snByte = 0;
    }
  }
}

static String jsonSniff() {
  String s = "{\"frames\":[";
  for (uint8_t k = 0; k < snFrameCount; k++) {
    const SniffFrame &f = snFrames[(snFrameIdx + 16 - snFrameCount + k) & 15];
    if (k) s += ",";
    s += "{\"age\":" + String((millis() - f.ms) / 1000) + ",\"hex\":\"";
    char h[4];
    for (uint8_t i = 0; i < f.len; i++) { snprintf(h, 4, "%02X ", f.data[i]); s += h; }
    s += "\"}";
  }
  s += "],\"minW\":" + String(snMinW == 0xFFFFFFFF ? 0 : snMinW) + ",\"maxW\":" + String(snMaxW);
  if (snLiveValid) {
    s += ",\"liveAge\":" + String((millis() - snLiveMs) / 1000) + ",\"pack\":" + String(snLive.packMv) + ",\"cells\":[";
    for (uint8_t i = 0; i < snLive.cellCount; i++) { if (i) s += ","; s += String(snLive.cellMv[i]); }
    s += "],\"t1\":" + String(snLive.t1, 1) + ",\"t2\":" + String(snLive.t2, 1);
  }
  return s + "}";
}

// ---------- GLOWNA PROCEDURA ----------
static Battery lastBat;
static Result  lastRes = RES_NO_COMM;
static bool    lastValid = false;

static Result runProcedure(bool doReset) {
  Serial.println(doReset ? "\n=== KASOWANIE BLEDU ===" : "\n=== DIAGNOZA ===");
  snPaused = true;                     // nie podsluchuj wlasnej transmisji
  digitalWrite(PIN_RELAY, RELAY_ON);   // przejmij DATA i ENABLE od ladowarki
  delay(300);

  Battery b;
  Result res;
  if (!readMsg(b)) {
    uint8_t b1, b2;
    if (f0513Model(&b1, &b2)) {
      Serial.printf("Starszy BMS F0513, model BL%X%02X - tylko odczyt\n", b2, b1);
      res = RES_F0513;
    } else {
      Serial.println("Brak odpowiedzi z baterii");
      res = RES_NO_COMM;
    }
  } else {
    readLive(b);
    printBattery(b);
    if (!healthOk(b)) {
      Serial.println("Ogniwa/temperatura poza zakresem - nic nie kasuje");
      res = RES_BAD_HEALTH;
    } else if (!doReset) {
      res = b.bmsError ? RES_BMS_ERROR : (b.lockCauses ? RES_CHARGER_LOCK : RES_OK);
    } else if (b.bmsError) {
      resetBmsError();
      readMsg(b);
      Serial.printf("Po kasowaniu: blad BMS %s\n", b.bmsError ? "NADAL JEST" : "skasowany");
      if (b.bmsError) res = RES_NO_COMM;
      else res = b.lockCauses ? RES_CHARGER_LOCK : RES_RESET_OK;
    } else {
      Serial.println("Brak bledu BMS do skasowania");
      res = b.lockCauses ? RES_CHARGER_LOCK : RES_OK;
    }
    if (res == RES_CHARGER_LOCK)
      Serial.println("Blokada ladowarki w ramce - ten reseter jej nie zdejmuje");
  }

  digitalWrite(PIN_EN, LOW);
  delay(100);
  digitalWrite(PIN_RELAY, RELAY_OFF);  // oddaj linie ladowarce
  delay(50);
  snHead = snTail; snCur.len = 0; snBits = 0; snByte = 0; snPaused = false;
  Serial.println("=== KONIEC - jesli ladowarka nie ruszy, wyjmij i wloz baterie ===");
  lastBat = b; lastRes = res; lastValid = true;
  return res;
}

// ---------- WIFI (dlugie przytrzymanie przycisku) ----------
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>

#define MDNS_NAME      "makita"            // strona: http://makita.local

// ---------- AKTUALIZACJA Z GITHUBA (wymaga polaczenia z siecia domowa z internetem) ----------
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <WiFiClientSecure.h>
#ifndef FW_VERSION
#define FW_VERSION "dev"                   // wersje wydan wstawia GitHub Actions (np. v1.0.0)
#endif
#define GH_REPO "okty111-ux/Makita-BMS-Reset-ESP32"
#if CONFIG_IDF_TARGET_ESP32C3
#define GH_ASSET "makita-bms-reset-c3-app.bin"
#else
#define GH_ASSET "makita-bms-reset-d1mini-app.bin"
#endif

static String ghLatestTag() {
  WiFiClientSecure c; c.setInsecure();
  HTTPClient h;
  if (!h.begin(c, "https://api.github.com/repos/" GH_REPO "/releases/latest")) return "";
  h.addHeader("User-Agent", "makita-bms-reset");
  h.addHeader("Accept", "application/vnd.github+json");
  int code = h.GET();
  String tag;
  if (code == 200) {
    String body = h.getString();
    int i = body.indexOf("\"tag_name\"");
    if (i >= 0) { int a = body.indexOf('"', body.indexOf(':', i) + 1); int b = body.indexOf('"', a + 1);
                  if (a > 0 && b > a) tag = body.substring(a + 1, b); }
  }
  h.end();
  return tag;
}

static String ghUpdate() {
  WiFiClientSecure c; c.setInsecure();
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(false);
  t_httpUpdate_return r = httpUpdate.update(c,
      "https://github.com/" GH_REPO "/releases/latest/download/" GH_ASSET);
  if (r == HTTP_UPDATE_OK) return "OK";
  if (r == HTTP_UPDATE_NO_UPDATES) return "Brak aktualizacji";
  if (httpUpdate.getLastError() == HTTP_UE_TOO_LESS_SPACE)
    return "Za mało miejsca na nową wersję. Wgraj raz program przez USB z układem partycji "
           "„Minimal SPIFFS (1.9MB APP with OTA)” – potem aktualizacje z GitHuba zadziałają.";
  return "Błąd: " + httpUpdate.getLastErrorString();
}

#define WIFI_SSID      "Makita-Reset"
#define WIFI_PASS      "makita123"         // min. 8 znakow - zmien na swoje
#define HOLD_FOR_WIFI  2000                // ms przytrzymania przycisku
#define WIFI_IDLE_MS   (5UL * 60 * 1000)   // wylacz WiFi po 5 min bez uzycia

static WebServer server(80);
static unsigned long lastUse = 0;

static const char *resultText(Result r) {
  switch (r) {
    case RES_RESET_OK:     return "Błąd BMS skasowany";
    case RES_OK:           return "Bateria OK, nie zablokowana";
    case RES_BMS_ERROR:    return "Błąd BMS (blokada) – można skasować";
    case RES_BAD_HEALTH:   return "Ogniwa lub temperatura poza zakresem – nic nie kasuję";
    case RES_CHARGER_LOCK: return "Blokada ładowarki w ramce – ten reseter jej nie zdejmuje";
    case RES_F0513:        return "Starszy BMS F0513 – tylko odczyt";
    default:               return "Brak komunikacji z baterią";
  }
}

static String jsonBattery() {
  const Battery &b = lastBat;
  String s = "{\"valid\":" + String(lastValid ? "true" : "false");
  s += ",\"result\":" + String((int)lastRes);
  s += ",\"text\":\"" + String(resultText(lastRes)) + "\"";
  if (lastValid && b.msgOk) {
    char buf[320];
    snprintf(buf, sizeof(buf),
      ",\"rom\":\"%02X%02X%02X%02X%02X%02X%02X%02X\",\"date\":\"20%02u-%02u-%02u\",\"cycles\":%u,\"status\":\"0x%02X\",\"bmsError\":%s,\"chargerLock\":%s,\"errNib\":%u,\"causes\":%u,\"od\":%u,\"ol\":%u",
      b.rom[0], b.rom[1], b.rom[2], b.rom[3], b.rom[4], b.rom[5], b.rom[6], b.rom[7],
      b.rom[0], b.rom[1], b.rom[2], b.cycles, b.errorCode,
      b.bmsError ? "true" : "false", b.lockCauses ? "true" : "false",
      b.errNib, b.lockCauses, b.odPct, b.olPct);
    s += buf;
  }
  if (lastValid && b.liveOk) {
    s += ",\"pack\":" + String(b.packMv) + ",\"cells\":[";
    for (uint8_t i = 0; i < b.cellCount; i++) { if (i) s += ","; s += String(b.cellMv[i]); }
    s += "],\"t1\":" + String(b.t1, 1) + ",\"t2\":" + String(b.t2, 1);
  }
  return s + "}";
}

static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Makita Reset</title>
<style>body{font-family:sans-serif;margin:0;padding:16px;background:#111;color:#eee}
h1{font-size:20px;margin:0 0 12px}.card{background:#1e1e1e;border-radius:12px;padding:14px;margin-bottom:12px}
#st{font-size:17px;font-weight:600}.ok{color:#4caf50}.warn{color:#ffb300}.bad{color:#ef5350}
table{width:100%;border-collapse:collapse}td{padding:4px 0}td:last-child{text-align:right}
.cell{display:flex;align-items:center;gap:8px;margin:4px 0}.bar{flex:1;height:10px;background:#333;border-radius:5px}
.bar i{display:block;height:100%;border-radius:5px;background:#4caf50}
button{width:100%;padding:14px;font-size:16px;border:0;border-radius:10px;margin-top:8px;color:#fff;background:#00897b}
button.red{background:#c62828}button:disabled{opacity:.5}small{color:#999}</style></head><body>
<h1>Reseter BMS Makita</h1>
<div class="card"><div id="st">Wciśnij „Odczytaj”</div></div>
<div class="card" id="info" hidden><table>
<tr><td>Data produkcji</td><td id="date"></td></tr><tr><td>Liczba ładowań</td><td id="cyc"></td></tr>
<tr><td>Kod statusu</td><td id="code"></td></tr><tr><td>Błąd BMS</td><td id="err"></td></tr>
<tr><td>Blokada ładowarki</td><td id="lock"></td></tr><tr><td>Napięcie</td><td id="pack"></td></tr>
<tr><td>Naładowanie (szac.)</td><td id="soc"></td></tr>
<tr><td>Temperatury</td><td id="temp"></td></tr>
<tr><td>Nadmierne rozładowania</td><td id="od"></td></tr><tr><td>Przeciążenia</td><td id="ol"></td></tr>
</table><div id="cells"></div></div>
<div class="card" id="why" hidden><b>Dlaczego i co zrobić</b><ul id="whyl" style="padding-left:18px;margin:8px 0 0"></ul></div>
<button id="rd" onclick="act('read')">Odczytaj</button>
<button id="rs" class="red" onclick="if(confirm('Skasować błąd BMS? Tylko przy dobrych ogniwach.'))act('reset')">Kasuj błąd BMS</button>
<p><small>Odczyt trwa kilka sekund. Po kasowaniu wyjmij i włóż baterię do ładowarki.<br>
Naładowanie jest szacowane z napięć ogniw – wiarygodne tylko w spoczynku (nie w trakcie ładowania ani pracy).</small></p>
<div class="card"><b>Podgląd: ładowarka ↔ bateria</b><div id="snl"><small>Brak odczytu danych przez ładowarkę</small></div>
<div id="snf" style="font-family:monospace;font-size:12px;word-break:break-all;margin-top:8px"></div><small id="snw"></small></div>
<script>
const cls={0:'ok',4:'ok',6:'warn',5:'warn',3:'warn',1:'bad',2:'bad'};
function $(i){return document.getElementById(i)}
async function act(a){$('rd').disabled=$('rs').disabled=true;$('st').textContent='Czekaj…';$('st').className='';
try{const r=await fetch('/api/'+a,{method:a=='reset'?'POST':'GET'});show(await r.json())}
catch(e){$('st').textContent='Brak połączenia z reseterem';$('st').className='bad'}
$('rd').disabled=$('rs').disabled=false}
function show(d){$('st').textContent=d.text;$('st').className=cls[d.result]||'';
if(!d.rom){$('info').hidden=true;why(d);return}$('info').hidden=false;
$('date').textContent=d.date;$('cyc').textContent=d.cycles;$('code').textContent=d.status;
$('err').textContent=d.bmsError?'TAK (kod '+d.errNib+')':'nie';$('lock').textContent=d.chargerLock?'TAK':'nie';
$('od').textContent=d.od+' %';$('ol').textContent=d.ol+' %';
$('pack').textContent=d.pack?(d.pack/1000).toFixed(2)+' V'+(d.cells?(d.cells.length==4?' (14,4 V, 4 ogniwa)':' (18 V, 5 ogniw)'):''):'–';
$('temp').textContent=d.t1!==undefined?d.t1+' / '+d.t2+' °C':'–';
$('soc').innerHTML=socTxt(d.cells);
let h='';if(d.cells){const mn=Math.min(...d.cells),mx=Math.max(...d.cells);
d.cells.forEach((v,i)=>{const p=Math.max(0,Math.min(100,(v-3000)/12));
h+=`<div class="cell"><span>${i+1}</span><div class="bar"><i style="width:${p}%;background:${v<3000?'#ef5350':'#4caf50'}"></i></div><span>${(v/1000).toFixed(3)} V</span></div>`});
h+=`<small>Różnica ogniw: ${mx-mn} mV</small>`}$('cells').innerHTML=h;why(d)}
const OCV=[[3300,0],[3500,5],[3610,10],[3670,20],[3710,30],[3750,40],[3790,50],[3850,60],[3920,70],[4000,80],[4100,90],[4200,100]];
function soc(c){if(!c||!c.length)return null;const v=c.reduce((a,b)=>a+b,0)/c.length;
if(v<=OCV[0][0])return 0;if(v>=4200)return 100;
for(let i=1;i<OCV.length;i++)if(v<=OCV[i][0]){const[a,pa]=OCV[i-1],[b,pb]=OCV[i];return Math.round(pa+(v-a)*(pb-pa)/(b-a))}return 100}
function socTxt(c){const p=soc(c);if(p===null)return '–';
const col=p<20?'#ef5350':(p<50?'#ffb300':'#4caf50');
return `<span style="display:inline-flex;align-items:center;gap:6px"><span style="width:60px;height:8px;background:#333;border-radius:4px;display:inline-block"><i style="display:block;height:100%;width:${p}%;background:${col};border-radius:4px"></i></span>~${p} %</span>`}
function why(d){const L=[];const add=(t,a)=>L.push(`<li style="margin-bottom:8px">${t}<br><small>➜ ${a}</small></li>`);
if(d.result==2){add('Reseter nie dostaje odpowiedzi z baterii.','Sprawdź, czy bateria jest dobrze wsunięta, styki są czyste, a przewody DATA i ENABLE podłączone. Spróbuj ponownie.')}
if(d.result==3){add('To starszy typ BMS (F0513) – reseter potrafi go tylko odczytać.','Kasowanie błędów dla tego typu nie jest obsługiwane.')}
if(d.cells){const mn=Math.min(...d.cells),mx=Math.max(...d.cells),lo=d.cells.indexOf(mn)+1,hi=d.cells.indexOf(mx)+1;
if(mn<2500)add(`Ogniwo ${lo} ma tylko ${(mn/1000).toFixed(2)} V – jest głęboko rozładowane i może być trwale uszkodzone.`,'Nie kasuj błędu i nie ładuj tej baterii normalnie. Taka bateria nadaje się do wymiany ogniw w serwisie albo do utylizacji.');
else if(mn<3000)add(`Ogniwo ${lo} ma ${(mn/1000).toFixed(2)} V – poniżej bezpiecznego minimum 3,0 V.`,'Bateria była za mocno rozładowana. Nie kasuj błędu, dopóki ogniwa nie wrócą powyżej 3,0 V – to zadanie dla serwisu lub ładowarki z funkcją powolnego ładowania ogniw.');
if(mx>4250)add(`Ogniwo ${hi} pokazuje ${(mx/1000).toFixed(2)} V – za dużo jak na ogniwo Li-ion.`,'Odczyt jest podejrzany albo ogniwo przeładowane. Nie ładuj tej baterii.');
if(mn>=2500&&mx-mn>100)add(`Ogniwa są niezrównoważone: różnica ${mx-mn} mV (ogniwo ${lo} najniższe, ${hi} najwyższe).`,`Najczęściej to zerwany przewód balansujący albo słabe ogniwo ${lo}. Sprawdź zgrzewy i przewody przy tym ogniwie. Nie kasuj błędu przed naprawą.`)}
if(d.t1!==undefined){const t=[d.t1,d.t2];
if(t.some(v=>v<-25||v>90))add('Jeden z czujników temperatury pokazuje nierealną wartość.','Prawdopodobnie uszkodzony termistor w baterii – ładowarka może odmawiać ładowania. Wymaga naprawy.');
else if(t.some(v=>v>60))add(`Bateria jest za gorąca (${Math.max(...t)} °C).`,'Odczekaj, aż ostygnie do temperatury pokojowej, i odczytaj ponownie.');
else if(t.some(v=>v<-10))add(`Bateria jest za zimna (${Math.min(...t)} °C).`,'Ogrzej ją w temperaturze pokojowej i odczytaj ponownie.')}
if(d.bmsError){if(d.errNib==15)add('BMS oznaczył baterię jako uszkodzoną (kod 15).','To poważny błąd – nie kasuj go „na ślepo”. Sprawdź ogniwa i przewody; jeśli wszystko jest w normie, możesz spróbować skasować, ale obserwuj baterię przy pierwszym ładowaniu.');
else if(d.result==6)add(`BMS zapisał błąd (kod ${d.errNib}) – np. po przegrzaniu, przeciążeniu albo chwilowym spadku napięcia. Ogniwa i temperatura są teraz w normie.`,'Możesz skasować błąd przyciskiem „Kasuj błąd BMS”, potem wyjmij i włóż baterię do ładowarki.');
else add(`BMS zapisał błąd (kod ${d.errNib}).`,'Najpierw usuń problemy opisane wyżej – dopiero potem kasowanie ma sens.')}
if(d.chargerLock)add('W danych baterii jest ustawiona blokada ładowarki (zapisywana przez BMS po poważniejszym zdarzeniu).','Ten reseter jej nie zdejmuje, bo wymaga to zapisu danych w pamięci BMS. Jeśli ogniwa są w porządku, użyj narzędzia z pełnym odblokowaniem (np. PocketOBI).');
if(d.od>=50)add(`Licznik nadmiernych rozładowań jest wysoki (${d.od} %).`,'Bateria często pracowała do całkowitego rozładowania – to częsta przyczyna blokad. Ładuj ją wcześniej.');
if(d.ol>=50)add(`Licznik przeciążeń jest wysoki (${d.ol} %).`,'Bateria była często mocno obciążana (np. ciężka praca narzędzia). Ogniwa mogą być zużyte.');
if(d.result==0)add('Błąd BMS został skasowany.','Wyjmij baterię i włóż ją ponownie do ładowarki. Obserwuj pierwsze ładowanie.');
if(!L.length&&d.result==4)add('Bateria jest sprawna i nie jest zablokowana.','Nic nie trzeba robić.');
$('why').hidden=!L.length;$('whyl').innerHTML=L.join('')}
fetch('/api/last').then(r=>r.json()).then(d=>{if(d.valid)show(d)});
async function sniff(){try{const d=await(await fetch('/api/sniff')).json();
if(d.cells){$('snl').innerHTML=`<small>${d.liveAge} s temu</small><br>${socTxt(d.cells)}<br>${(d.pack/1000).toFixed(2)} V · `+d.cells.map(v=>(v/1000).toFixed(3)).join(' / ')+` V<br>${d.t1} / ${d.t2} °C`}
$('snf').innerHTML=d.frames.slice().reverse().map(f=>`<div>[${f.age}s] ${f.hex}</div>`).join('')||'<small>Brak transmisji</small>';
$('snw').textContent=`impulsy: ${d.minW}–${d.maxW} µs`}catch(e){}}
setInterval(sniff,2000);sniff();
</script>
<p style="text-align:center;margin-top:20px"><a href="/wifi" style="color:#4db6ac">Ustawienia Wi-Fi</a></p>
<p style="text-align:center"><small>przygotował Okty</small></p>
</body></html>)HTML";

static const char WIFI_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Wi-Fi – Makita Reset</title>
<style>body{font-family:sans-serif;margin:0;padding:16px;background:#111;color:#eee}h1{font-size:20px}
.card{background:#1e1e1e;border-radius:12px;padding:14px;margin-bottom:12px}label{display:block;margin:10px 0 4px}
input{width:100%;box-sizing:border-box;padding:12px;border-radius:8px;border:1px solid #444;background:#2a2a2a;color:#eee;font-size:16px}
button{width:100%;padding:14px;font-size:16px;border:0;border-radius:10px;margin-top:12px;color:#fff;background:#00897b}
button.gray{background:#555}a{color:#4db6ac}small{color:#999}</style></head><body>
<h1>Ustawienia Wi-Fi</h1>
<div class="card" id="st">Sprawdzam…</div>
<div class="card"><b>Połącz z siecią domową</b>
<form method="POST" action="/api/wifi"><label>Nazwa sieci (SSID)</label><input name="ssid" required maxlength="32">
<label>Hasło</label><input name="pass" type="password" maxlength="64">
<button>Zapisz i uruchom ponownie</button></form>
<small>Po połączeniu strona będzie dostępna w sieci domowej pod adresem <b>http://makita.local</b>
albo pod adresem IP pokazanym wyżej. Sieć „Makita-Reset” działa dalej jako zapasowa.</small></div>
<form method="POST" action="/api/wifi/clear"><button class="gray">Zapomnij sieć domową</button></form>
<div class="card" style="margin-top:12px"><b>Aktualizacja z GitHuba</b><div id="up" style="margin-top:6px">Wersja: …</div>
<button id="chk" onclick="chk()">Sprawdź aktualizację</button><button id="go" onclick="go()" hidden>Aktualizuj</button>
<small>Wymaga połączenia z siecią domową z internetem. Nie wyłączaj zasilania w trakcie (ok. 1 min).</small></div>
<p><a href="/">← Wróć</a></p><p style="text-align:center"><small>przygotował Okty</small></p>
<script>fetch('/api/net').then(r=>r.json()).then(n=>{document.getElementById('st').innerHTML=
n.ssid?(n.connected?`Połączono z <b>${n.ssid}</b><br>IP: <b>${n.ip}</b><br>Adres: <b>http://makita.local</b>`
:`Zapisana sieć <b>${n.ssid}</b> – brak połączenia (złe hasło albo za daleko)`)
:'Brak zapisanej sieci domowej – działa tylko sieć „Makita-Reset” (192.168.4.1).';
document.getElementById('up').innerHTML='Zainstalowana wersja: <b>'+n.version+'</b>'});
async function chk(){const u=document.getElementById('up');u.textContent='Sprawdzam…';
try{const d=await(await fetch('/api/update/check')).json();
if(!d.latest){u.innerHTML='Nie udało się sprawdzić (brak internetu albo brak wydań na GitHubie). Wersja: <b>'+d.current+'</b>';return}
u.innerHTML=`Zainstalowana: <b>${d.current}</b><br>Na GitHubie: <b>${d.latest}</b>`+(d.available?'':'<br>Masz najnowszą wersję.');
document.getElementById('go').hidden=!d.available}catch(e){u.textContent='Błąd połączenia'}}
async function go(){if(!confirm('Pobrać i zainstalować nową wersję?'))return;const u=document.getElementById('up');
u.textContent='Pobieram i instaluję… nie wyłączaj zasilania';document.getElementById('go').disabled=true;
try{const t=await(await fetch('/api/update',{method:'POST'})).text();
u.textContent=t=='OK'?'Zaktualizowano. Reseter uruchamia się ponownie – odśwież stronę za ok. 15 s.':t}catch(e){u.textContent='Reseter uruchamia się ponownie – odśwież stronę za chwilę.'}}
</script>
</body></html>)HTML";

static String homeSsid, homePass;

static void wifiMode() {
  Serial.println("Tryb WiFi: " WIFI_SSID " / " WIFI_PASS " -> http://192.168.4.1");
  {
    Preferences pr; pr.begin("wifi", true);
    homeSsid = pr.getString("ssid", ""); homePass = pr.getString("pass", "");
    pr.end();
  }
  WiFi.setHostname("makita-reset");
  WiFi.mode(homeSsid.length() ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  if (homeSsid.length()) {
    Serial.println("Lacze z siecia domowa: " + homeSsid);
    WiFi.begin(homeSsid.c_str(), homePass.c_str());
  }
  if (MDNS.begin(MDNS_NAME)) MDNS.addService("http", "tcp", 80);
#if CONFIG_IDF_TARGET_ESP32C3
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // C3 Super Mini: znana poprawka na slaba antene/zasilanie
#endif
  server.on("/", []() { lastUse = millis(); server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api/last", []() { lastUse = millis(); server.send(200, "application/json", jsonBattery()); });
  server.on("/api/read", []() {
    runProcedure(false); lastUse = millis();
    server.send(200, "application/json", jsonBattery());
  });
  server.on("/wifi", []() { lastUse = millis(); server.send_P(200, "text/html; charset=utf-8", WIFI_PAGE); });
  server.on("/api/net", []() {
    lastUse = millis();
    bool c = WiFi.status() == WL_CONNECTED;
    String j = "{\"ssid\":\"" + homeSsid + "\",\"connected\":" + (c ? "true" : "false") +
               ",\"ip\":\"" + (c ? WiFi.localIP().toString() : String("")) + "\",\"version\":\"" FW_VERSION "\"}";
    server.send(200, "application/json", j);
  });
  server.on("/api/wifi", HTTP_POST, []() {
    Preferences pr; pr.begin("wifi", false);
    pr.putString("ssid", server.arg("ssid")); pr.putString("pass", server.arg("pass"));
    pr.end();
    server.send(200, "text/html; charset=utf-8",
      "<meta charset=utf-8><body style='font-family:sans-serif;background:#111;color:#eee;padding:16px'>"
      "Zapisano. Reseter uruchamia się ponownie – za chwilę otwórz <b>http://makita.local</b> w sieci domowej "
      "albo połącz się ponownie z „Makita-Reset”.</body>");
    delay(1500); ESP.restart();
  });
  server.on("/api/update/check", []() {
    lastUse = millis();
    String latest = (WiFi.status() == WL_CONNECTED) ? ghLatestTag() : "";
    bool avail = latest.length() && latest != FW_VERSION;
    server.send(200, "application/json", "{\"current\":\"" FW_VERSION "\",\"latest\":\"" + latest +
                "\",\"available\":" + (avail ? "true" : "false") + "}");
  });
  server.on("/api/update", HTTP_POST, []() {
    lastUse = millis();
    if (WiFi.status() != WL_CONNECTED) { server.send(200, "text/plain; charset=utf-8", "Brak połączenia z siecią domową"); return; }
    Serial.println("Aktualizacja z GitHuba...");
    String r = ghUpdate();
    Serial.println(r);
    server.send(200, "text/plain; charset=utf-8", r);
    if (r == "OK") { delay(1500); ESP.restart(); }
  });
  server.on("/api/wifi/clear", HTTP_POST, []() {
    Preferences pr; pr.begin("wifi", false); pr.clear(); pr.end();
    server.send(200, "text/html; charset=utf-8",
      "<meta charset=utf-8><body style='font-family:sans-serif;background:#111;color:#eee;padding:16px'>"
      "Sieć domowa usunięta. Reseter uruchamia się ponownie.</body>");
    delay(1500); ESP.restart();
  });
  server.on("/api/sniff", []() { lastUse = millis(); server.send(200, "application/json", jsonSniff()); });
  server.on("/api/reset", HTTP_POST, []() {
    runProcedure(true); lastUse = millis();
    server.send(200, "application/json", jsonBattery());
  });
  server.begin();
  lastUse = millis();
  while (ALWAYS_ON || millis() - lastUse < WIFI_IDLE_MS) {
    server.handleClient();
    sniffPoll();
    leds(((millis() / 100) % 20) == 0, 0);            // zielone mrugniecie co 2 s = WiFi wlaczone
    if (digitalRead(PIN_BUTTON) == LOW) {               // przycisk: ALWAYS_ON = kasowanie, inaczej wylacz WiFi
      while (digitalRead(PIN_BUTTON) == LOW) delay(10);
      if (!ALWAYS_ON) break;
      showResult(runProcedure(true));
    }
    delay(2);
  }
  leds(0, 0);
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("WiFi wylaczone");
}

// Gleboki sen - budzi przycisk (IO27 do GND)
static void goSleep() {
  Serial.println("Uspienie - czekam na przycisk");
  Serial.flush();
#if CONFIG_IDF_TARGET_ESP32C3
  gpio_pullup_en((gpio_num_t)PIN_BUTTON);
  gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
#if ESP_IDF_VERSION_MAJOR >= 6
  esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << PIN_BUTTON, ESP_GPIO_WAKEUP_GPIO_LOW);
#else
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_BUTTON, ESP_GPIO_WAKEUP_GPIO_LOW);
#endif
#else
  rtc_gpio_pullup_en((gpio_num_t)PIN_BUTTON);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BUTTON, 0);
#endif
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, RELAY_OFF);
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);
  mw.begin();
  sniffBegin();

  if (ALWAYS_ON) {                                      // bez usypiania
    leds(1, 1); delay(300); leds(0, 0);
    Serial.println("Reseter BMS Makita " FW_VERSION " - tryb staly (WiFi + podsluch)");
    if (AUTO_DIAG) { delay(500); showResult(runProcedure(false)); }
    wifiMode();                                         // nie wraca; przycisk = kasowanie
  }

#if CONFIG_IDF_TARGET_ESP32C3
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
#else
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
#endif
    unsigned long t0 = millis();
    bool wifi = false;
    while (digitalRead(PIN_BUTTON) == LOW) {             // jak dlugo trzymany?
      if (!wifi && millis() - t0 >= HOLD_FOR_WIFI) { wifi = true; leds(1, 1); }
      delay(10);
    }
    leds(0, 0);
    if (wifi) wifiMode();
    else showResult(runProcedure(true));
  } else {
    leds(1, 1); delay(300); leds(0, 0);                 // test diod
    Serial.println("Reseter BMS Makita gotowy");
    if (AUTO_DIAG) { delay(500); showResult(runProcedure(false)); }
  }
  goSleep();
}

void loop() {}

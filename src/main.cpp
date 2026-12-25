#include <Arduino.h>
/*
  Reseter BMS Makita LXT (BL1830 / BL1830B) wbudowany w ladowarke
  Plytka: ESP32 D1 Mini (ESP32-WROOM-32) - w Arduino IDE "ESP32 Dev Module"
  Bez zewnetrznych bibliotek.

  Protokol i mapa ramki na podstawie projektow spolecznosci:
    - Open Battery Information (Martin Jansson, MIT) - komendy, czasy 1-Wire Makity
    - PocketOBI (TheRepairForge), drakosha/makita-battery-tools - opis pol ramki

  Dzialanie:
    - normalnie przekaznik w spoczynku -> ladowarka rozmawia z bateria jak fabrycznie
    - po wlozeniu baterii: DIAGNOZA (tylko odczyt)
    - przycisk: KASOWANIE bledu BMS (tylko przy dobrych ogniwach i temperaturze)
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
#include "esp_sleep.h"
#include "driver/rtc_io.h"

// ---------- PINY (ESP32 D1 Mini) ----------
#define PIN_OW      16   // DATA baterii (przez BSS138/BS170)
#define PIN_EN      17   // ENABLE baterii (przez BSS138/BS170)
#define PIN_RELAY   26   // przekaznik (przez BC547)
#define PIN_BUTTON  27   // przycisk do GND
#define PIN_LED_G   32
#define PIN_LED_R   33

// Gotowy modul przekaznika sterowany stanem niskim -> zmien na LOW
#define RELAY_ON    HIGH
#define RELAY_OFF   (!RELAY_ON)

// Diagnoza po wlozeniu baterii. Jesli ladowarka po niej zglasza blad - ustaw false.
#define AUTO_DIAG   true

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
    gpio_set_pull_mode(pin, GPIO_FLOATING);         // podciaganie zewnetrzne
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
  for (uint8_t i = 0; i < outLen; i++) if (out[i] != 0xFF) return true;
  return outLen == 0;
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
  uint16_t packMv = 0, cellMv[5] = {0};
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
  return true;
}

static bool readLive(Battery &b) {
  const uint8_t c[] = { 0xD7, 0x00, 0x00, 0xFF };
  uint8_t p[29];
  b.liveOk = sendCmdRetry(0xCC, c, 4, p, 29);
  if (!b.liveOk) return false;
  b.packMv = le16(p, 0);
  for (uint8_t i = 0; i < 5; i++) b.cellMv[i] = le16(p, 2 + 2 * i);
  b.t1 = le16(p, 14) / 10.0f - 273.15f;   // 1/10 K
  b.t2 = le16(p, 16) / 10.0f - 273.15f;
  for (uint8_t i = 0; i < 5; i++) if (b.cellMv[i] > 5000) { b.liveOk = false; return false; }
  return true;
}

static void printBattery(const Battery &b) {
  Serial.printf("ROM: %02X%02X%02X%02X%02X%02X%02X%02X  data prod.: 20%02u-%02u-%02u\n",
                b.rom[0], b.rom[1], b.rom[2], b.rom[3], b.rom[4], b.rom[5], b.rom[6], b.rom[7],
                b.rom[0], b.rom[1], b.rom[2]);
  Serial.printf("Cykle ladowania: %u   kod statusu: 0x%02X\n", b.cycles, b.errorCode);
  Serial.printf("Blad BMS: %s   blokada ladowarki: %s (0x%X)\n",
                b.bmsError ? "TAK" : "nie", b.lockCauses ? "TAK" : "nie", b.lockCauses);
  if (b.liveOk) {
    Serial.printf("Bateria: %u mV\n", b.packMv);
    for (uint8_t i = 0; i < 5; i++) Serial.printf("  Ogniwo %u: %u mV\n", i + 1, b.cellMv[i]);
    Serial.printf("Temperatury: %.1f C / %.1f C\n", b.t1, b.t2);
  }
}

static bool healthOk(const Battery &b) {
  if (!b.liveOk) return false;
  uint16_t mn = 0xFFFF, mx = 0;
  for (uint8_t i = 0; i < 5; i++) { mn = min(mn, b.cellMv[i]); mx = max(mx, b.cellMv[i]); }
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

// ---------- GLOWNA PROCEDURA ----------
static Result runProcedure(bool doReset) {
  Serial.println(doReset ? "\n=== KASOWANIE BLEDU ===" : "\n=== DIAGNOZA ===");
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
  Serial.println("=== KONIEC - jesli ladowarka nie ruszy, wyjmij i wloz baterie ===");
  return res;
}

// Gleboki sen - budzi przycisk (IO27 do GND)
static void goSleep() {
  Serial.println("Uspienie - czekam na przycisk");
  Serial.flush();
  rtc_gpio_pullup_en((gpio_num_t)PIN_BUTTON);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BUTTON, 0);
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

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
    while (digitalRead(PIN_BUTTON) == LOW) delay(10);   // czekaj na puszczenie
    showResult(runProcedure(true));
  } else {
    leds(1, 1); delay(300); leds(0, 0);                 // test diod
    Serial.println("Reseter BMS Makita gotowy");
    if (AUTO_DIAG) { delay(500); showResult(runProcedure(false)); }
  }
  goSleep();
}

void loop() {}

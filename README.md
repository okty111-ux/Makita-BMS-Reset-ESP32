# Makita BMS Reset ESP32

Reseter BMS do akumulatorów Makita LXT 18 V (BL18xx) i 14,4 V (BL1415, BL1430…), wbudowany w ładowarkę.
Działa na ESP32 D1 mini.

![Schemat](docs/schemat.png)

Pełny schemat w A3:
- ESP32 D1 mini: [docs/schemat_reseter_makita.pdf](docs/schemat_reseter_makita.pdf)
- ESP32-C3 Super Mini: [docs/schemat_reseter_makita_c3.pdf](docs/schemat_reseter_makita_c3.pdf)

## Jak działa

- Normalnie przekaźnik K1 jest w spoczynku i ładowarka rozmawia z baterią jak fabrycznie.
- **Po włożeniu baterii** ESP32 robi diagnozę (tylko odczyt): rozpoznaje typ BMS i sprawdza napięcia ogniw.
- **Po naciśnięciu przycisku** ESP32 kasuje błędy BMS, ale tylko gdy ogniwa są w porządku
  (każde 3,0–4,25 V, różnica ≤ 0,1 V, temperatura −10…60 °C).
- Potem przekaźnik oddaje linie ładowarce, a ESP32 przechodzi w głęboki sen.

## Tryb pracy

Domyślnie (`ALWAYS_ON true`): po włożeniu baterii ESP32 robi diagnozę i **nie zasypia** –
WiFi „Makita-Reset” działa cały czas, krótkie wciśnięcie przycisku kasuje błąd.
Pobór ok. 80–100 mA z baterii: 7805 potrzebuje radiatora (lepiej MP1584), a bateria
zostawiona w odłączonej ładowarce będzie się powoli rozładowywać.
`ALWAYS_ON false` = tryb oszczędny opisany niżej.

## Obsługa z telefonu (WiFi)

1. Przytrzymaj przycisk **2 s**, aż zapalą się obie diody, i puść.
2. Połącz telefon z siecią **Makita-Reset** (hasło `makita123` – zmień w kodzie).
3. Otwórz **http://192.168.4.1** – przyciski „Odczytaj” i „Kasuj błąd BMS”, napięcia ogniw,
   temperatury, cykle, stan blokady.
4. WiFi gaśnie po 5 min bez użycia albo po krótkim wciśnięciu przycisku.

Przy włączonym WiFi ESP32 pobiera ok. 100–150 mA, więc stabilizator 7805 grzeje się
(ok. 2 W przy 20 V z baterii) – daj mu mały radiator albo użyj przetwornicy MP1584.

## Sieć domowa i aktualizacje

- Na stronie **Ustawienia Wi-Fi** wpisz swoją sieć domową – hasło zapisuje się tylko w pamięci
  reseteru (nie w kodzie). Strona będzie wtedy pod **http://makita.local** (albo IP z routera),
  a sieć „Makita-Reset” zostaje jako zapasowa.
- **Aktualizacja z GitHuba**: na tej samej stronie „Sprawdź aktualizację” → „Aktualizuj”.
  Reseter pobiera plik `*-app.bin` z najnowszego wydania (Releases).
  Wymaga układu partycji **Minimal SPIFFS (1.9MB APP with OTA)** – w Arduino IDE ustaw go w
  Narzędzia → Partition Scheme przed pierwszym wgraniem przez USB.
  Nowe wydanie: Actions → „Kompilacja i wydanie” → Run workflow → numer wersji (np. 1.0.1).

## Podgląd transmisji ładowarka ↔ bateria

Wejście IO34 (dzielnik R9 22 kΩ / R10 33 kΩ z linii DATA baterii) tylko słucha – przekaźnik
w spoczynku, ładowarka działa fabrycznie. Na stronie WiFi widać ostatnie ramki (hex) i dane,
które ładowarka odczytała z baterii (napięcia ogniw, temperatury).

- Działa, gdy ESP32 nie śpi: w trybie WiFi albo stale przy `ALWAYS_ON true`
  (ESP32 zasilany na stałe z ładowarki).
- Próg rozróżniania bitów `SNIFF_BIT_THRESHOLD_US` (35 µs) może wymagać dopasowania –
  strona pokazuje zakres zmierzonych impulsów.

## Diody (5 s)

| Sygnał | Znaczenie |
|---|---|
| zielona świeci | błąd BMS skasowany |
| zielona miga | bateria OK, nie zablokowana |
| czerwona miga wolno | błąd BMS (blokada) – wciśnij przycisk, żeby skasować |
| czerwona świeci | ogniwa lub temperatura poza zakresem – nic nie kasuje |
| obie świecą | blokada ładowarki w ramce (nybble 34 / sumy kontrolne) – ten reseter jej nie zdejmuje |
| czerwona miga szybko | brak komunikacji z baterią |
| zielona/czerwona na zmianę | starszy BMS F0513 – tylko odczyt |

W monitorze portu (115200) widać: datę produkcji, liczbę cykli, kod statusu, stan blokady,
napięcia ogniw i dwie temperatury.

## Kompilacja

Program kompiluje się automatycznie w GitHub Actions (zakładka **Actions → Kompilacja i wydanie**).
Uruchom workflow ręcznie i wpisz numer wersji, żeby powstało wydanie z plikami:

- `makita-bms-reset-full.bin` – pierwsze wgranie, adres **0x0**
- `makita-bms-reset-app.bin` – aktualizacja, adres **0x10000**

Wgrywanie przez przeglądarkę: https://espressif.github.io/esptool-js/

Lokalnie: `pio run -e d1_mini32 -t upload`
albo Arduino IDE: otwórz `arduino/makita_bms_reset/makita_bms_reset.ino` (program jest w zakładce
`firmware.cpp`). Płytka „ESP32 Dev Module” (D1 mini) lub „ESP32C3 Dev Module” z „USB CDC On Boot: Enabled”
(C3 Super Mini). Pakiet esp32 od Espressif w wersji 3.0+.

## Ustawienia w kodzie

- `AUTO_DIAG` – diagnoza po włożeniu baterii (`false` wyłącza)
- `RELAY_ON` – `LOW` dla modułu przekaźnika sterowanego stanem niskim
- `MIN_CELL_MV`, `MAX_CELL_MV`, `MAX_DIFF_MV` – progi bezpieczeństwa

## Uwagi

- Komendy i czasy 1-Wire Makity na podstawie
  [Open Battery Information](https://github.com/mnh-jansson/open-battery-information) (MIT).
- Opis pól ramki (blokada, cykle, temperatury) według
  [PocketOBI](https://github.com/TheRepairforge/PocketOBI) i
  [makita-battery-tools](https://github.com/drakosha/makita-battery-tools).
- Kasowanie błędów nie naprawia uszkodzonych ogniw. Baterię, która zablokowała się po przegrzaniu
  lub głębokim rozładowaniu, najpierw sprawdź.
- Wewnątrz ładowarki jest 230 V – pracuj tylko przy odłączonej ładowarce.

przygotował Okty

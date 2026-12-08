# System TEWA (Threat Evaluation and Weapon Assignment)

Rozproszony system symulacji radarowej, przetwarzania danych w globalnym układzie współrzędnych **ENU** (*East-North-Up*) oraz wizualizacji sytuacji taktycznej w czasie rzeczywistym względem Jednostki Głównej (**HQ**).

---

## Architektura systemu

Projekt składa się z trzech współpracujących modułów:

1. **Symulator stacji radarowej (`tcp_client.c`)**
   - Wczytuje scenariusz kinematyczny celów z pliku `radar_data.json` (pozycje startowe ENU, wektory prędkości, prawdopodobieństwo wykrycia $P_d$ oraz odchylenia standardowe szumu Gaussa).
   - Aktualizuje położenie obiektów z częstotliwością **10 Hz** i generuje zaszumione pomiary sferyczne (`azimuth`, `elevation`, `range`, `velocity_mps`).
   - Wysyła ramki binarne przez **TCP (port `12345`)** do serwera głównego.

2. **Jednostka Główna / Serwer TEWA (`tcp_server.c`)**
   - Wielowątkowy serwer TCP obsługujący rejestrację i jednoczesny odbiór danych z wielu radarów.
   - Przelicza lokalne współrzędne sferyczne radarów na globalny układ kartezjański **ENU** oraz wyznacza dystans celów względem HQ `(0, 0, 15)`.
   - Strumieniuje przetworzone dane w formacie JSON przez **UDP (`127.0.0.1:12346`)** do aplikacji wizualizacyjnej.

3. **Ekran Taktyczny PPI (`tewa_gui.py`)**
   - Aplikacja w Pythonie (`matplotlib` z backendem `QtAgg`) prezentująca obraz sytuacji powietrznej wokół HQ.
   - Wyświetla aktywne radary, bieżące pozycje celów, historię śladów (*trails*) oraz panel telemetrii z szacowanym czasem do osiągnięcia HQ (*TTI*).

---

## Wymagania i instalacja zależności (Ubuntu / Debian)

### 1. Kompilator C (`gcc`) i biblioteki systemowe
```bash
sudo apt update && sudo apt install -y build-essential
```

### 2. Python 3 oraz biblioteki graficzne (`matplotlib` + `PyQt5`)
Backend `QtAgg` zapewnia płynną obsługę zoomowania scrollem i zdarzeń myszy w środowisku Linux (X11 / Wayland):
```bash
sudo apt install -y python3-matplotlib python3-pyqt5
```

---

## Kompilacja krok po kroku

Przed kompilacją przejdź w terminalu do katalogu z plikami źródłowymi projektu:
```bash
cd ~/Desktop/TEWA
```

### Krok 1: Weryfikacja pliku nagłówkowego `protocol.h` (nie wymaga kompilacji)
Plik `protocol.h` zawiera wspólne struktury pakietów (`Packet`, `RadarRegister`, `RadarData`, `Position3D`) oraz stałe (`SERVER_PORT`, `MAX_RADARS`). Nie kompiluje się go osobno — jest dołączany automatycznie (`#include "protocol.h"`) podczas kompilacji zarówno serwera, jak i klienta.

### Krok 2: Kompilacja serwera głównego (`tcp_server.c` $\rightarrow$ `./ts`)
Jako pierwszy skompiluj moduł Jednostki Głównej:
```bash
gcc tcp_server.c -o ts -lpthread -lm -Wall -Wextra
```
- **Plik wejściowy:** `tcp_server.c` (oraz dołączony automatycznie `protocol.h`)
- **Plik wynikowy:** wykonywalny program `ts`
- **Flagi kompilatora:**
  - `-lpthread` — dołącza bibliotekę wątków POSIX (obsługa wielu radarów jednocześnie),
  - `-lm` — dołącza bibliotekę matematyczną (`sin`, `cos`, `sqrt` do konwersji ENU),
  - `-Wall -Wextra` — włącza dodatkowe ostrzeżenia kompilatora.

### Krok 3: Kompilacja symulatora stacji radarowej (`tcp_client.c` $\rightarrow$ `./tc`)
Następnie skompiluj klienta symulującego pracę radaru:
```bash
gcc tcp_client.c -o tc -lm -Wall -Wextra
```
- **Plik wejściowy:** `tcp_client.c` (oraz dołączony automatycznie `protocol.h`)
- **Plik wynikowy:** wykonywalny program `tc`
- **Flagi kompilatora:**
  - `-lm` — dołącza bibliotekę matematyczną (`atan2`, `asin`, `sqrt`, `log` dla obliczeń sferycznych i szumu Gaussa),
  - `-Wall -Wextra` — włącza ostrzeżenia kompilatora.

### Krok 4: Aplikacja wizualizacyjna (`tewa_gui.py`) i dane (`radar_data.json`)
- `tewa_gui.py` jest skryptem języka Python i **nie wymaga kompilacji** (uruchamia się go bezpośrednio interpreterem `python3`).
- `radar_data.json` jest plikiem konfiguracyjnym wczytywanym dynamicznie przez program `./tc` przy starcie (zmiana parametrów celów w pliku JSON nie wymaga ponownej kompilacji kodu C).

*(Po wykonaniu powyższych kroków w katalogu projektu powinny znajdować się dwa nowe pliki wykonywalne: `ts` oraz `tc`.)*

---

## Uruchamianie systemu

Moduły należy uruchomić w **trzech osobnych terminalach** w poniższej kolejności:

### Terminal 1 — Wizualizacja taktyczna (GUI)
Uruchom jako pierwszy, aby aplikacja nie pominęła jednorazowego pakietu rejestracji stacji radarowej:
```bash
python3 tewa_gui.py
```

### Terminal 2 — Serwer główny TEWA
Otwiera nasłuch TCP na porcie `12345` oraz strumień UDP na port `12346`:
```bash
./ts
```

### Terminal 3 — Symulator stacji radarowej
Składnia wywołania:
```bash
./tc <radar_id> <pos_x> <pos_y> <pos_z> <sciezka_do_json>
```
Przykładowe uruchomienie `Radar 1` w punkcie `(100, 250, 10)`:
```bash
./tc 1 100.0 250.0 10.0 radar_data.json
```

*(Możesz uruchomić kolejne stacje radarowe w następnych terminalach, podając inne `radar_id` oraz współrzędne ENU, np. `./tc 2 -1500.0 800.0 25.0 radar_data.json`.)*

---

## Sterowanie w aplikacji `tewa_gui.py`

| Akcja / Klawisz | Działanie |
| :--- | :--- |
| **Scroll myszy** | Płynne przybliżanie i oddalanie mapy względem kursora |
| **Lewy przycisk myszy** | Zaznaczenie celu lub radaru i wyświetlenie szczegółów w panelu bocznym |
| **`+` / `-`** | Przybliżenie / oddalenie widoku względem środka ekranu |
| **`R`** | Reset widoku do domyślnego zasięgu (`±25 km` wokół HQ) |
| **`C`** | Wyczyszczenie historii śladów (*trails*) na mapie |
| **`Spacja`** | Pauza / wznowienie odświeżania ekranu |
| **`Esc` lub `X`** | Natychmiastowe zamknięcie aplikacji wizualizacyjnej |

---

## Testowanie systemu i modułu oceny zagrożenia

### 1. Testy automatyczne modułu `threat_assessment.py`
W katalogu głównym projektu uruchom testy jednostkowe weryfikujące obliczenia `CPA/DCPA`, `TCPA`, `CPAIUOT`, `TBH`, normalizację `[0, 1]` oraz model krzywoliniowy (`COS/ROT`):
```bash
python3 -m unittest discover -s tests -v
```
Wszystkie 14 testów w `tests/test_threat_assessment.py` powinny zakończyć się statusem `ok`.

### 2. Testy ręczne w aplikacji `tewa_gui.py`
Uruchom GUI (`python3 tewa_gui.py`), serwer (`./ts`) i co najmniej jeden symulator radaru (`./tc 1 100.0 250.0 10.0 radar_data.json`), a następnie sprawdź poniższe scenariusze:

1. **Płynny ruch celów (filtr Kalmana i ekstrapolacja 20 FPS):**
   Przybliż scrollem myszy cel `#101` lub `#102` (szerokość widoku ~2–5 km) i obserwuj przez 10–15 s. Po ok. 1–2 s stabilizacji punkt celu oraz ślad powinny poruszać się płynnie w jednym kierunku bez skoków w tył mimo szumu pomiarowego i losowo pomijanych wykryć ($P_d < 1$).
2. **Reset widoku (`R`) i czyszczenie śladów (`C`):**
   Przybliż mapę scrollem lub klawiszem `+`, a następnie naciśnij **`R`** — widok powinien wrócić do zasięgu `±25 km` wokół HQ. Powtórz test po włączeniu pauzy (`Spacja`) — zarówno **`R`** (reset widoku), jak i **`C`** (czyszczenie śladów) powinny zadziałać natychmiast również w trakcie pauzy.
3. **Reset śladów przy restarcie radaru:**
   Zatrzymaj klienta `./tc` (`Ctrl+C`) po kilkunastu sekundach i uruchom go ponownie. Stare ślady tego radaru powinny zostać wyczyszczone przy ponownej rejestracji zamiast ciągnąć linię przez całą mapę.
4. **Parametry zbliżenia (`CPA`, `DCPA`, `TCPA`, `CPAIUOT`, `TBH`, `Score`):**
   - Kliknij lewym przyciskiem myszy cel `#102` (startuje w `(100, -21762)` z prędkością `(0, 310)`). Na mapie pojawi się linia predykcji do punktu `CPA` (`x` w okolicy `(100, 0)`) oraz odcinek `DCPA` do HQ, a w panelu inspekcji zobaczysz `DCPA ≈ 100 m`, `Score_CPA ≈ 0.99` oraz malejące `TCPA` i `TBH`.
   - Po ok. 70 s, gdy `#102` minie HQ, `TCPA` stanie się ujemne (`TCPA < 0`), status zmieni się na `CPA MINIĘTY / ODDALANIE`, a `Score_CPA` i `Score_TBH` spadną do `0.000`.
5. **Praca z wieloma radarami jednocześnie:**
   Uruchom drugi radar z opóźnieniem kilku sekund (`./tc 2 -1500.0 800.0 25.0 radar_data.json`). Na mapie powinny pojawić się niezależne ślady `R1:#101`, `R2:#101`, `R1:#102`, `R2:#102` bez wzajemnego nadpisywania pozycji.

### 3. Ręczny test Wariantu 2 (ruchomy obiekt chroniony)
Ponieważ `tewa_gui.py` modeluje HQ jako obiekt nieruchomy (`v_o = (0, 0)`), Wariant 2 (oba obiekty w ruchu + łamana `TBH`) można przetestować bezpośrednio z terminala:
```bash
python3 -c "
from threat_assessment import LinearThreatModel, ObjectState
da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 10.0))
target = ObjectState(position=(100.0, 100.0), velocity=(-10.0, 0.0))
res = LinearThreatModel().evaluate(da, target, c_max=500.0, tbh_max=40.0)
print(res.metrics)
print(res.scores)
"
```
Oczekiwany wynik: `tcpa=10.0`, `dcpa=0.0`, `tbh=20.0`, `score_cpa=1.0`, `score_tbh=0.5`.

---

## Struktura plików projektu

```text
TEWA/
├── protocol.h                   # Wspólne definicje struktur pakietów sieciowych i stałych
├── tcp_server.c                 # Kod źródłowy wielowątkowego serwera TCP + konwersja ENU + UDP
├── tcp_client.c                 # Kod źródłowy symulatora kinematycznego 10 Hz i radaru
├── radar_data.json              # Konfiguracja startowa celów (pozycja ENU, prędkość, Pd, szum)
├── threat_assessment.py         # Moduł oceny zagrożenia (CPA/DCPA, TCPA, CPAIUOT, TBH, COS/ROT)
├── tewa_gui.py                  # Interaktywny ekran taktyczny PPI w Pythonie (QtAgg)
├── tests/
│   └── test_threat_assessment.py # Testy jednostkowe modułu threat_assessment.py
└── docs/
    ├── README.md                # Dokumentacja projektu
    ├── dokumentacja_projektu_tewa.md
    └── uml_tewa.md              # Diagramy UML systemu
```
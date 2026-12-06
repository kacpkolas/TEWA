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

## Struktura plików projektu

```text
TEWA/
├── protocol.h        # Wspólne definicje struktur pakietów sieciowych i stałych
├── tcp_server.c      # Kod źródłowy wielowątkowego serwera TCP + konwersja ENU + UDP
├── tcp_client.c      # Kod źródłowy symulatora kinematycznego 10 Hz i radaru
├── ts                # Skompilowany plik wykonywalny serwera (powstaje po kompilacji)
├── tc                # Skompilowany plik wykonywalny klienta (powstaje po kompilacji)
├── radar_data.json   # Konfiguracja startowa celów (pozycja ENU, prędkość, Pd, szum)
├── tewa_gui.py       # Interaktywny ekran taktyczny PPI w Pythonie (QtAgg)
└── README.md         # Dokumentacja projektu
```
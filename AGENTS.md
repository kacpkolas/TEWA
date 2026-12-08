# AGENTS.md — Przewodnik po repozytorium TEWA

## Szybkie komendy
- Kompilacja binariów C (`build/ts`, `build/tc`): `make build`
- Testy jednostkowe Pythona: `make test` (lub `python3 -m unittest discover -s tests -v`)
- Uruchomienie GUI: `make gui` (lub `python3 -m tewa.gui`)
- Uruchomienie serwera / klienta: `./build/ts` oraz `./build/tc <radar_id> <x> <y> <z> scenarios/radar_data.json`

## Architektura i podział odpowiedzialności
- `c/include/protocol.h`, `c/tcp_server.c`, `c/tcp_client.c`: warstwa sieciowa C (binarne ramki TCP na porcie `12345`, konwersja sferyczne → ENU, strumień JSON po UDP na `127.0.0.1:12346`).
- `tewa/threat_assessment.py`: czysta matematyka oceny zagrożeń (`CPA/DCPA`, `TCPA`, `CPAIUOT`, `TBH`, normalizacja `[0, 1]`, modele `LinearThreatModel` i `CurvilinearThreatModel`). Zero zależności od GUI/Qt.
- `tewa/tracking.py`: filtr Kalmana (`AxisKalmanFilter`) oraz `TrackerManager`. Zero zależności od GUI/Qt i gniazd sieciowych.
- `tewa/gui.py`: wyłącznie warstwa wizualizacji Matplotlib/QtAgg (`TewaGuiApp`, `main()`). Nie powinna wykonywać efektów ubocznych przy imporcie.
- `scenarios/`: pliki konfiguracyjne symulacji (`radar_data.json` w formacie NDJSON — jeden obiekt na linię).

## Konwencje
- Układ współrzędnych **ENU**: `X = East (+)`, `Y = North (+)`, `Z = Up (+)`; `HQ = (0.0, 0.0, 15.0)`.
- Azymut / `COG`: `0° = +Y (North)`, `90° = +X (East)`, `ROT > 0` zgodnie z ruchem wskazówek zegara.
- Kontrakt JSON między C a Pythonem opisuje `docs/udp_protocol.md`.
- Przy każdej zmianie w `tewa/` uruchom `make test`; przy zmianach w `c/` uruchom `make build`.

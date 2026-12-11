# AGENTS.md — Przewodnik po repozytorium TEWA

## Szybkie komendy
- Kompilacja binariów C (`build/ws`, `build/ts`, `build/tc`): `make build`
- Testy jednostkowe Pythona: `make test` (lub `python3 -m unittest discover -s tests -v`)
- Uruchomienie GUI: `make gui` (lub `python3 -m tewa.gui`)
- Uruchomienie symulatora obiektów / serwera / klienta: `./build/ws scenarios/radar_data.json`, `./build/ts` oraz `./build/tc <radar_id> <x> <y> <z>`

## Architektura i podział odpowiedzialności
- `c/include/protocol.h`, `c/include/net_utils.h`: definicje ramek binarnych TCP (`WorldSnapshot` na porcie `12344`, `Packet` na porcie `12345`) oraz wspólne funkcje sieciowe.
- `c/world_sim.c` (`build/ws`): centralny symulator scenariusza/obiektów (wczytuje `scenarios/*.json`, symuluje wspólną kinematykę ENU 10 Hz od startu i rozsyła `WorldSnapshot` przez TCP na porcie `12344` do wszystkich stacji `tc`).
- `c/tcp_client.c` (`build/tc`): symulator stacji radarowej (pobiera `WorldSnapshot` z `ws`, przelicza pozycję obiektów na lokalne współrzędne sferyczne z szumem Gaussa i `Pd`, wysyła `MSG_REGISTER`/`MSG_RADAR_DATA` przez TCP na port `12345` do `ts`).
- `c/tcp_server.c` (`build/ts`): warstwa serwerowa TEWA (odbiera ramki TCP na porcie `12345`, konwertuje sferyczne → ENU, strumieniuje JSON po UDP na `127.0.0.1:12346`).
- `tewa/threat_assessment.py`: czysta matematyka oceny zagrożeń (`CPA/DCPA`, `TCPA`, `CPAIUOT`, `TBH`, normalizacja `[0, 1]`, modele `LinearThreatModel` i `CurvilinearThreatModel`). Zero zależności od GUI/Qt.
- `tewa/tracking.py`: filtr Kalmana (`AxisKalmanFilter`) oraz `TrackerManager`. Zero zależności od GUI/Qt i gniazd sieciowych.
- `tewa/gui.py`: wyłącznie warstwa wizualizacji Matplotlib/QtAgg (`TewaGuiApp`, `main()`). Nie powinna wykonywać efektów ubocznych przy imporcie.
- `scenarios/`: pliki konfiguracyjne symulacji (`radar_data.json` w formacie NDJSON — jeden obiekt na linię).

## Konwencje
- Układ współrzędnych **ENU**: `X = East (+)`, `Y = North (+)`, `Z = Up (+)`; `HQ = (0.0, 0.0, 15.0)`.
- Azymut / `COG`: `0° = +Y (North)`, `90° = +X (East)`, `ROT > 0` zgodnie z ruchem wskazówek zegara.
- Kontrakt JSON między C a Pythonem opisuje `docs/udp_protocol.md`.
- Przy każdej zmianie w `tewa/` uruchom `make test`; przy zmianach w `c/` uruchom `make build`.

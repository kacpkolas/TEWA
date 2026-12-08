# Protokół UDP (C Server → Python GUI)

Serwer `c/tcp_server.c` wysyła jednokierunkowe komunikaty JSON (UTF-8, jeden datagram na zdarzenie) na adres `127.0.0.1:12346` do `tewa/gui.py` / `tewa/tracking.py`.

## 1. Zdarzenie `radar` (rejestracja / rozłączenie stacji)

Rejestracja (`active = 1`):
```json
{"event":"radar","radar_id":1,"x":100.00,"y":250.00,"z":10.00,"active":1}
```

Rozłączenie (`active = 0`):
```json
{"event":"radar","radar_id":1,"active":0}
```

## 2. Zdarzenie `detection` (pomiar celu po konwersji do ENU)

```json
{"event":"detection","radar_id":1,"target_id":101,"x":10772.15,"y":10864.80,"z":3344.20,"dist_hq":15660.42,"vr":-240.12,"ts":1733612345678}
```

| Pole | Typ | Jednostka / Opis |
| :--- | :--- | :--- |
| `radar_id` | `int` | Identyfikator stacji radarowej |
| `target_id` | `int` | Identyfikator celu |
| `x`, `y`, `z` | `float` | Pozycja celu w globalnym układzie ENU `[m]` |
| `dist_hq` | `float` | Dystans 3D od HQ `(0, 0, 15)` `[m]` |
| `vr` | `float` | Prędkość radialna względem radaru `[m/s]` (`< 0` = zbliżanie) |
| `ts` | `int` | Znacznik czasu pomiaru `[ms]` (`CLOCK_REALTIME`) |

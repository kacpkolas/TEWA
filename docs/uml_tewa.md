# Diagramy UML — System TEWA

Diagramy wygenerowane na podstawie aktualnych plików źródłowych projektu: `protocol.h`, `tcp_client.c`, `tcp_server.c`, `tewa_gui.py` oraz `radar_data.json`.

---

## 1. Diagram klas i struktur danych (`classDiagram`)

Odzwierciedla struktury protokołu (`protocol.h`), symulator radaru (`tcp_client.c`), serwer wielowątkowy (`tcp_server.c`), wizualizację (`tewa_gui.py`) oraz format danych wejściowych (`radar_data.json`).

```mermaid
classDiagram
    class MessageType {
        <<enumeration>>
        MSG_REGISTER = 1
        MSG_RADAR_DATA = 2
    }

    class Position3D {
        +double x
        +double y
        +double z
    }

    class RadarRegister {
        +int radar_id
        +char[64] desc
        +Position3D pos
    }

    class RadarData {
        +int radar_id
        +int target_id
        +double azimuth_deg
        +double elevation_deg
        +double range_m
        +double velocity_mps
        +uint64_t timestamp_ms
    }

    class Packet {
        +MessageType type
        +RadarRegister reg
        +RadarData data
    }

    class SimTarget {
        +int active
        +int target_id
        +double x
        +double y
        +double z
        +double vx
        +double vy
        +double vz
        +double pd
        +double sigma_r
        +double sigma_deg
        +double sigma_v
    }

    class TcpClient {
        +SimTarget[32] targets
        +Position3D radar_pos
        +current_time_ms() uint64_t
        +rand_gaussian(sigma) double
        +rand_uniform() double
        +parse_target_line(line, t) int
        +load_scenario(path, targets, max_targets) int
        +measure_target(radar_pos, t, out) void
        +main(argc, argv) int
    }

    class RadarNode {
        +int active
        +RadarRegister info
        +char[INET_ADDRSTRLEN] ip
    }

    class ClientArgs {
        +int clientfd
        +sockaddr_in addr
    }

    class TcpServer {
        +Position3D server_pos
        +RadarNode[16] radar_registry
        +pthread_mutex_t registry_mutex
        +int gui_sockfd
        +sockaddr_in gui_addr
        +init_gui_socket() void
        +send_to_gui(json_msg) void
        +recv_all(sockfd, buf, len) int
        +handle_client(arg) void*
        +main() int
    }

    class TewaGui {
        +Lock lock
        +dict radars
        +dict targets
        +dict ui_state
        +Thread listener_thread
        +FuncAnimation ani
        +udp_listener() void
        +set_map_limits(limit) void
        +on_scroll(event) void
        +on_click(event) void
        +on_key(event) void
        +on_close(event) void
        +update_plot(frame) void
    }

    class RadarDataJson {
        <<config>>
        +int target_id
        +double x
        +double y
        +double z
        +double vx
        +double vy
        +double vz
        +double pd
        +double sigma_r
        +double sigma_deg
        +double sigma_v
    }

    Packet *-- MessageType : type
    Packet *-- RadarRegister : payload.reg
    Packet *-- RadarData : payload.data
    RadarRegister *-- Position3D : pos
    TcpClient o-- SimTarget : targets[32]
    TcpClient *-- Position3D : radar_pos
    TcpClient ..> RadarDataJson : wczytuje w load_scenario()
    TcpClient ..> Packet : wysyla przez TCP
    RadarNode *-- RadarRegister : info
    TcpServer *-- Position3D : server_pos
    TcpServer o-- RadarNode : radar_registry[16]
    TcpServer ..> ClientArgs : tworzy dla watku
    TcpServer ..> Packet : odbiera przez TCP
    TcpServer ..> TewaGui : wysyla JSON przez UDP
```

---

## 2. Diagram architektury / komponentów (`flowchart LR`)

Pokazuje podział systemu na moduły, kanały komunikacji sieciowej oraz kierunek przepływu danych.

```mermaid
flowchart LR
    JSON["radar_data.json\n(cele: ENU, v, Pd, szum)"]
    CLIENT["Symulator stacji radarowej\n(tcp_client.c -> ./tc)\nkinematyka 10 Hz + szum Gaussa"]
    SERVER["Jednostka Glowna / Serwer TEWA\n(tcp_server.c -> ./ts)\nTCP :12345 | ENU + dystans HQ"]
    GUI["Ekran Taktyczny PPI\n(tewa_gui.py)\nMatplotlib + QtAgg | UDP 127.0.0.1:12346"]

    JSON -->|"load_scenario()"| CLIENT
    CLIENT -->|"TCP :12345\nbinarne Packet (MSG_REGISTER, MSG_RADAR_DATA)"| SERVER
    SERVER -->|"TCP :12345\nACK (OK: Radar zarejestrowany)"| CLIENT
    SERVER -->|"UDP 127.0.0.1:12346\nJSON (event: radar / detection)"| GUI
```

---

## 3. Diagram sekwencji (`sequenceDiagram`)

Przedstawia pełny przebieg działania pomiędzy użytkownikiem, GUI (`tewa_gui.py`), serwerem (`tcp_server.c`) i klientem (`tcp_client.c`).

```mermaid
sequenceDiagram
    actor User as Uzytkownik
    participant GUI as tewa_gui.py (UDP :12346)
    participant Server as tcp_server.c (TCP :12345)
    participant Client as tcp_client.c (./tc)

    User->>GUI: Uruchomienie python3 tewa_gui.py
    activate GUI
    GUI->>GUI: Start watku udp_listener() i animacji update_plot()

    User->>Server: Uruchomienie ./ts
    activate Server
    Server->>Server: init_gui_socket() + bind/listen(:12345)

    User->>Client: Uruchomienie ./tc radar_id x y z radar_data.json
    activate Client
    Client->>Client: load_scenario() -> wczytanie SimTarget[]
    Client->>Server: connect() na 127.0.0.1:12345
    Server->>Server: accept() + pthread_create(handle_client)

    Client->>Server: Packet(MSG_REGISTER, RadarRegister)
    Server->>Server: Zapis do radar_registry (mutex)
    Server-->>GUI: UDP JSON {"event":"radar","active":1,...}
    Server-->>Client: TCP "OK: Radar zarejestrowany"

    loop Petla symulacji 10 Hz (usleep 100 ms)
        Client->>Client: Krok kinematyczny ENU (x += vx * dt)
        Client->>Client: Sprawdzenie Pd (rand_uniform() <= pd)
        opt Cel wykryty
            Client->>Client: measure_target() -> sferyczne + szum Gaussa
            Client->>Server: Packet(MSG_RADAR_DATA, RadarData)
            Server->>Server: Konwersja sferyczne -> ENU + dystans do HQ
            Server-->>GUI: UDP JSON {"event":"detection",...}
            GUI->>GUI: Aktualizacja targets/trail + przerysowanie mapy (200 ms)
        end
    end

    Client->>Server: Zamkniecie polaczenia
    deactivate Client
    Server->>Server: Dezaktywacja slotu w radar_registry (mutex)
    Server-->>GUI: UDP JSON {"event":"radar","active":0}
    deactivate Server
    deactivate GUI
```

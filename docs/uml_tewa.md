# Diagramy UML — System TEWA

Diagramy zaktualizowane dla architektury z centralnym symulatorem obiektów: `scenarios/*.json` $\rightarrow$ `c/world_sim.c` (`./build/ws`) $\rightarrow$ `c/tcp_client.c` (`./build/tc`) $\rightarrow$ `c/tcp_server.c` (`./build/ts`) $\rightarrow$ `tewa/gui.py`.

---

## 1. Diagram klas i struktur danych (`classDiagram`)

Odzwierciedla struktury protokołu (`c/include/protocol.h`), centralny symulator obiektów (`c/world_sim.c`), symulator radaru (`c/tcp_client.c`), serwer wielowątkowy (`c/tcp_server.c`) oraz wizualizację (`tewa/gui.py`).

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

    class WorldTargetState {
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

    class WorldSnapshot {
        +uint64_t timestamp_ms
        +double sim_time_s
        +int target_count
        +WorldTargetState[32] targets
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
        +double turn_rate_deg
        +double turn_start_s
        +double turn_duration_s
        +double accel_mps2
    }

    class WorldSim {
        +SimTarget[32] targets
        +WorldClient[32] clients
        +load_scenario(path, targets, max_targets) int
        +step_target_kinematics(t, sim_time_s, dt) void
        +build_snapshot(...) void
        +broadcast_snapshot(snap) void
        +main(argc, argv) int
    }

    class TcpClient {
        +Position3D radar_pos
        +rand_gaussian(sigma) double
        +rand_uniform() double
        +measure_target(radar_pos, wt, ts, out) void
        +main(argc, argv) int
    }

    class RadarNode {
        +int active
        +RadarRegister info
        +char[INET_ADDRSTRLEN] ip
    }

    class TcpServer {
        +Position3D server_pos
        +RadarNode[16] radar_registry
        +pthread_mutex_t registry_mutex
        +int gui_sockfd
        +sockaddr_in gui_addr
        +init_gui_socket(udp_port) void
        +send_to_gui(json_msg) void
        +handle_client(arg) void*
        +main(argc, argv) int
    }

    class TewaGuiApp {
        +TrackerManager tracker
        +LinearThreatModel threat_model
        +dict ui_state
        +start_listener() void
        +render_scene() void
    }

    Packet *-- MessageType : type
    Packet *-- RadarRegister : payload.reg
    Packet *-- RadarData : payload.data
    RadarRegister *-- Position3D : pos
    WorldSnapshot *-- WorldTargetState : targets[32]
    WorldSim o-- SimTarget : targets[32]
    WorldSim ..> WorldSnapshot : rozsyła TCP :12344
    TcpClient *-- Position3D : radar_pos
    TcpClient ..> WorldSnapshot : odbiera TCP :12344
    TcpClient ..> Packet : wysyła TCP :12345
    RadarNode *-- RadarRegister : info
    TcpServer *-- Position3D : server_pos
    TcpServer o-- RadarNode : radar_registry[16]
    TcpServer ..> Packet : odbiera TCP :12345
    TcpServer ..> TewaGuiApp : wysyła JSON UDP :12346
```

---

## 2. Diagram architektury / komponentów (`flowchart LR`)

Pokazuje podział systemu na moduły, kanały komunikacji sieciowej oraz kierunek przepływu danych.

```mermaid
flowchart LR
    JSON["scenarios/*.json\n(cele: ENU, v, manewry, Pd, szum)"]
    WS["Centralny symulator obiektow\n(c/world_sim.c -> ./build/ws)\nkinematyka 10 Hz | TCP :12344"]
    TC1["Stacja radarowa 1\n(c/tcp_client.c -> ./build/tc 1 ...)"]
    TC2["Stacja radarowa 2\n(c/tcp_client.c -> ./build/tc 2 ...)"]
    TC3["Stacja radarowa 3...\n(c/tcp_client.c -> ./build/tc 3 ...)"]
    SERVER["Jednostka Glowna / Serwer TEWA\n(c/tcp_server.c -> ./build/ts)\nTCP :12345 | ENU + dystans HQ"]
    GUI["Ekran Taktyczny PPI\n(tewa/gui.py)\nMatplotlib + QtAgg | UDP 127.0.0.1:12346"]

    JSON -->|"load_scenario()"| WS
    WS -->|"TCP :12344\nWorldSnapshot (10 Hz)"| TC1
    WS -->|"TCP :12344\nWorldSnapshot (10 Hz)"| TC2
    WS -->|"TCP :12344\nWorldSnapshot (10 Hz)"| TC3
    TC1 -->|"TCP :12345\nMSG_REGISTER / MSG_RADAR_DATA"| SERVER
    TC2 -->|"TCP :12345\nMSG_REGISTER / MSG_RADAR_DATA"| SERVER
    TC3 -->|"TCP :12345\nMSG_REGISTER / MSG_RADAR_DATA"| SERVER
    SERVER -->|"UDP 127.0.0.1:12346\nJSON (event: radar / detection)"| GUI
```

---

## 3. Diagram sekwencji (`sequenceDiagram`)

Przedstawia pełny przebieg działania pomiędzy użytkownikiem, GUI (`tewa/gui.py`), serwerem (`c/tcp_server.c`), symulatorem obiektów (`c/world_sim.c`) oraz wieloma stacjami radarowymi (`c/tcp_client.c`).

```mermaid
sequenceDiagram
    actor User as Uzytkownik
    participant GUI as tewa/gui.py (UDP :12346)
    participant Server as ./build/ts (TCP :12345)
    participant World as ./build/ws (TCP :12344)
    participant TC1 as ./build/tc 1
    participant TC2 as ./build/tc 2

    User->>GUI: make gui
    activate GUI

    User->>Server: ./build/ts
    activate Server

    User->>World: ./build/ws scenarios/radar_data.json
    activate World
    World->>World: load_scenario() + start zegara 10 Hz

    User->>TC1: ./build/tc 1 100 250 10
    activate TC1
    TC1->>World: connect() :12344
    TC1->>Server: connect() :12345 + MSG_REGISTER(radar_id=1)
    Server-->>GUI: UDP JSON {"event":"radar","radar_id":1,"active":1}
    Server-->>TC1: ACK "OK: Radar zarejestrowany"

    User->>TC2: ./build/tc 2 -1500 800 25
    activate TC2
    TC2->>World: connect() :12344
    TC2->>Server: connect() :12345 + MSG_REGISTER(radar_id=2)
    Server-->>GUI: UDP JSON {"event":"radar","radar_id":2,"active":1}
    Server-->>TC2: ACK "OK: Radar zarejestrowany"

    loop Petla symulacji 10 Hz w ws
        World->>World: build_snapshot() + step_target_kinematics()
        World-->>TC1: WorldSnapshot (stan ENU + Pd/szumy)
        World-->>TC2: WorldSnapshot (ten sam stan i timestamp_ms)
        TC1->>TC1: Pd + measure_target() wzgledem Radaru 1
        TC2->>TC2: Pd + measure_target() wzgledem Radaru 2
        TC1->>Server: MSG_RADAR_DATA
        TC2->>Server: MSG_RADAR_DATA
        Server-->>GUI: UDP JSON {"event":"detection","radar_id":1,...}
        Server-->>GUI: UDP JSON {"event":"detection","radar_id":2,...}
    end

    deactivate TC1
    deactivate TC2
    deactivate World
    deactivate Server
    deactivate GUI
```

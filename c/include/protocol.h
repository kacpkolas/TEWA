#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define WORLD_SIM_PORT 12344
#define SERVER_PORT 12345
#define MAX_RADARS 16
#define MAX_TARGETS 32
#define MAX_WORLD_CLIENTS 32

typedef enum {
    MSG_REGISTER = 1,    // Rejestracja radaru i jego pozycji
    MSG_RADAR_DATA = 2   // Cykliczne dane pomiarowe (10 Hz)
} MessageType;

// Pozycja w przestrzeni 3D (np. w metrach, układ lokalny ENU)
typedef struct {
    double x;
    double y;
    double z;
} Position3D;

// Dane rejestracyjne radaru (odpowiednik wcześniejszego weaponData)
typedef struct {
    int radar_id;
    char desc[64];
    Position3D pos;
} RadarRegister;

// Przetworzone dane pomiarowe z radaru (czytelne dla algorytmów TEWA)
typedef struct {
    int radar_id;
    int target_id;
    double azimuth_deg;     // Azymut [stopnie]
    double elevation_deg;   // Elewacja [stopnie]
    double range_m;         // Odległość [metry]
    double velocity_mps;    // Prędkość radialna [m/s]
    uint64_t timestamp_ms;  // Znacznik czasu [ms]
} RadarData;

// Główny pakiet przesyłany przez TCP (tc -> ts)
typedef struct {
    MessageType type;
    union {
        RadarRegister reg;
        RadarData data;
    } payload;
} Packet;

// Prawdziwy stan pojedynczego obiektu w ENU oraz parametry detekcji ze scenariusza
typedef struct {
    int target_id;
    double x;
    double y;
    double z;
    double vx;
    double vy;
    double vz;
    double pd;          // Prawdopodobieństwo wykrycia [0.0 - 1.0]
    double sigma_r;     // Odchylenie std szumu odległości [m]
    double sigma_deg;   // Odchylenie std szumu kątowego [stopnie]
    double sigma_v;     // Odchylenie std szumu prędkości radialnej [m/s]
} WorldTargetState;

// Klatka stanu wszystkich obiektów rozsyłana przez world_sim (ws -> tc)
typedef struct {
    uint64_t timestamp_ms;                  // Znacznik czasu klatki [ms]
    double sim_time_s;                      // Czas symulacji od startu world_sim [s]
    int target_count;                       // Liczba aktywnych obiektów (0..MAX_TARGETS)
    WorldTargetState targets[MAX_TARGETS];
} WorldSnapshot;

#endif
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "net_utils.h"
#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Generator szumu Gaussa N(0, sigma) metodą Boxa-Mullera
static double rand_gaussian(double sigma) {
    if (sigma <= 0.0) return 0.0;
    double u1 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    double u2 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    double z0 = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
    return z0 * sigma;
}

static double rand_uniform(void) {
    return (double)rand() / (double)RAND_MAX;
}

// Konwersja stanu celu z globalnego ENU na pomiar sferyczny względem radaru + szum
static void measure_target(
    const Position3D *radar_pos,
    const WorldTargetState *t,
    uint64_t timestamp_ms,
    RadarData *out
) {
    double dx = t->x - radar_pos->x;
    double dy = t->y - radar_pos->y;
    double dz = t->z - radar_pos->z;

    double horiz_dist = hypot(dx, dy);
    double range = sqrt(dx * dx + dy * dy + dz * dz);
    if (range < 1e-3) range = 1e-3;

    // Azymut w układzie ENU: 0° = North (+Y), 90° = East (+X), zakres [0, 360)
    double az_rad = atan2(dx, dy);
    double az_deg = az_rad * (180.0 / M_PI);
    if (az_deg < 0.0) az_deg += 360.0;

    // Elewacja [-90, 90]
    double el_deg = atan2(dz, horiz_dist) * (180.0 / M_PI);

    // Prędkość radialna (rzut wektora prędkości na kierunek radar -> cel; ujemna = zbliżanie)
    double vr = (dx * t->vx + dy * t->vy + dz * t->vz) / range;

    // Dodanie szumu pomiarowego
    double noisy_az = fmod(az_deg + rand_gaussian(t->sigma_deg), 360.0);
    while (noisy_az < 0.0) noisy_az += 360.0;
    double noisy_el = el_deg + rand_gaussian(t->sigma_deg);
    double noisy_r  = fmax(1.0, range + rand_gaussian(t->sigma_r));
    double noisy_v  = vr + rand_gaussian(t->sigma_v);

    out->target_id     = t->target_id;
    out->azimuth_deg   = noisy_az;
    out->elevation_deg = noisy_el;
    out->range_m       = noisy_r;
    out->velocity_mps  = noisy_v;
    out->timestamp_ms  = timestamp_ms;
}

static void print_usage(const char *prog) {
    printf("Użycie: %s <radar_id> <x> <y> <z> [--world-host IP] [--world-port PORT] [--server-host IP] [--server-port PORT]\n", prog);
    printf("Przykład: %s 1 100.0 250.0 10.0\n", prog);
}

static int parse_port(const char *str, const char *flag_name) {
    int port = atoi(str);
    if (port <= 0 || port > 65535) {
        fprintf(stderr, "Nieprawidłowa wartość dla %s: %s\n", flag_name, str);
        return -1;
    }
    return port;
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);

    if (argc < 5) {
        print_usage(argv[0]);
        return 1;
    }

    int radar_id = atoi(argv[1]);
    Position3D radar_pos = { atof(argv[2]), atof(argv[3]), atof(argv[4]) };
    const char *world_host = "127.0.0.1";
    int world_port = WORLD_SIM_PORT;
    const char *server_host = "127.0.0.1";
    int server_port = SERVER_PORT;

    for (int i = 5; i < argc; i++) {
        if (strcmp(argv[i], "--world-host") == 0 && i + 1 < argc) {
            world_host = argv[++i];
        } else if (strcmp(argv[i], "--world-port") == 0 && i + 1 < argc) {
            world_port = parse_port(argv[++i], "--world-port");
            if (world_port < 0) return 1;
        } else if (strcmp(argv[i], "--server-host") == 0 && i + 1 < argc) {
            server_host = argv[++i];
        } else if (strcmp(argv[i], "--server-port") == 0 && i + 1 < argc) {
            server_port = parse_port(argv[++i], "--server-port");
            if (server_port < 0) return 1;
        } else {
            fprintf(stderr, "Nieznany argument '%s'. Plik scenariusza JSON wczytuje teraz ./build/ws <plik_json>.\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    // Różne ziarno RNG dla różnych radarów uruchomionych w tej samej sekundzie
    srand((unsigned int)time(NULL) ^ (unsigned int)(radar_id * 7919) ^ (unsigned int)getpid());

    int world_fd = connect_tcp(world_host, world_port);
    if (world_fd < 0) {
        fprintf(stderr, "[RADAR %d] Nie udało się połączyć z symulatorem obiektów (%s:%d). Uruchom najpierw ./build/ws <plik_json>.\n",
                radar_id, world_host, world_port);
        return 1;
    }
    printf("[RADAR %d] Połączono z symulatorem obiektów (%s:%d).\n", radar_id, world_host, world_port);

    int server_fd = connect_tcp(server_host, server_port);
    if (server_fd < 0) {
        fprintf(stderr, "[RADAR %d] Nie udało się połączyć z serwerem TEWA (%s:%d).\n",
                radar_id, server_host, server_port);
        close(world_fd);
        return 1;
    }

    // 1. Rejestracja radaru w serwerze TEWA (ts)
    Packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = MSG_REGISTER;
    pkt.payload.reg.radar_id = radar_id;
    snprintf(pkt.payload.reg.desc, sizeof(pkt.payload.reg.desc), "Radar_%d", radar_id);
    pkt.payload.reg.pos = radar_pos;

    if (send_all(server_fd, &pkt, sizeof(Packet)) <= 0) {
        perror("send");
        close(world_fd);
        close(server_fd);
        return 1;
    }

    char ack[128] = {0};
    ssize_t ack_len = recv(server_fd, ack, sizeof(ack) - 1, 0);
    if (ack_len <= 0) {
        fprintf(stderr, "[RADAR %d] Brak odpowiedzi rejestracji od serwera TEWA.\n", radar_id);
        close(world_fd);
        close(server_fd);
        return 1;
    }
    printf("[RADAR %d] Odpowiedź serwera: %s\n", radar_id, ack);

    // 2. Odbiór wspólnego stanu obiektów z world_sim i wysyłka lokalnych pomiarów do ts
    WorldSnapshot snap;
    int rc;
    while ((rc = recv_all(world_fd, &snap, sizeof(WorldSnapshot))) > 0) {
        if (snap.target_count < 0 || snap.target_count > MAX_TARGETS) {
            fprintf(stderr, "[RADAR %d] Nieprawidłowa liczba celów w ramce: %d\n",
                    radar_id, snap.target_count);
            continue;
        }

        for (int i = 0; i < snap.target_count; i++) {
            const WorldTargetState *wt = &snap.targets[i];

            // Symulacja prawdopodobieństwa wykrycia (Pd) niezależnie dla każdej stacji
            if (rand_uniform() > wt->pd) {
                continue;
            }

            memset(&pkt, 0, sizeof(pkt));
            pkt.type = MSG_RADAR_DATA;
            pkt.payload.data.radar_id = radar_id;
            measure_target(&radar_pos, wt, snap.timestamp_ms, &pkt.payload.data);

            if (send_all(server_fd, &pkt, sizeof(Packet)) <= 0) {
                perror("send");
                close(world_fd);
                close(server_fd);
                return 1;
            }
        }
    }

    if (rc == 0) {
        printf("[RADAR %d] Symulator obiektów (ws) zakończył połączenie.\n", radar_id);
    } else {
        perror("recv");
    }

    close(world_fd);
    close(server_fd);
    return (rc == 0) ? 0 : 1;
}

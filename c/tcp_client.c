#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <math.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define MAX_TARGETS 32
#define UPDATE_HZ 10.0

typedef struct {
    int active;
    int target_id;
    double x, y, z;          // Aktualna pozycja w globalnym układzie ENU [m]
    double vx, vy, vz;       // Wektor prędkości w ENU [m/s]
    double pd;               // Prawdopodobieństwo wykrycia [0.0 - 1.0]
    double sigma_r;          // Odchylenie std szumu odległości [m]
    double sigma_deg;        // Odchylenie std szumu kątowego [stopnie]
    double sigma_v;          // Odchylenie std szumu prędkości radialnej [m/s]
    double turn_rate_deg;    // Prędkość kątowa zwrotu [deg/s] (+ zgodnie z ruchem wskazówek)
    double turn_start_s;     // Czas rozpoczęcia manewru [s]
    double turn_duration_s;  // Czas trwania manewru [s] (<= 0 oznacza ciągły zwrot)
    double accel_mps2;       // Przyspieszenie styczne (COS) podczas manewru [m/s^2]
} SimTarget;

uint64_t current_time_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)(ts.tv_sec) * 1000 + (ts.tv_nsec / 1000000);
}

// Generator szumu Gaussa N(0, sigma) metodą Boxa-Mullera
double rand_gaussian(double sigma) {
    if (sigma <= 0.0) return 0.0;
    double u1 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    double u2 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    double z0 = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
    return z0 * sigma;
}

double rand_uniform(void) {
    return (double)rand() / (double)RAND_MAX;
}

int parse_target_line(const char *line, SimTarget *t) {
    const char *p;
    memset(t, 0, sizeof(SimTarget));

    if ((p = strstr(line, "\"target_id\""))) sscanf(p, "\"target_id\"%*[^0-9-]%d", &t->target_id);
    else return 0;

    if ((p = strstr(line, "\"x\"")))  sscanf(p, "\"x\"%*[^0-9.-]%lf", &t->x);
    if ((p = strstr(line, "\"y\"")))  sscanf(p, "\"y\"%*[^0-9.-]%lf", &t->y);
    if ((p = strstr(line, "\"z\"")))  sscanf(p, "\"z\"%*[^0-9.-]%lf", &t->z);
    if ((p = strstr(line, "\"vx\""))) sscanf(p, "\"vx\"%*[^0-9.-]%lf", &t->vx);
    if ((p = strstr(line, "\"vy\""))) sscanf(p, "\"vy\"%*[^0-9.-]%lf", &t->vy);
    if ((p = strstr(line, "\"vz\""))) sscanf(p, "\"vz\"%*[^0-9.-]%lf", &t->vz);

    t->pd = 1.0;
    if ((p = strstr(line, "\"pd\"")))        sscanf(p, "\"pd\"%*[^0-9.-]%lf", &t->pd);
    if ((p = strstr(line, "\"sigma_r\"")))         sscanf(p, "\"sigma_r\"%*[^0-9.-]%lf", &t->sigma_r);
    if ((p = strstr(line, "\"sigma_deg\"")))       sscanf(p, "\"sigma_deg\"%*[^0-9.-]%lf", &t->sigma_deg);
    if ((p = strstr(line, "\"sigma_v\"")))         sscanf(p, "\"sigma_v\"%*[^0-9.-]%lf", &t->sigma_v);
    if ((p = strstr(line, "\"turn_rate_deg\"")))   sscanf(p, "\"turn_rate_deg\"%*[^0-9.-]%lf", &t->turn_rate_deg);
    if ((p = strstr(line, "\"turn_start_s\"")))    sscanf(p, "\"turn_start_s\"%*[^0-9.-]%lf", &t->turn_start_s);
    if ((p = strstr(line, "\"turn_duration_s\""))) sscanf(p, "\"turn_duration_s\"%*[^0-9.-]%lf", &t->turn_duration_s);
    if ((p = strstr(line, "\"accel_mps2\"")))      sscanf(p, "\"accel_mps2\"%*[^0-9.-]%lf", &t->accel_mps2);

    t->active = 1;
    return 1;
}

void step_target_kinematics(SimTarget *t, double sim_time_s, double dt) {
    int in_maneuver = (sim_time_s >= t->turn_start_s) &&
                      (t->turn_duration_s <= 0.0 || sim_time_s < t->turn_start_s + t->turn_duration_s);

    if (in_maneuver) {
        if (t->turn_rate_deg != 0.0) {
            // Obrót wektora prędkości w ENU (ROT > 0 zgodnie z ruchem wskazówek zegara)
            double dtheta = t->turn_rate_deg * (M_PI / 180.0) * dt;
            double c = cos(dtheta);
            double s = sin(dtheta);
            double nvx = t->vx * c + t->vy * s;
            double nvy = -t->vx * s + t->vy * c;
            t->vx = nvx;
            t->vy = nvy;
        }
        if (t->accel_mps2 != 0.0) {
            double vh = hypot(t->vx, t->vy);
            if (vh > 1e-3) {
                double new_vh = fmax(10.0, vh + t->accel_mps2 * dt);
                double scale = new_vh / vh;
                t->vx *= scale;
                t->vy *= scale;
            }
        }
    }

    t->x += t->vx * dt;
    t->y += t->vy * dt;
    t->z += t->vz * dt;
}

int load_scenario(const char *path, SimTarget targets[], int max_targets) {
    FILE *fp = fopen(path, "r");
    if (!fp) {
        perror("fopen");
        return -1;
    }

    char line[1024];
    int count = 0;
    while (fgets(line, sizeof(line), fp) && count < max_targets) {
        if (parse_target_line(line, &targets[count])) {
            count++;
        }
    }
    fclose(fp);
    return count;
}

// Konwersja stanu celu z globalnego ENU na pomiar sferyczny względem radaru + szum
void measure_target(const Position3D *radar_pos, const SimTarget *t, RadarData *out) {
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
    double noisy_az = fmod(az_deg + rand_gaussian(t->sigma_deg) + 360.0, 360.0);
    double noisy_el = el_deg + rand_gaussian(t->sigma_deg);
    double noisy_r  = fmax(1.0, range + rand_gaussian(t->sigma_r));
    double noisy_v  = vr + rand_gaussian(t->sigma_v);

    out->target_id     = t->target_id;
    out->azimuth_deg   = noisy_az;
    out->elevation_deg = noisy_el;
    out->range_m       = noisy_r;
    out->velocity_mps  = noisy_v;
    out->timestamp_ms  = current_time_ms();
}

int main(int argc, char *argv[]) {
    if (argc < 6) {
        printf("Użycie: %s <radar_id> <x> <y> <z> <plik_json>\n", argv[0]);
        printf("Przykład: %s 1 100.0 250.0 10.0 radar_data.json\n", argv[0]);
        return 1;
    }

    int radar_id = atoi(argv[1]);
    Position3D radar_pos = { atof(argv[2]), atof(argv[3]), atof(argv[4]) };
    const char *json_path = argv[5];

    // Różne ziarno RNG dla różnych radarów uruchomionych w tej samej sekundzie
    srand((unsigned int)time(NULL) ^ (unsigned int)(radar_id * 7919));

    SimTarget targets[MAX_TARGETS];
    int target_count = load_scenario(json_path, targets, MAX_TARGETS);
    if (target_count <= 0) {
        fprintf(stderr, "Brak poprawnych celów w pliku %s\n", json_path);
        return 1;
    }
    printf("[RADAR %d] Załadowano %d celów ze scenariusza.\n", radar_id, target_count);

    int sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd < 0) { perror("socket"); return 1; }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(SERVER_PORT);
    inet_aton("127.0.0.1", &addr.sin_addr);

    if (connect(sockfd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("connect");
        close(sockfd);
        return 1;
    }

    // 1. Rejestracja radaru
    Packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = MSG_REGISTER;
    pkt.payload.reg.radar_id = radar_id;
    snprintf(pkt.payload.reg.desc, sizeof(pkt.payload.reg.desc), "Radar_%d", radar_id);
    pkt.payload.reg.pos = radar_pos;

    send(sockfd, &pkt, sizeof(Packet), 0);

    char ack[128] = {0};
    if (recv(sockfd, ack, sizeof(ack) - 1, 0) > 0) {
        printf("[RADAR %d] Odpowiedź serwera: %s\n", radar_id, ack);
    }

    // 2. Pętla symulacji 10 Hz (skanowanie wszystkich celów w jednej ramce czasowej)
    const double dt = 1.0 / UPDATE_HZ;
    const useconds_t sleep_us = (useconds_t)(dt * 1e6);
    double sim_time_s = 0.0;

    while (1) {
        for (int i = 0; i < target_count; i++) {
            if (!targets[i].active) continue;

            // Krok kinematyczny w globalnym ENU (z obsługą manewrów ROT/COS)
            step_target_kinematics(&targets[i], sim_time_s, dt);

            // Symulacja prawdopodobieństwa wykrycia (Pd)
            if (rand_uniform() > targets[i].pd) {
                continue; // Cel niewykryty w tym skanie (test dla predykcji Kalmana)
            }

            memset(&pkt, 0, sizeof(pkt));
            pkt.type = MSG_RADAR_DATA;
            pkt.payload.data.radar_id = radar_id;
            measure_target(&radar_pos, &targets[i], &pkt.payload.data);

            if (send(sockfd, &pkt, sizeof(Packet), 0) <= 0) {
                perror("send");
                close(sockfd);
                return 1;
            }
        }

        sim_time_s += dt;
        usleep(sleep_us);
    }

    close(sockfd);
    return 0;
}
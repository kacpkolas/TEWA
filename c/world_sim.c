#define _POSIX_C_SOURCE 200112L

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "net_utils.h"
#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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

typedef struct {
    int active;
    int fd;
    char ip[INET_ADDRSTRLEN];
    uint16_t port;
} WorldClient;

static WorldClient clients[MAX_WORLD_CLIENTS];
static pthread_mutex_t clients_mutex = PTHREAD_MUTEX_INITIALIZER;
static volatile sig_atomic_t running = 1;
static int listen_fd = -1;

static void handle_signal(int sig) {
    (void)sig;
    running = 0;
}

static int parse_target_line(const char *line, SimTarget *t) {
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
    if ((p = strstr(line, "\"pd\"")))              sscanf(p, "\"pd\"%*[^0-9.-]%lf", &t->pd);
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

static int load_scenario(const char *path, SimTarget targets[], int max_targets) {
    FILE *fp = fopen(path, "r");
    if (!fp) {
        perror("fopen");
        return -1;
    }

    char line[2048];
    int count = 0;
    while (fgets(line, sizeof(line), fp) && count < max_targets) {
        if (parse_target_line(line, &targets[count])) {
            count++;
        }
    }
    fclose(fp);
    return count;
}

static void step_target_kinematics(SimTarget *t, double sim_time_s, double dt) {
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

static void *accept_clients_thread(void *arg) {
    int server_fd = *(int *)arg;
    while (running) {
        struct sockaddr_in addr;
        socklen_t addr_len = sizeof(addr);
        int clientfd = accept(server_fd, (struct sockaddr *)&addr, &addr_len);
        if (clientfd < 0) {
            if (errno == EINTR) continue;
            if (!running) break;
            perror("accept");
            continue;
        }

        int flag = 1;
        setsockopt(clientfd, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
        struct timeval snd_timeout = { .tv_sec = 0, .tv_usec = 500000 };
        setsockopt(clientfd, SOL_SOCKET, SO_SNDTIMEO, &snd_timeout, sizeof(snd_timeout));

        char ip[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &addr.sin_addr, ip, sizeof(ip));
        uint16_t port = ntohs(addr.sin_port);

        int assigned_slot = -1;
        pthread_mutex_lock(&clients_mutex);
        for (int i = 0; i < MAX_WORLD_CLIENTS; i++) {
            if (!clients[i].active) {
                clients[i].active = 1;
                clients[i].fd = clientfd;
                snprintf(clients[i].ip, sizeof(clients[i].ip), "%s", ip);
                clients[i].port = port;
                assigned_slot = i;
                break;
            }
        }
        pthread_mutex_unlock(&clients_mutex);

        if (assigned_slot < 0) {
            fprintf(stderr, "[WORLD] Limit stacji radarowych (%d) osiągnięty, odrzucono %s:%u\n",
                    MAX_WORLD_CLIENTS, ip, port);
            close(clientfd);
        } else {
            printf("[WORLD] Podłączono stację radarową %s:%u (slot %d)\n", ip, port, assigned_slot);
        }
    }
    return NULL;
}

static void build_snapshot(
    const SimTarget targets[],
    int target_count,
    double sim_time_s,
    uint64_t timestamp_ms,
    WorldSnapshot *snap
) {
    memset(snap, 0, sizeof(*snap));
    snap->timestamp_ms = timestamp_ms;
    snap->sim_time_s = sim_time_s;

    int packed = 0;
    for (int i = 0; i < target_count && packed < MAX_TARGETS; i++) {
        if (!targets[i].active) continue;
        WorldTargetState *dst = &snap->targets[packed++];
        dst->target_id = targets[i].target_id;
        dst->x = targets[i].x;
        dst->y = targets[i].y;
        dst->z = targets[i].z;
        dst->vx = targets[i].vx;
        dst->vy = targets[i].vy;
        dst->vz = targets[i].vz;
        dst->pd = targets[i].pd;
        dst->sigma_r = targets[i].sigma_r;
        dst->sigma_deg = targets[i].sigma_deg;
        dst->sigma_v = targets[i].sigma_v;
    }
    snap->target_count = packed;
}

static void broadcast_snapshot(const WorldSnapshot *snap) {
    int active_slots[MAX_WORLD_CLIENTS];
    int active_fds[MAX_WORLD_CLIENTS];
    int n_active = 0;

    pthread_mutex_lock(&clients_mutex);
    for (int i = 0; i < MAX_WORLD_CLIENTS; i++) {
        if (clients[i].active) {
            active_slots[n_active] = i;
            active_fds[n_active] = clients[i].fd;
            n_active++;
        }
    }
    pthread_mutex_unlock(&clients_mutex);

    for (int i = 0; i < n_active; i++) {
        int slot = active_slots[i];
        int fd = active_fds[i];

        char probe;
        ssize_t r = recv(fd, &probe, 1, MSG_PEEK | MSG_DONTWAIT);
        int peer_closed = (r == 0) || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR);

        if (peer_closed || send_all(fd, snap, sizeof(*snap)) <= 0) {
            char ip[INET_ADDRSTRLEN] = {0};
            uint16_t port = 0;
            pthread_mutex_lock(&clients_mutex);
            if (clients[slot].active && clients[slot].fd == fd) {
                snprintf(ip, sizeof(ip), "%s", clients[slot].ip);
                port = clients[slot].port;
                clients[slot].active = 0;
                close(fd);
            }
            pthread_mutex_unlock(&clients_mutex);
            printf("[WORLD] Rozłączono stację radarową %s:%u (slot %d)\n", ip, port, slot);
        }
    }
}

static void close_all_clients(void) {
    pthread_mutex_lock(&clients_mutex);
    for (int i = 0; i < MAX_WORLD_CLIENTS; i++) {
        if (clients[i].active) {
            close(clients[i].fd);
            clients[i].active = 0;
        }
    }
    pthread_mutex_unlock(&clients_mutex);
}

static void add_ns(struct timespec *ts, long delta_ns) {
    ts->tv_nsec += delta_ns;
    while (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IOLBF, 0);

    if (argc < 2) {
        printf("Użycie: %s <plik_json> [port]\n", argv[0]);
        printf("Przykład: %s scenarios/radar_data.json\n", argv[0]);
        return 1;
    }

    const char *json_path = argv[1];
    int port = WORLD_SIM_PORT;
    if (argc >= 3) {
        port = atoi(argv[2]);
        if (port <= 0 || port > 65535) {
            fprintf(stderr, "Nieprawidłowy numer portu: %s\n", argv[2]);
            return 1;
        }
    }

    signal(SIGPIPE, SIG_IGN);
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    SimTarget targets[MAX_TARGETS];
    int target_count = load_scenario(json_path, targets, MAX_TARGETS);
    if (target_count <= 0) {
        fprintf(stderr, "Brak poprawnych celów w pliku %s\n", json_path);
        return 1;
    }

    listen_fd = create_tcp_listener(port, MAX_WORLD_CLIENTS);
    if (listen_fd < 0) {
        return 1;
    }

    pthread_t accept_tid;
    if (pthread_create(&accept_tid, NULL, accept_clients_thread, &listen_fd) != 0) {
        perror("pthread_create");
        close(listen_fd);
        return 1;
    }
    pthread_detach(accept_tid);

    printf("[WORLD] Symulator obiektów uruchomiony na porcie %d (%d celów z %s, %.0f Hz)\n",
           port, target_count, json_path, UPDATE_HZ);

    const double dt = 1.0 / UPDATE_HZ;
    const long step_ns = (long)(dt * 1e9);
    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    double sim_time_s = 0.0;
    uint64_t last_ts = 0;

    while (running) {
        uint64_t ts = current_time_ms();
        if (ts <= last_ts) {
            ts = last_ts + 1;
        }
        last_ts = ts;

        WorldSnapshot snap;
        build_snapshot(targets, target_count, sim_time_s, ts, &snap);
        broadcast_snapshot(&snap);

        for (int i = 0; i < target_count; i++) {
            if (!targets[i].active) continue;
            step_target_kinematics(&targets[i], sim_time_s, dt);
        }
        sim_time_s += dt;

        add_ns(&next_tick, step_ns);
        while (running) {
            int rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL);
            if (rc == 0) break;
            if (rc != EINTR) break;
        }
    }

    printf("\n[WORLD] Zatrzymywanie symulatora obiektów...\n");
    if (listen_fd >= 0) {
        close(listen_fd);
    }
    close_all_clients();
    return 0;
}

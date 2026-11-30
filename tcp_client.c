#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define GUI_UDP_PORT 12346

// Stan jednostki głównej (serwera)
Position3D server_pos = {0.0, 0.0, 15.0};

// Rejestr aktywnych radarów
typedef struct {
    int active;
    RadarRegister info;
    char ip[INET_ADDRSTRLEN];
} RadarNode;

RadarNode radar_registry[MAX_RADARS];
pthread_mutex_t registry_mutex = PTHREAD_MUTEX_INITIALIZER;

// Gniazdo UDP do strumieniowania danych do wizualizacji w Pythonie
int gui_sockfd = -1;
struct sockaddr_in gui_addr;

void init_gui_socket(void) {
    gui_sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (gui_sockfd < 0) {
        perror("socket UDP GUI");
        return;
    }
    memset(&gui_addr, 0, sizeof(gui_addr));
    gui_addr.sin_family = AF_INET;
    gui_addr.sin_port = htons(GUI_UDP_PORT);
    inet_aton("127.0.0.1", &gui_addr.sin_addr);
}

void send_to_gui(const char *json_msg) {
    if (gui_sockfd >= 0) {
        sendto(gui_sockfd, json_msg, strlen(json_msg), 0,
               (struct sockaddr *)&gui_addr, sizeof(gui_addr));
    }
}

int recv_all(int sockfd, void *buf, size_t len) {
    size_t total = 0;
    char *p = (char *)buf;
    while (total < len) {
        ssize_t n = recv(sockfd, p + total, len - total, 0);
        if (n <= 0) return n;
        total += n;
    }
    return 1;
}

typedef struct {
    int clientfd;
    struct sockaddr_in addr;
} ClientArgs;

void *handle_client(void *arg) {
    ClientArgs *cargs = (ClientArgs *)arg;
    int clientfd = cargs->clientfd;
    char client_ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &cargs->addr.sin_addr, client_ip, sizeof(client_ip));
    free(cargs);

    printf("[SERWER] Nowe połączenie z %s\n", client_ip);

    Packet pkt;
    int registered_slot = -1;

    while (recv_all(clientfd, &pkt, sizeof(Packet)) > 0) {
        if (pkt.type == MSG_REGISTER) {
            pthread_mutex_lock(&registry_mutex);
            for (int i = 0; i < MAX_RADARS; i++) {
                if (!radar_registry[i].active) {
                    radar_registry[i].active = 1;
                    radar_registry[i].info = pkt.payload.reg;
                    strcpy(radar_registry[i].ip, client_ip);
                    registered_slot = i;
                    break;
                }
            }
            pthread_mutex_unlock(&registry_mutex);

            printf("[REJESTRACJA] Radar ID=%d (%s) | Pozycja: (%.1f, %.1f, %.1f) | IP: %s\n",
                   pkt.payload.reg.radar_id, pkt.payload.reg.desc,
                   pkt.payload.reg.pos.x, pkt.payload.reg.pos.y, pkt.payload.reg.pos.z,
                   client_ip);

            // Powiadomienie GUI o nowej pozycji radaru
            char msg[256];
            snprintf(msg, sizeof(msg),
                     "{\"event\":\"radar\",\"radar_id\":%d,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"active\":1}",
                     pkt.payload.reg.radar_id,
                     pkt.payload.reg.pos.x, pkt.payload.reg.pos.y, pkt.payload.reg.pos.z);
            send_to_gui(msg);

            const char *ack = "OK: Radar zarejestrowany";
            send(clientfd, ack, strlen(ack) + 1, 0);

        } else if (pkt.type == MSG_RADAR_DATA) {
            RadarData *d = &pkt.payload.data;

            // Pobranie pozycji radaru z rejestru
            Position3D r_pos = {0.0, 0.0, 0.0};
            int found = 0;
            pthread_mutex_lock(&registry_mutex);
            if (registered_slot != -1 && radar_registry[registered_slot].active) {
                r_pos = radar_registry[registered_slot].info.pos;
                found = 1;
            }
            pthread_mutex_unlock(&registry_mutex);

            if (!found) continue;

            // Konwersja ze współrzędnych sferycznych radaru na globalne ENU
            double az_rad = d->azimuth_deg * (M_PI / 180.0);
            double el_rad = d->elevation_deg * (M_PI / 180.0);
            double horiz = d->range_m * cos(el_rad);

            double target_x = r_pos.x + horiz * sin(az_rad);
            double target_y = r_pos.y + horiz * cos(az_rad);
            double target_z = r_pos.z + d->range_m * sin(el_rad);

            // Pozycja i dystans celu WZGLĘDEM JEDNOSTKI GŁÓWNEJ (server_pos)
            double rel_x = target_x - server_pos.x;
            double rel_y = target_y - server_pos.y;
            double rel_z = target_z - server_pos.z;
            double dist_to_hq = sqrt(rel_x * rel_x + rel_y * rel_y + rel_z * rel_z);

            printf("[DANE 10Hz] Radar %d -> Cel #%d | ENU:(%.0f, %.0f, %.0f) | Dyst. do HQ: %.1fm | V: %.1fm/s\n",
                   d->radar_id, d->target_id, target_x, target_y, target_z, dist_to_hq, d->velocity_mps);

            // Wysłanie przeliczonego punktu do GUI w Pythonie
            char msg[384];
            snprintf(msg, sizeof(msg),
                     "{\"event\":\"detection\",\"radar_id\":%d,\"target_id\":%d,"
                     "\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"dist_hq\":%.2f,\"vr\":%.2f,\"ts\":%lu}",
                     d->radar_id, d->target_id,
                     target_x, target_y, target_z, dist_to_hq, d->velocity_mps, d->timestamp_ms);
            send_to_gui(msg);
        }
    }

    printf("[SERWER] Rozłączono klienta %s\n", client_ip);
    if (registered_slot != -1) {
        int r_id = radar_registry[registered_slot].info.radar_id;
        pthread_mutex_lock(&registry_mutex);
        radar_registry[registered_slot].active = 0;
        pthread_mutex_unlock(&registry_mutex);

        char msg[128];
        snprintf(msg, sizeof(msg), "{\"event\":\"radar\",\"radar_id\":%d,\"active\":0}", r_id);
        send_to_gui(msg);
    }

    close(clientfd);
    return NULL;
}

int main(void) {
    int sockfd, opt = 1;
    struct sockaddr_in addr;

    init_gui_socket();

    sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd < 0) { perror("socket"); return 1; }

    setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(SERVER_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sockfd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind"); close(sockfd); return 1;
    }

    if (listen(sockfd, MAX_RADARS) < 0) {
        perror("listen"); close(sockfd); return 1;
    }

    printf("[SERWER] Jednostka główna uruchomiona na porcie %d. Pozycja HQ: (%.1f, %.1f, %.1f)\n",
           SERVER_PORT, server_pos.x, server_pos.y, server_pos.z);

    while (1) {
        ClientArgs *cargs = malloc(sizeof(ClientArgs));
        socklen_t addr_len = sizeof(cargs->addr);
        cargs->clientfd = accept(sockfd, (struct sockaddr *)&cargs->addr, &addr_len);
        if (cargs->clientfd < 0) {
            perror("accept");
            free(cargs);
            continue;
        }

        pthread_t tid;
        if (pthread_create(&tid, NULL, handle_client, cargs) != 0) {
            perror("pthread_create");
            close(cargs->clientfd);
            free(cargs);
        } else {
            pthread_detach(tid);
        }
    }

    close(sockfd);
    return 0;
}
#include <arpa/inet.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "net_utils.h"
#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define GUI_UDP_PORT 12346

// Stan jednostki głównej (serwera)
Position3D server_pos = {0.0, 0.0, 15.0};

typedef struct {
    int active;
    RadarRegister info;
    char ip[INET_ADDRSTRLEN];
} RadarNode;

RadarNode radar_registry[MAX_RADARS];
pthread_mutex_t registry_mutex = PTHREAD_MUTEX_INITIALIZER;

int gui_sockfd = -1;
struct sockaddr_in gui_addr;

void init_gui_socket(int udp_port) {
    gui_sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (gui_sockfd < 0) {
        perror("socket UDP GUI");
        return;
    }
    memset(&gui_addr, 0, sizeof(gui_addr));
    gui_addr.sin_family = AF_INET;
    gui_addr.sin_port = htons((uint16_t)udp_port);
    inet_aton("127.0.0.1", &gui_addr.sin_addr);
}

void send_to_gui(const char *json_msg) {
    if (gui_sockfd >= 0) {
        sendto(gui_sockfd, json_msg, strlen(json_msg), 0,
               (struct sockaddr *)&gui_addr, sizeof(gui_addr));
    }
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

            if (registered_slot == -1) {
                fprintf(stderr, "[SERWER] Limit radarów (%d) osiągnięty, odrzucono połączenie z %s\n",
                        MAX_RADARS, client_ip);
                close(clientfd);
                return NULL;
            }

            printf("[REJESTRACJA] Radar ID=%d (%s) | Pozycja: (%.1f, %.1f, %.1f) | IP: %s\n",
                   pkt.payload.reg.radar_id, pkt.payload.reg.desc,
                   pkt.payload.reg.pos.x, pkt.payload.reg.pos.y, pkt.payload.reg.pos.z,
                   client_ip);

            char msg[256];
            snprintf(msg, sizeof(msg),
                     "{\"event\":\"radar\",\"radar_id\":%d,\"x\":%.2f,\"y\":%.2f,\"z\":%.2f,\"active\":1}",
                     pkt.payload.reg.radar_id,
                     pkt.payload.reg.pos.x, pkt.payload.reg.pos.y, pkt.payload.reg.pos.z);
            send_to_gui(msg);

            const char *ack = "OK: Radar zarejestrowany";
            send_all(clientfd, ack, strlen(ack) + 1);

        } else if (pkt.type == MSG_RADAR_DATA) {
            RadarData *d = &pkt.payload.data;

            Position3D r_pos = {0.0, 0.0, 0.0};
            int found = 0;
            pthread_mutex_lock(&registry_mutex);
            if (registered_slot != -1 && radar_registry[registered_slot].active) {
                r_pos = radar_registry[registered_slot].info.pos;
                found = 1;
            }
            pthread_mutex_unlock(&registry_mutex);

            if (!found) continue;

            // Przeliczenie ze współrzędnych sferycznych radaru na globalne ENU
            double az_rad = d->azimuth_deg * (M_PI / 180.0);
            double el_rad = d->elevation_deg * (M_PI / 180.0);
            double horiz = d->range_m * cos(el_rad);

            double target_x = r_pos.x + horiz * sin(az_rad);
            double target_y = r_pos.y + horiz * cos(az_rad);
            double target_z = r_pos.z + d->range_m * sin(el_rad);

            // Dystans celu względem Jednostki Głównej (HQ)
            double rel_x = target_x - server_pos.x;
            double rel_y = target_y - server_pos.y;
            double rel_z = target_z - server_pos.z;
            double dist_to_hq = sqrt(rel_x * rel_x + rel_y * rel_y + rel_z * rel_z);

            printf("[DANE 10Hz] Radar %d -> Cel #%d | ENU:(%.0f, %.0f, %.0f) | Dyst. do HQ: %.1fm | V: %.1fm/s\n",
                   d->radar_id, d->target_id, target_x, target_y, target_z, dist_to_hq, d->velocity_mps);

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
        pthread_mutex_lock(&registry_mutex);
        int r_id = radar_registry[registered_slot].info.radar_id;
        radar_registry[registered_slot].active = 0;
        pthread_mutex_unlock(&registry_mutex);

        char msg[128];
        snprintf(msg, sizeof(msg), "{\"event\":\"radar\",\"radar_id\":%d,\"active\":0}", r_id);
        send_to_gui(msg);
    }

    close(clientfd);
    return NULL;
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);

    int tcp_port = SERVER_PORT;
    int udp_port = GUI_UDP_PORT;
    if (argc >= 2) {
        tcp_port = atoi(argv[1]);
        if (tcp_port <= 0 || tcp_port > 65535) {
            fprintf(stderr, "Nieprawidłowy port TCP: %s\n", argv[1]);
            return 1;
        }
    }
    if (argc >= 3) {
        udp_port = atoi(argv[2]);
        if (udp_port <= 0 || udp_port > 65535) {
            fprintf(stderr, "Nieprawidłowy port UDP: %s\n", argv[2]);
            return 1;
        }
    }

    init_gui_socket(udp_port);

    int sockfd = create_tcp_listener(tcp_port, MAX_RADARS);
    if (sockfd < 0) return 1;

    printf("[SERWER] Jednostka główna uruchomiona na porcie %d (UDP GUI: %d). Pozycja HQ: (%.1f, %.1f, %.1f)\n",
           tcp_port, udp_port, server_pos.x, server_pos.y, server_pos.z);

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
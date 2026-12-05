#include "tcp.h"
#include "network_config.h"
#include "udp.h"
#include "spi/spi.h"

#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <sys/socket.h>

#include "commands_reader.h"
#include "commands/commands.h"

TaskHandle_t xTCPTransmitterHandle = NULL;
TaskHandle_t xTCPRecieverHandle = NULL;
TaskHandle_t xTCPConnectionManagerHandle = NULL;
TaskHandle_t xUDPTransmitterHandle = NULL;

QueueHandle_t tcp_transmit_queue;
// extern QueueHandle_t uart_request_queue; ///< Holds data sent from a remote client.

EventGroupHandle_t tcp_event_group;

/** Set while a host is connected; see tcp.h. */
volatile bool tcp_host_connected = false;

struct sockaddr_storage client_address;  // Large enough to store both IPv4 and IPv6

/// Global udp socket, so we don't create a new one each time tcp connection is lost.
extern int udp_sock_fd;

static int recv_exact(int sock, void* dst, size_t len) {
    uint8_t* p = (uint8_t*)dst;
    size_t got = 0;
    while (got < len) {
        int r = recv(sock, p + got, len - got, 0);
        if (r <= 0) return r;  // 0 = closed, <0 = error
        got += (size_t)r;
    }
    return (int)got;
}

void tcp_receiver(void* pvParameters) {
    const int socket = (int)(intptr_t)pvParameters;
    static const char TAG[] = "TCP RECEIVER";

    // Must match MAX_PAYLOAD in api/python/src/fripuck2/framing.py.
    // A FileTransfer costs content + ~132 B of FlatBuffer, so this caps a script
    // around 15 KB. The buffer is static: it lives in .bss, not on the task stack.
    enum { MAX_PAYLOAD = 16384 };
    alignas(8) static uint8_t buf[MAX_PAYLOAD];

    for (;;) {
        uint32_t size;
        int r = recv_exact(socket, (uint8_t*)&size, sizeof(size));
        if (r <= 0) { /* notify manager, as before */
            xTaskNotify(xTCPConnectionManagerHandle, (uint32_t)r << 16, eSetValueWithOverwrite);
            vTaskDelay(portMAX_DELAY);
        }

        if (size == 0 || size > MAX_PAYLOAD) {
            // The framing is lost at this point: there is no way to find the next
            // length field reliably. Drop the connection so the host reconnects with
            // a clean stream, instead of decoding garbage forever.
            ESP_LOGE(TAG, "Invalid payload size: %lu (max %d), resetting the link", (unsigned long)size, MAX_PAYLOAD);
            xTaskNotify(xTCPConnectionManagerHandle, 0xFF << 16, eSetValueWithOverwrite);
            vTaskDelay(portMAX_DELAY);
        }

        r = recv_exact(socket, buf, size);  // payload at buf[0], 8-aligned
        if (r <= 0) {
            xTaskNotify(xTCPConnectionManagerHandle, (uint32_t)r << 16, eSetValueWithOverwrite);
            vTaskDelay(portMAX_DELAY);
        }

        command_receive(buf, size);
    }
}

void tcp_transmitter(void* pvParameters) {
    const int socket = (int)pvParameters;
    static request_queue_item item;
    static const char TAG[] = "TCP TRANSMITTER";

    while (1) {
        if (xQueueReceive(tcp_transmit_queue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        // Framing: [uint32 length][payload], the same convention as the host -> robot
        // direction. Sending the bare flatbuffer made the host read the buffer's
        // root offset as a length and everything after it shifted by 4 bytes.
        // Static like `item`: the task stack is only 2 KB.
        static uint8_t frame[4 + sizeof(item.buffer)];
        frame[0] = (uint8_t)(item.size & 0xFF);
        frame[1] = (uint8_t)((item.size >> 8) & 0xFF);
        frame[2] = (uint8_t)((item.size >> 16) & 0xFF);
        frame[3] = (uint8_t)((item.size >> 24) & 0xFF);
        memcpy(frame + 4, item.buffer, item.size);

        size_t bytes_to_send = 4 + item.size;
        int bytes_sent = send(socket, frame, bytes_to_send, 0);

        if (bytes_sent <= 0) {
            // Error. Send notification and wait to be deleted.
            ESP_LOGE(TAG, "Error: %d", bytes_sent);
            xTaskNotify(xTCPConnectionManagerHandle, (uint32_t)bytes_sent << 16, eSetValueWithOverwrite);
            vTaskDelay(portMAX_DELAY);
        } else if ((size_t)bytes_sent < bytes_to_send) {
            ESP_LOGW("TCP TRANSMITTER", "Partial send: sent %d of %zu bytes. Remaining data dropped.", bytes_sent,
                     bytes_to_send);
        } else {
            ESP_LOGI("TCP TRANSMITTER", "Dequeued and sent %d bytes.", bytes_sent);
        }

        ESP_LOGI("TCP TRANSMITTER", "Transmitting %zu bytes from uart over TCP: %.20s...", bytes_sent, item.buffer);
    }
}

int tcp_init_(void) {
    tcp_transmit_queue = xQueueCreate(5, sizeof(request_queue_item));

    return ESP_OK;
}

// Cette fonction bloque jusqu'à ce qu'un client se connecte
esp_err_t wait_for_tcp_client(struct sockaddr_in* out_client_addr, int* out_socket) {
    static const char* TAG = "WAIT TCP CLIENT";

    struct sockaddr_in server_addr = {
        .sin_addr.s_addr = htonl(INADDR_ANY), .sin_family = AF_INET, .sin_port = htons(config_TCP_PORT)};

    int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    if (bind(listen_sock, (struct sockaddr*)&server_addr, sizeof(server_addr)) != 0) {
        ESP_LOGE(TAG, "Unable to bind listen_sock: %s:%s", __FILE__, __LINE__);
        close(listen_sock);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Bound listening slocket.");

    if (listen(listen_sock, 5) != 0) {
        ESP_LOGE(TAG, "Unable to listen to listen_socl: %s:%s", __FILE__, __LINE__);
        close(listen_sock);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Listning to listen_sock.");

    socklen_t addr_len = sizeof(struct sockaddr_in);
    int sock = accept(listen_sock, (struct sockaddr*)out_client_addr, &addr_len);  // Bloque ici
    ESP_LOGI("TCP CLIENT ACCEPT", "Incoming client connection accepted.");

    // On n'a plus besoin du socket d'écoute une fois le client accepté
    close(listen_sock);

    if (sock < 0) return ESP_FAIL;

    int optval = 1;  // Enable keep-alive
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &optval, sizeof(optval));

    optval = 3;  // Wait 3 seconds of idle time before sending keep-alive probes
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &optval, sizeof(optval));

    optval = 2;  // Send a probe every 2 seconds
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &optval, sizeof(optval));

    optval = 3;  // Disconnect after 3 failed probes
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &optval, sizeof(optval));

    *out_socket = sock;
    return ESP_OK;
}

void tcp_connection_manager(void* pvParameters) {
    static struct sockaddr_in client_addr = {0};
    static int client_socket_fd = 0;
    static const char TAG[] = "TCP MANAGER";

    xTCPConnectionManagerHandle = xTaskGetCurrentTaskHandle();

retry:
    ESP_LOGI(TAG, "Waiting for a client to connect.");
    // A new connection starts from a clean buffer pool: anything stranded in the
    // queues by the previous one must not stay lost (5 buffers and the pipeline
    // never recovers).
    spi_reset_pool();
    if (wait_for_tcp_client(&client_addr, &client_socket_fd) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize TCP client. Retrying in 1s...");
        vTaskDelay(pdMS_TO_TICKS(1000));
        goto retry;
    }

    xTaskCreate(tcp_transmitter, "tcp_transmitter", 1024 * 2, (void*)client_socket_fd, 2, &xTCPTransmitterHandle);
    // more stack because lots of decoding
    xTaskCreate(tcp_receiver, "tcp_receiver", 1024 * 6, (void*)client_socket_fd, 2, &xTCPRecieverHandle);
    xTaskCreate(udp_transmitter, "udp_transmitter", 1024 * 4, (void*)&client_addr, 2,
                &xUDPTransmitterHandle);  // also close the UDP connection if we lose connection.

    tcp_host_connected = true;
    ESP_LOGI(TAG, "Client connected, started TCP services.");

    uint32_t error_value = 0;
    for (;;) {
        if (xTaskNotifyWait(0, ULONG_MAX, &error_value, portMAX_DELAY) == pdTRUE) {
            ESP_LOGE(TAG, "Client disconnected or error occured. Retrying.");
            // Set before the tasks are deleted: a producer that reads it after
            // this point stops queueing, instead of filling a queue nobody drains.
            tcp_host_connected = false;

            vTaskDelete(xTCPTransmitterHandle);
            vTaskDelete(xTCPRecieverHandle);
            vTaskDelete(xUDPTransmitterHandle);

            // Stop telemetry and release the buffers still queued. The full pool
            // reset happens at the top of the next attempt (spi_reset_pool()), so a
            // buffer held here by a task that has just been deleted is recovered.
            udp_shutdown();
            close(client_socket_fd);

            goto retry;
        }
    }
}

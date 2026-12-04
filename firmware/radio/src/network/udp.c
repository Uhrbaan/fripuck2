#include "network_config.h"

#include "esp_log.h"
#include "esp_timer.h"
#include <errno.h>
#include <netdb.h>
#include <string.h>
#include <sys/socket.h>
#include "spi/spi.h"

#include <spi_conf.h>

#include "udp.h"

int udp_sock_fd = -1;

static const char* TAG = "UDP TASK";

extern QueueHandle_t spi_free_queue;
extern QueueHandle_t spi_to_udp_queue;
bool udp_active = false;

/**
 * Minimum spacing between two datagrams, in microseconds.
 *
 * Telemetry is a measurement stream: when the host cannot keep up, sending older
 * samples late is useless, so above this rate the oldest queued packet is dropped
 * in favour of the newest one. 2000 us = at most 500 packets/s, far above what the
 * sensors produce (50 Hz per sensor, and one packet per telemetry period).
 */
#define UDP_MIN_SPACING_US 2000

/**
 * How long to wait after a send error before trying again, in milliseconds.
 *
 * A send can fail transiently when the link is saturated (ENOBUFS, host
 * unreachable). Retrying immediately would burn the CPU in the same failing
 * state, so back off; the socket is kept, since a single failure does not mean it
 * is unusable.
 */
#define UDP_ERROR_BACKOFF_MS 10

void udp_init_(void) {}

/** @brief Creates and configures the transmission socket. Returns -1 on failure. */
static int udp_open_socket(struct sockaddr_in* target_addr) {
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        ESP_LOGE(TAG, "Failed to create socket: %s (%d)", strerror(errno), errno);
        return -1;
    }

    // Disallow packet fragmentation: a datagram bigger than the path MTU would be
    // split, and losing any fragment destroys the whole sample. Losing it whole is
    // cheaper (the next one is already on its way).
    int val = 0;
    if (setsockopt(fd, IPPROTO_IP, IP_FRAG, &val, sizeof(val)) < 0) {
        ESP_LOGW(TAG, "Failed to set IP_DONTFRAG: %s (%d)", strerror(errno), errno);
    }

    // Do not accumulate a large send backlog: the queue in front of this task is
    // the only buffer we want, so the stack never holds stale telemetry either.
    int sndbuf = 8 * 1024;
    setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    ESP_LOGI(TAG, "Service started towards %s:%d", inet_ntoa(target_addr->sin_addr), config_UDP_PORT);
    return fd;
}

/** @brief Returns a packet buffer to the pool (best effort: the pool can only be full on shutdown). */
static void udp_release(struct spi_receive_packet_size_wraper* packet) {
    if (packet != NULL) xQueueSend(spi_free_queue, &packet, 0);
}

/**
 * @brief Sends the telemetry over UDP for as long as the link exists.
 *
 * Design rules, all of them about surviving an overloaded host:
 *
 * - **Never exit on a send error.** A failed ``sendto`` (ENOBUFS, EHOSTUNREACH,
 *   ...) is transient when the link is saturated. The old code logged it and
 *   ``break``ed out of the loop, which closed the socket and stopped telemetry for
 *   good, while the sensor task kept running (and printing) and filled a queue
 *   nobody drained: the robot looked alive but sent no data until a reboot.
 * - **Never leak a buffer.** Every packet taken from the queue goes back to the
 *   free pool on every path, otherwise the 5-buffer SPI pool runs dry and the
 *   whole sensor pipeline freezes.
 * - **Newest data wins under overload.** If the queue holds more than one packet,
 *   the oldest ones are dropped (and recycled) before sending: late telemetry is
 *   worthless, the host would rather receive the latest sample.
 * - **Drain on shutdown.** When the connection is lost, the queued packets are
 *   recycled so a reconnection starts with a clean pool.
 */
void udp_transmitter(void* pvParameters) {
    ESP_LOGI(TAG, "Starting the SPI -> UDP service.");
    struct spi_receive_packet_size_wraper* packet = NULL;

    static struct sockaddr_in target_addr = {0};  // kept for a reopen after a socket error
    const struct sockaddr_in* client_addr = (const struct sockaddr_in*)pvParameters;
    target_addr.sin_addr.s_addr = client_addr->sin_addr.s_addr;
    target_addr.sin_family = AF_INET;
    target_addr.sin_port = htons(config_UDP_PORT);

    udp_sock_fd = udp_open_socket(&target_addr);
    if (udp_sock_fd < 0) {
        ESP_LOGE(TAG, "Telemetry disabled: no socket.");
        vTaskDelete(NULL);
        return;
    }
    udp_active = true;

    int64_t last_send_us = 0;
    unsigned dropped_since_log = 0;
    unsigned sent_since_log = 0;
    int64_t last_report_us = esp_timer_get_time();

    while (1) {
        if (xQueueReceive(spi_to_udp_queue, &packet, portMAX_DELAY) != pdTRUE) {
            continue;  // spurious wake-up, nothing to do
        }

        // udp_shutdown() ran while this packet was in flight: recycle it and stop.
        if (!udp_active || udp_sock_fd < 0) {
            udp_release(packet);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Under overload, keep only the newest packet: recycle everything older.
        struct spi_receive_packet_size_wraper* newer = NULL;
        while (xQueueReceive(spi_to_udp_queue, &newer, 0) == pdTRUE) {
            if (newer != packet) udp_release(packet);
            packet = newer;
            dropped_since_log++;
        }

        // Rate limit: telemetry is a measurement stream, so dropping the old
        // sample beats sending it late.
        int64_t now_us = esp_timer_get_time();
        int64_t wait_us = UDP_MIN_SPACING_US - (now_us - last_send_us);
        if (last_send_us != 0 && wait_us > 0) {
            udp_release(packet);
            dropped_since_log++;
            vTaskDelay(pdMS_TO_TICKS((wait_us + 999) / 1000));
            continue;
        }

        // The sensor task selects the payload part of the SPI frame.
        size_t size = (packet->udp_size > 0) ? packet->udp_size : packet->size;
        const uint8_t* buffer = &packet->buffer[(packet->udp_size > 0) ? packet->udp_offset : 0];

        bool failed = false;
        ssize_t bytes = sendto(udp_sock_fd, buffer, size, 0, (struct sockaddr*)&target_addr, sizeof(target_addr));
        if (bytes < 0) {
            failed = true;
            int err = errno;
            ESP_LOGW(TAG, "UDP send failed: %s (%d)%s", strerror(err), err,
                     (err == ENOBUFS || err == EAGAIN) ? ", link saturated, dropping telemetry" : "");

            // A closed socket cannot recover by itself: reopen it once. Any other
            // error is transient (the link may come back), so keep the socket.
            if (err == EBADF || err == ENOTSOCK) {
                close(udp_sock_fd);
                udp_sock_fd = udp_open_socket(&target_addr);
                if (udp_sock_fd < 0) {
                    udp_active = false;
                    udp_release(packet);
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }
            }
        } else {
            last_send_us = esp_timer_get_time();
            sent_since_log++;
        }

        // The buffer must go back to the pool whatever happened, or the SPI
        // pipeline starves after a handful of failures.
        udp_release(packet);

        if (failed) vTaskDelay(pdMS_TO_TICKS(UDP_ERROR_BACKOFF_MS));

        // Report once every ~5 s, and only when something happened: an overloaded
        // host (or a stalled one) must be visible, not silently tolerated.
        int64_t now = esp_timer_get_time();
        if (now - last_report_us >= 5000000) {
            if (sent_since_log > 0 || dropped_since_log > 0) {
                ESP_LOGI(TAG, "%u sent, %u dropped (host too slow)", sent_since_log, dropped_since_log);
            }
            sent_since_log = 0;
            dropped_since_log = 0;
            last_report_us = now;
        }
    }
}

/**
 * @brief Stops telemetry for the current connection and releases its buffers.
 *
 * Called by the connection manager when the TCP link goes down. The task keeps
 * running (it is deleted by the manager); this only makes the sensor task stop
 * queueing telemetry and gives every queued buffer back to the pool, so a
 * reconnection starts from a consistent state.
 */
void udp_shutdown(void) {
    udp_active = false;

    struct spi_receive_packet_size_wraper* packet = NULL;
    while (xQueueReceive(spi_to_udp_queue, &packet, 0) == pdTRUE) {
        udp_release(packet);
    }

    if (udp_sock_fd >= 0) {
        close(udp_sock_fd);
        udp_sock_fd = -1;
    }
}

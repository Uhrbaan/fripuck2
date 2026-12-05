#ifndef TCP_H
#define TCP_H

#include <esp_err.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/socket.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#define TCP_CLIENT_CONNECTED_BIT (1 << 0)

/** One packet waiting to be sent to the connected host over TCP. */
/** Largest payload the host accepts in one TCP frame (mirrors MAX_PAYLOAD). */
#define TCP_MAX_PAYLOAD 16384

typedef struct {
    size_t size;              /**< Payload length in bytes (without the header). */
    uint8_t buffer[512];      /**< Payload only. Fits a ConsoleLine (180 chars) and a Notification. */
} request_queue_item;

/** Queue of packets to send to the host; filled by any task, drained by the TCP transmitter. */
extern QueueHandle_t tcp_transmit_queue;

/**
 * True while a host is connected over TCP (from accept until the link drops).
 *
 * Producers that generate a stream of messages (the Lua console, notifications)
 * must check it before queueing: with no host the transmit queue fills up with
 * packets nobody reads, and every new message is dropped with a warning.
 */
extern volatile bool tcp_host_connected;

esp_err_t wait_for_tcp_client(struct sockaddr_in* out_client_addr, int* out_socket);
void tcp_connection_manager(void* pvParameters);
int tcp_init_(void);

#endif
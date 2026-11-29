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
typedef struct {
    size_t size;         /**< Payload length in bytes. */
    uint8_t buffer[512]; /**< Payload, prefixed with its size on the wire. */
} request_queue_item;

/** Queue of packets to send to the host; filled by any task, drained by the TCP transmitter. */
extern QueueHandle_t tcp_transmit_queue;

esp_err_t wait_for_tcp_client(struct sockaddr_in* out_client_addr, int* out_socket);
void tcp_connection_manager(void* pvParameters);
int tcp_init_(void);

#endif
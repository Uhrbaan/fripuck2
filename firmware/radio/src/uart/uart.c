#include "uart.h"
#include "cobs.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "opcodes.h"

const char* TAG = "UART";

static uart_port_t uart_port = -1;
static uart_callback_fn user_callback = NULL;
static QueueHandle_t uart_rx_queue_handle = NULL;
static QueueHandle_t uart_tx_queue_handle = NULL;

void uart_reciever(void* pvParameters);
void uart_transmitter(void* arguments);

const int uart_buffer_size = (1024 * 2);

// FIXME: don't require uart queue as param, use function to access it
esp_err_t uart_init(uart_callback_fn callback) {
    static uart_config_t uart_config = {
        .baud_rate = 115200,  // 2500000,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = UART_SCLK_DEFAULT,
    };

    QueueHandle_t uart_event_queue = NULL;
    uart_param_config(UART_NUM_1, &uart_config);
    uart_set_pin(UART_NUM_1, 17, 34, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, uart_buffer_size, uart_buffer_size, 10, &uart_event_queue, 0));

    if (uart_event_queue == NULL) return ESP_FAIL;

    user_callback = callback;

    // uart_rx_queue_handle is the *driver event* queue (filled by UART_NUM_1's ISR);
    // uart_tx_queue_handle carries our outgoing frames. Keep them separate: mixing
    // them up (uart_rx_queue_handle was overwritten) starved the receiver.
    uart_rx_queue_handle = uart_event_queue;
    uart_tx_queue_handle = xQueueCreate(UART_MAX_MSGS_NUM, sizeof(struct uart_packet));

    if (uart_tx_queue_handle == NULL) return ESP_FAIL;

    if (xTaskCreate(uart_reciever, "uart_rx_task", 4096, NULL, 5, NULL) != pdPASS) return ESP_FAIL;
    if (xTaskCreate(uart_transmitter, "uart_tx_task", 4096, NULL, 5, NULL) != pdPASS) return ESP_FAIL;

    ESP_LOGI(TAG, "Initialized UART transmission.");
    return ESP_OK;
}

void uart_send_raw(uint8_t* data, uint16_t length) {
    if (uart_port != -1) uart_write_bytes(uart_port, data, length);
}

int uart_send(uint8_t* data, uint16_t length) {
    static struct uart_packet packet = {0};
    packet.length = length;
    memcpy(packet.payload, data, length);

    return xQueueSend(uart_tx_queue_handle, (void*)&packet, pdMS_TO_TICKS(100));
}

void uart_reciever(void* pvParameters) {
    uart_event_t event;
    // Raw COBS stream from the ESP32: one encoded frame, terminated by 0x00.
    uint8_t raw_buffer[COBS_ENCODE_DST_BUF_LEN_MAX(OPCODES_BUF_MAX_SIZE)];

    for (;;) {
        // Wait for something to appear in the automagic uart queue.
        // This prevents wasting cpu cycles.
        if (xQueueReceive(uart_rx_queue_handle, (void*)&event, portMAX_DELAY)) {
            if (event.type == UART_DATA) {
                size_t buffered = 0;
                uart_get_buffered_data_len(UART_NUM_1, &buffered);
                if (buffered > sizeof(raw_buffer)) buffered = sizeof(raw_buffer);

                int length = uart_read_bytes(UART_NUM_1, raw_buffer, buffered, pdMS_TO_TICKS(100));
                if (length <= 0) continue;

                // Strip the trailing delimiter and hand the frame over to the callback
                // (command processing). Previously the un-decoded bytes were passed to the
                // command parser and then re-queued into our own RX queue, so every event
                // was processed once as "UART event", then once as "frame" and once more
                // every time the queue wrapped, and the receiver eventually starved.
                if (raw_buffer[length - 1] == 0x00) length--;
                if (length > 0 && user_callback) {
                    user_callback(raw_buffer, (uint16_t)length);
                }
            } else if (event.type == UART_BUFFER_FULL || event.type == UART_FIFO_OVF) {
                // Optional: Handle errors
                uart_flush(UART_NUM_1);
            }
        }
    }
}

void uart_transmitter(void* arguments) {
    struct uart_packet packet;
    uint8_t encoded_buffer[COBS_ENCODE_DST_BUF_LEN_MAX(OPCODES_BUF_MAX_SIZE) + 1];  // leave space for delimiter

    for (;;) {
        if (xQueueReceive(uart_tx_queue_handle, &packet, portMAX_DELAY) == pdTRUE) {
            // ESP_LOGI(TAG, "Sending a message of size %d", packet.length);
            cobs_encode_result result =
                cobs_encode(encoded_buffer, sizeof(encoded_buffer) - 1, packet.payload, packet.length);

            if (result.status == COBS_ENCODE_OK) {
                encoded_buffer[result.out_len] = 0x00;  // delimiter
                int bytes = uart_write_bytes(UART_NUM_1, encoded_buffer, result.out_len + 1);
                if (bytes < 0) ESP_LOGE(TAG, "UART failed to send data: %d", bytes);
            } else {
                ESP_LOGE(TAG, "COBS faied to encode.");
            }
        }
    }
}
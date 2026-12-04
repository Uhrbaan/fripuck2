#ifndef SPI_LIB_H
#define SPI_LIB_H

#include "esp_err.h"
#include "hal/spi_hal.h"
#include "freertos/FreeRTOS.h"
#include <inttypes.h>

#define SPI_PACKET_MAX_SIZE 4092
/** One received SPI frame: the raw [CRC32][length][payload] buffer plus its size. */
struct spi_receive_packet_size_wraper {
    __attribute__((aligned(8))) uint8_t buffer[SPI_PACKET_MAX_SIZE];
    size_t size;
    /** Offset of the payload inside `buffer`, 0 when the whole frame is forwarded. */
    size_t udp_offset;
    /** Payload length, 0 when the whole frame is forwarded. */
    size_t udp_size;
};

typedef void (*spi_callback_fn)(uint8_t* data, uint16_t length);

/**
 * Initializes the spi API with the controller chip.
 */
esp_err_t spi_init();

/**
 * @brief Gives every SPI buffer back to the pool for a new connection.
 *
 * The buffers circulate free -> sensor queue -> UDP queue -> free. If any of
 * these queues is left holding a pointer across a disconnection, that buffer is
 * lost for good and the pipeline freezes once the 5-buffer pool is empty.
 */
void spi_reset_pool(void);

#endif  // SPI_LIB_H
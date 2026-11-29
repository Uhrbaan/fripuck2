/**
 * @file telemetry_conf.h
 * @brief Tuning constants of the telemetry task.
 */

#ifndef TELEMETRY_CONF_H
#define TELEMETRY_CONF_H

/** Maximum time a packet may spend waiting for sensors to produce data, in ms. */
#define MAX_TELEMETRY_DELAY_MS (10)

/* Audio is a continuous stream: without a cap it would fill every packet and
 * starve the other sensors. At most this many bytes per packet go to audio
 * (8 frames x 84 B), everything else is reserved for the other sensors. */
/** Byte budget audio may consume in one telemetry packet. */
#define MAX_AUDIO_BYTES_PER_PACKET (8 * 84)

#endif

#define MAX_TELEMETRY_DELAY_MS (10)

/* Audio is a continuous stream: without a cap it would fill every packet and
 * starve the other sensors. At most this many bytes per packet go to audio
 * (8 frames x 84 B), everything else is reserved for the other sensors. */
#define MAX_AUDIO_BYTES_PER_PACKET (8 * 84)
#ifndef SRC_FS_STORAGE_H
#define SRC_FS_STORAGE_H

#include <esp_err.h>

/** Mount point of the LittleFS partition holding the user files. */
#define STORAGE_MOUNT_POINT "/lfs"

/**
 * @brief Mounts (and when needed formats) the LittleFS partition under /lfs.
 *
 * Called once during boot, before anything reads or writes a user file: the Lua VM
 * loads its boot script from there and the upload handler writes to it. Formatting
 * on a failed mount is intentional: it is what makes a fresh board bootable.
 *
 * @return `ESP_OK` when the filesystem is mounted, the esp_vfs_littlefs_register()
 *         error otherwise (missing partition, corrupted filesystem, ...).
 */
esp_err_t storage_init(void);

#endif

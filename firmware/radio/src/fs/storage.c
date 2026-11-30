#include "esp_littlefs.h"
#include "esp_log.h"

#include "storage.h"

static const char* TAG = "STORAGE";

esp_err_t storage_init(void) {
    const esp_vfs_littlefs_conf_t conf = {
        .base_path = STORAGE_MOUNT_POINT,
        .partition_label = "storage",    // Must match the partition name in partitions.csv
        .format_if_mount_failed = true,  // Required for the very first boot
        .dont_mount = false,
    };

    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        if (err == ESP_FAIL) {
            ESP_LOGE(TAG, "Failed to mount or format the filesystem");
        } else if (err == ESP_ERR_NOT_FOUND) {
            ESP_LOGE(TAG, "Failed to find the LittleFS partition");
        } else {
            ESP_LOGE(TAG, "Failed to initialise LittleFS (%s)", esp_err_to_name(err));
        }
        return err;
    }

    size_t total = 0;
    size_t used = 0;
    if (esp_littlefs_info(conf.partition_label, &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS mounted on %s (%u/%u bytes used)", STORAGE_MOUNT_POINT, (unsigned)used,
                 (unsigned)total);
    } else {
        ESP_LOGI(TAG, "LittleFS mounted on %s", STORAGE_MOUNT_POINT);
    }

    return ESP_OK;
}

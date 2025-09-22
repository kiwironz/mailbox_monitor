#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include "lorawan_credentials.h"

LOG_MODULE_DECLARE(mailbox_monitor, LOG_LEVEL_INF);

#define CREDS_MAGIC   0x4C4F5241 /* "LORA" */
#define CREDS_VERSION 1

struct lorawan_creds {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint8_t dev_eui[DEV_EUI_SIZE];
    uint8_t join_eui[JOIN_EUI_SIZE];
    uint8_t app_key[APP_KEY_SIZE];
    uint32_t crc32;
} __packed;

uint8_t dev_eui[DEV_EUI_SIZE];
uint8_t join_eui[JOIN_EUI_SIZE];
uint8_t app_key[APP_KEY_SIZE];

int load_lorawan_creds(void)
{
    const struct flash_area *fa;
    struct lorawan_creds creds;
    int rc;

    rc = flash_area_open(FIXED_PARTITION_ID(lorawan_creds_partition), &fa);
    if (rc) {
        LOG_ERR("Failed to open flash area: %d", rc);
        return rc;
    }

    rc = flash_area_read(fa, 0, &creds, sizeof(creds));
    flash_area_close(fa);
    if (rc) {
        LOG_ERR("Failed to read credentials: %d", rc);
        return rc;
    }

    if (creds.magic != CREDS_MAGIC || creds.version != CREDS_VERSION) {
        LOG_ERR("Invalid credentials header");
        return -EINVAL;
    }

    uint32_t orig_crc = creds.crc32;
    ((struct lorawan_creds *)&creds)->crc32 = 0;  // zero for calculation
    uint32_t calc_crc = crc32_ieee((uint8_t *)&creds, sizeof(creds));
    if (calc_crc != orig_crc) {
        LOG_ERR("Credentials CRC mismatch");
        return -EIO;
    }

    memcpy(dev_eui, creds.dev_eui, DEV_EUI_SIZE);
    memcpy(join_eui, creds.join_eui, JOIN_EUI_SIZE);
    memcpy(app_key, creds.app_key, APP_KEY_SIZE);

    LOG_INF("LoRaWAN credentials loaded successfully");
    return 0;
}

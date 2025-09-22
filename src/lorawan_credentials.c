#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>
#include "lorawan_credentials.h"

LOG_MODULE_DECLARE(mailbox_monitor, LOG_LEVEL_INF);

#define CREDS_MAGIC   0x41524F4C /* "LORA" as read in flash (4C 4F 52 41) */
#define CREDS_VERSION 1
#define PARTITION_SIZE 0x100  // 256 bytes, matching provisioning script

struct lorawan_creds {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint8_t dev_eui[DEV_EUI_SIZE];
    uint8_t join_eui[JOIN_EUI_SIZE];
    uint8_t app_key[APP_KEY_SIZE];
} __packed;  // 40 bytes

uint8_t dev_eui[DEV_EUI_SIZE];
uint8_t join_eui[JOIN_EUI_SIZE];
uint8_t app_key[APP_KEY_SIZE];

int load_lorawan_creds(void)
{
    const struct flash_area *fa;
    uint8_t flash_buffer[PARTITION_SIZE];  // Full partition buffer
    struct lorawan_creds creds;
    uint32_t stored_crc;
    int rc;

    rc = flash_area_open(FIXED_PARTITION_ID(lorawan_creds_partition), &fa);
    if (rc) {
        LOG_ERR("Failed to open flash area: %d", rc);
        return rc;
    }

    // Read FULL partition (256 bytes)
    rc = flash_area_read(fa, 0, flash_buffer, PARTITION_SIZE);
    flash_area_close(fa);
    if (rc) {
        LOG_ERR("Failed to read full flash partition: %d", rc);
        return rc;
    }

    // Log first 44 bytes for debugging
    // LOG_HEXDUMP_INF(flash_buffer, sizeof(creds) + 4, "Flash buffer (first 44 bytes):");

    // Log padding bytes (40 to 251) for debugging
    // LOG_HEXDUMP_INF(&flash_buffer[40], PARTITION_SIZE - 40 - 4, "Flash buffer (padding, bytes 40-251):");

    // Extract struct from first 40 bytes
    memcpy(&creds, flash_buffer, sizeof(creds));

    // Extract stored CRC from end (bytes 252-255)
    memcpy(&stored_crc, &flash_buffer[PARTITION_SIZE - 4], sizeof(stored_crc));

    // Log for debugging
    // LOG_INF("Read magic: 0x%08X, version: %u, stored CRC: 0x%08X", creds.magic, creds.version, stored_crc);

    if (creds.magic != CREDS_MAGIC || creds.version != CREDS_VERSION) {
        LOG_ERR("Invalid credentials header (magic=0x%08X, version=%u)", creds.magic, creds.version);
        return -EINVAL;
    }

    // Compute CRC over first 252 bytes (no zeroing)
    uint32_t calc_crc = crc32_ieee(flash_buffer, PARTITION_SIZE - 4);

    // LOG_INF("Calculated CRC: 0x%08X", calc_crc);

    if (calc_crc != stored_crc) {
        LOG_ERR("Credentials CRC mismatch (calc=0x%08X, stored=0x%08X)", calc_crc, stored_crc);
        return -EIO;
    }

    // Valid: Copy credentials
    memcpy(dev_eui, creds.dev_eui, DEV_EUI_SIZE);
    memcpy(join_eui, creds.join_eui, JOIN_EUI_SIZE);
    memcpy(app_key, creds.app_key, APP_KEY_SIZE);

    LOG_INF("LoRaWAN credentials loaded successfully (DevEUI: %02X%02X..., JoinEUI: %02X%02X..., AppKey: %02X%02X...)",
            dev_eui[0], dev_eui[1], join_eui[0], join_eui[1], app_key[0], app_key[1]);
    return 0;
}
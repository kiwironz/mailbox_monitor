#ifndef LORAWAN_CREDENTIALS_H
#define LORAWAN_CREDENTIALS_H

#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

#define DEV_EUI_SIZE 8
#define JOIN_EUI_SIZE 8
#define APP_KEY_SIZE 16

/* Extern globals populated at runtime */
extern uint8_t dev_eui[DEV_EUI_SIZE];
extern uint8_t join_eui[JOIN_EUI_SIZE];
extern uint8_t app_key[APP_KEY_SIZE];

/* API to load from flash */
int load_lorawan_creds(void);

#endif /* LORAWAN_CREDENTIALS_H */


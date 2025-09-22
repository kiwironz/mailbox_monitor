/*
 * LoRaWAN Mailbox Monitor Application
 * Sends LoRaWAN message when door opens
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/eeprom.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/lorawan/lorawan.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <math.h>
#include "lorawan_credentials.h"
#include <stm32_ll_rtc.h>
#include <stm32_ll_pwr.h>


LOG_MODULE_REGISTER(mailbox_monitor, LOG_LEVEL_INF);

// LED Control: 1 = diagnostics enabled, 0 = power optimized (no LED)
#define ENABLE_LED_DIAGNOSTICS 1   // Set to 0 for power testing
#define ENABLE_LED_POWER_TEST 1    // Set to 1 to disable LED during power profiling

#if ENABLE_LED_DIAGNOSTICS && !ENABLE_LED_POWER_TEST
#define ENABLE_LED 1
#else
#define ENABLE_LED 0
#endif

#define SLEEP_TIME_MS   1000
#define DEBOUNCE_TIME_MS 500
#define MAX_JOIN_ATTEMPTS 5

/* Device specifications */
#if ENABLE_LED
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct device *lora_dev;

/* OpAmp enable GPIO - simple direct approach */
#define OPAMP_GPIO_PORT DEVICE_DT_GET(DT_NODELABEL(gpioc))
#define OPAMP_ENABLE_PIN 1

/* ADC for battery measurement */
#define ADC_NODE   DT_NODELABEL(adc1)
static const struct device *adc_dev = DEVICE_DT_GET(ADC_NODE);

/* State management */
static struct gpio_callback button_cb_data;
static bool door_opened_flag = false;
static bool alarm_pending = false;
static int64_t door_event_time = 0;
static bool lorawan_joined = false;
static uint16_t dev_nonce = 0;
static int join_attempts = 0;

static void store_dev_nonce (uint16_t nonce) {
	// Enable write access to backup domain
    LL_PWR_EnableBkUpAccess();
	uint32_t value_to_store = (0xA5C3 << 16) | nonce;
    LL_RTC_BAK_SetRegister(RTC, 0, value_to_store);
	// Disable write access to backup domain (security)
    LL_PWR_DisableBkUpAccess();
}

static uint16_t get_persistent_dev_nonce(void)
{
    
    // Read current nonce from RTC backup register 0
    uint32_t stored_nonce = LL_RTC_BAK_GetRegister(RTC, 0);
    uint16_t signature = (uint16_t)((stored_nonce >> 16) & 0xFFFF);
    uint16_t dev_nonce = (uint16_t)(stored_nonce & 0xFFFF);
    
    printk("DEBUG: Raw backup register = 0x%08x\r\n", stored_nonce);
    printk("DEBUG: Signature = 0x%04x, dev_nonce = %u\r\n", signature, dev_nonce);
    
    // Check if backup register contains valid data
    if (signature != 0xA5C3) {
        dev_nonce = 0;
        LOG_INF("Initializing dev_nonce to 0 (signature mismatch: 0x%04x)", signature);
    } else {
        LOG_INF("Found valid dev_nonce: %u", dev_nonce);
    }
       
    // Store value with signature
    store_dev_nonce(dev_nonce);
    
    return dev_nonce;
}

#if ENABLE_LED
/* LED control functions */
static void led_on(void)
{
    gpio_pin_set_dt(&led, 1);
}

static void led_off(void)
{
    gpio_pin_set_dt(&led, 0);
}

static void led_toggle(void)
{
    gpio_pin_toggle_dt(&led);
}

static void led_flash(int count, int on_ms, int off_ms)
{
    for (int i = 0; i < count; i++) {
        led_on();
        k_msleep(on_ms);
        led_off();
        k_msleep(off_ms);
    }
}
#else
/* LED disabled - provide empty inline functions */
static inline void led_on(void) {}
static inline void led_off(void) {}
static inline void led_toggle(void) {}
static inline void led_flash(int count, int on_ms, int off_ms) { (void)count; (void)on_ms; (void)off_ms; }
#endif

/* Battery measurement functions */
uint16_t getADCLevel(const struct adc_sequence *seq) {
    int ret;
    ret = adc_read(adc_dev, seq);
    if (ret < 0) {
        LOG_ERR("adc read failed: %d", ret);
        return 0;
    }
    uint8_t *buf = (uint8_t*)seq->buffer;
    
    // Check which channel we're reading based on the sequence
    if (seq->channels == BIT(17)) {
        // VREF internal channel - data at offset 8,9
        return ((uint16_t)(buf[9] << 8 | buf[8]));
    } else {
        // Regular channels (like battery channel 13) - data at offset 0,1
        return ((uint16_t)(buf[1] << 8 | buf[0]));
    }
}

uint16_t getADCValue(const struct device *dev, const struct adc_sequence *seq, uint8_t samplesize) {
    int ret;
    uint8_t i, j = 0;
    uint16_t measured[samplesize];
    float measuredLevel = 0;
    uint16_t upper, lower;

    ret = adc_read(dev, seq);
    if (ret < 0) {
        LOG_ERR("getADC - adc read failed: %d", ret);
        return 0;
    }

    for (i = 0; i < samplesize; i++) {
        measured[i] = getADCLevel(seq);
        measuredLevel += (float)measured[i];
    }

    // Remove outliers
    measuredLevel = measuredLevel / i;  // average
    upper = measuredLevel + (measuredLevel / 10); // 10 percent
    lower = measuredLevel - (measuredLevel / 10); // 10 percent
    measuredLevel = 0;
    for (i = 0; i < samplesize; i++) {
        if ((measured[i] < upper) && (measured[i] > lower)) {
            measuredLevel += measured[i];
            j++;
        }
    }
    if (j > 0) { // avoid divide by zero
        measuredLevel = measuredLevel / j; // average
    } else {
        measuredLevel = 0;
    }

    return (uint16_t)measuredLevel;
}

uint8_t GetBatteryVolts(void) {
    #define SAMPLEBUFSIZE 16
    #define ADC_GAIN ADC_GAIN_1
    #define ADC_REFERENCE ADC_REF_INTERNAL
    #define ADC_ACQUISITION_TIME ADC_ACQ_TIME_DEFAULT
    #define BAT_VOLTS_ADC_CHAN 13
    #define ADC_CHANNEL_VREFINTERNAL 17
    #define ADC_DIFFERENTIAL 0
    #define ADC_RESOLUTION 12

    static struct adc_channel_cfg m_1st_channel_cfg = {
        .gain = ADC_GAIN,
        .reference = ADC_REFERENCE,
        .acquisition_time = ADC_ACQUISITION_TIME,
        .channel_id = ADC_CHANNEL_VREFINTERNAL,
        .differential = ADC_DIFFERENTIAL
    };

    uint8_t m_sample_buffer[SAMPLEBUFSIZE];
    struct adc_sequence sequence = {
        .channels = BIT(ADC_CHANNEL_VREFINTERNAL),
        .buffer = m_sample_buffer,
        .buffer_size = SAMPLEBUFSIZE,
        .resolution = ADC_RESOLUTION,
    };

    uint8_t batteryLevel = 0;
    uint16_t measured[SAMPLEBUFSIZE];
    float measuredLevel = 0;
    uint16_t upper, lower;
    int ret;

	// Read VREF with detailed debugging
	ret = adc_channel_setup(adc_dev, &m_1st_channel_cfg);
	if (ret < 0) {
		LOG_ERR("adc channel setup failed: %d", ret);
		return 0;
	}

	ret = adc_read(adc_dev, &sequence);
	if (ret < 0) {
		LOG_ERR("adc read failed: %d", ret);
		return 0;
	}

	uint16_t vref_reading = getADCLevel(&sequence);
	printk("getADCLevel returned: %u\r\n", vref_reading);

	uint16_t *ptr = (uint16_t*)((uint32_t)0x1FF80078U);
	uint16_t value = *ptr;
	uint32_t supplyLevelmV = 0;
	if (vref_reading > 0) {
		supplyLevelmV = ((uint32_t)(3000 * value)) / vref_reading;
	}

	printk("VREF cal = %u, reading = %u, supply = %u mV\r\n", value, vref_reading, supplyLevelmV);

    // Change channel to battery measurement channel
    sequence.channels = BIT(BAT_VOLTS_ADC_CHAN);
    m_1st_channel_cfg.channel_id = BAT_VOLTS_ADC_CHAN;

    ret = adc_channel_setup(adc_dev, &m_1st_channel_cfg);
    if (ret < 0) {
        LOG_ERR("adc channel setup failed: %d", ret);
        return 0;
    }

    ret = adc_read(adc_dev, &sequence);
    if (ret < 0) {
        LOG_ERR("adc read failed: %d", ret);
        return 0;
    }

    // Sample battery channel with outlier removal (original logic)
    uint8_t i, j = 0;
    for (i = 0; i < SAMPLEBUFSIZE; i++) {
        measured[i] = getADCLevel(&sequence);
        measuredLevel += measured[i];
    }

    // Remove outliers
    measuredLevel = measuredLevel / i;  // average
    upper = measuredLevel + (measuredLevel / 10); // 10 percent
    lower = measuredLevel - (measuredLevel / 10); // 10 percent
    measuredLevel = 0;
    for (i = 0; i < SAMPLEBUFSIZE; i++) {
        if ((measured[i] < upper) && (measured[i] > lower)) {
            measuredLevel += measured[i];
            j++;
        }
    }
    if (j > 0) { // avoid divide by zero
        measuredLevel = measuredLevel / j; // average
    } else {
        measuredLevel = 0;
    }

 
	// Simplified direct calculation
	float mv_per_count = (float)supplyLevelmV / (float)vref_reading;
	float battery_voltage_mv = measuredLevel * mv_per_count;
	batteryLevel = (uint8_t)roundf(battery_voltage_mv / 89.0f);  // Convert to tenths of volts - not 100.0f to compensate for voltage drop

    printk("Battery ADC = %.0f, Battery tenths Volts = %u\r\n", (double)measuredLevel, batteryLevel);

    if (batteryLevel > 55) {
        batteryLevel = 55;
    } else if (batteryLevel < 25) {
        batteryLevel = 25;
    }

    return batteryLevel;
}

/* LoRaWAN downlink callback */
static void dl_callback(uint8_t port, bool data_pending, int16_t rssi, 
                       int8_t snr, uint8_t len, const uint8_t *data)
{
    LOG_INF("Downlink: Port %d, RSSI %d, SNR %d", port, rssi, snr);
    if (data) {
        LOG_HEXDUMP_INF(data, len, "Payload:");
    }
}

/* LoRaWAN datarate change callback */
static void lorawan_datarate_changed(enum lorawan_datarate dr)
{
    uint8_t unused, max_size;
    lorawan_get_payload_sizes(&unused, &max_size);
    LOG_INF("Datarate: DR_%d, Max Payload: %d", dr, max_size);
}

/* Reed switch interrupt handler - minimal processing */
void reed_switch_interrupt(const struct device *dev, struct gpio_callback *cb,
                          uint32_t pins)
{
    if (!door_opened_flag) {  // Only if not already processing
        door_opened_flag = true;
        door_event_time = k_uptime_get();
        LOG_INF("Door interrupt detected");
    }
}

/* Send door alarm */
void send_door_alarm(void)
{
    if (!lorawan_joined) {
        LOG_INF("LoRaWAN not joined - setting alarm pending");
        alarm_pending = true;
        return;
    }

    LOG_INF("*** SENDING MAILBOX DOOR ALARM ***");

    // Enable opamp power (PC1 high) - direct GPIO control
    gpio_pin_set(OPAMP_GPIO_PORT, OPAMP_ENABLE_PIN, 1);
    k_sleep(K_MSEC(5));  // Short delay for opamp to stabilize

    // Get battery voltage
    uint8_t battery_volts = GetBatteryVolts();

    // Disable opamp power (PC1 low)
    gpio_pin_set(OPAMP_GPIO_PORT, OPAMP_ENABLE_PIN, 0);

    uint8_t data[1] = {battery_volts};  // Door opened event + battery
    
    int ret = lorawan_send(2, data, sizeof(data), LORAWAN_MSG_UNCONFIRMED);
    
    if (ret < 0) {
        LOG_ERR("LoRaWAN send failed: %d", ret);
        return;
    }
    
    LOG_INF("Door alarm sent successfully! Battery: %u", battery_volts);
    alarm_pending = false;  // Clear pending alarm
    
    // Flash LED to indicate successful transmission
    led_flash(3, 100, 100);
}

/* Try to join network for pending alarm */
bool try_join_for_alarm(void)
{
    if (lorawan_joined) {
        return true;
    }
    
    if (join_attempts >= MAX_JOIN_ATTEMPTS) {
        LOG_ERR("Max join attempts reached - giving up on alarm");
        alarm_pending = false;  // Clear alarm, can't send
        join_attempts = 0;  // Reset for next time
        return false;
    }
    
    join_attempts++;
    LOG_INF("Attempting join for alarm (attempt %d/%d)", join_attempts, MAX_JOIN_ATTEMPTS);
    
    struct lorawan_join_config join_cfg = {
        .mode = LORAWAN_ACT_OTAA,
        .dev_eui = dev_eui,
        .otaa.join_eui = join_eui,
        .otaa.app_key = app_key,
        .otaa.nwk_key = app_key,
        .otaa.dev_nonce = dev_nonce++
    };
    
    int ret = lorawan_join(&join_cfg);
    if (ret == 0) {
        LOG_INF("Join successful for alarm!");
        lorawan_joined = true;
        join_attempts = 0;  // Reset counter
        return true;
    } else {
        LOG_WRN("Join attempt %d failed: %d", join_attempts, ret);
        return false;
    }
}

/* Initialize LoRaWAN */
static int init_lorawan(void)
{
    int ret;
    struct lorawan_join_config join_cfg;
    struct lorawan_downlink_cb downlink_cb = {
        .port = LW_RECV_PORT_ANY,
        .cb = dl_callback
    };

    lora_dev = DEVICE_DT_GET(DT_ALIAS(lora0));
    if (!device_is_ready(lora_dev)) {
        LOG_ERR("LoRa device not ready");
        return -1;
    }

    ret = lorawan_start();
    if (ret < 0) {
        LOG_ERR("lorawan_start failed: %d", ret);
        return ret;
    }

    lorawan_register_downlink_callback(&downlink_cb);
    lorawan_register_dr_changed_callback(lorawan_datarate_changed);

    /* Initial join attempt with improved nonce */
    do {
        dev_nonce++;
		store_dev_nonce(dev_nonce);
        join_cfg.mode = LORAWAN_ACT_OTAA;
        join_cfg.dev_eui = dev_eui;
        join_cfg.otaa.join_eui = join_eui;
        join_cfg.otaa.app_key = app_key;
        join_cfg.otaa.nwk_key = app_key;
        join_cfg.otaa.dev_nonce = dev_nonce;

        LOG_INF("Joining network over OTAA (dev_nonce: %d)", dev_nonce);
        ret = lorawan_join(&join_cfg);
        if (ret < 0) {
            LOG_ERR("lorawan_join failed: %d", ret);
            k_sleep(K_MSEC(5000));
        } else {
            LOG_INF("Network Joined!");
            lorawan_joined = true;
        }
    } while (ret != 0);

    return 0;
}

/* Initialize GPIO */
static int init_gpio(void)
{
    int ret;

#if ENABLE_LED
    /* Configure LED */
    if (!gpio_is_ready_dt(&led)) {
        LOG_ERR("LED not ready");
        return -1;
    }

    ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        LOG_ERR("LED config failed: %d", ret);
        return ret;
    }
#endif

    /* Configure opamp enable GPIO (PC1) - direct approach */
    if (!device_is_ready(OPAMP_GPIO_PORT)) {
        LOG_ERR("OpAmp GPIO port not ready");
        return -1;
    }

    ret = gpio_pin_configure(OPAMP_GPIO_PORT, OPAMP_ENABLE_PIN, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        LOG_ERR("OpAmp enable config failed: %d", ret);
        return ret;
    }

    /* Configure reed switch */
    if (!gpio_is_ready_dt(&button)) {
        LOG_ERR("Reed switch not ready");
        return -1;
    }

    ret = gpio_pin_configure_dt(&button, GPIO_INPUT);
    if (ret != 0) {
        LOG_ERR("Reed switch config failed: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);
    if (ret != 0) {
        LOG_ERR("Reed switch interrupt config failed: %d", ret);
        return ret;
    }

    gpio_init_callback(&button_cb_data, reed_switch_interrupt, BIT(button.pin));
    gpio_add_callback(button.port, &button_cb_data);

    LOG_INF("GPIO configured successfully");
    return 0;
}

int main(void)
{
    int ret;

    LOG_INF("=== LoRaWAN Mailbox Monitor Starting ===");
    LOG_INF("LED diagnostics: %s", ENABLE_LED ? "ENABLED" : "DISABLED");

	if (load_lorawan_creds() != 0) {
		LOG_ERR("Failed to load LoRaWAN credentials!");
		return -1;
	}


    /* Initialize device nonce with persistent storage */
	dev_nonce = get_persistent_dev_nonce();

    /* Initialize GPIO */
    ret = init_gpio();
    if (ret < 0) {
        LOG_ERR("GPIO initialization failed");
        return ret;
    }

    /* Check initial door state */
    int initial_state = gpio_pin_get_dt(&button);
    LOG_INF("Initial door state: %s", initial_state ? "OPEN" : "CLOSED");

    /* Initialize LoRaWAN */
    ret = init_lorawan();
    if (ret < 0) {
        LOG_ERR("LoRaWAN initialization failed");
        return ret;
    }

    LOG_INF("Mailbox monitor ready - waiting for door events");

    /* Main loop */
    while (1) {
        /* Handle door events */
        if (door_opened_flag) {
            int64_t elapsed = k_uptime_get() - door_event_time;
            
            if (elapsed >= DEBOUNCE_TIME_MS) {
                // Check if door is still open
                int door_still_open = gpio_pin_get_dt(&button);
                
                if (door_still_open) {
                    LOG_INF("Door confirmed open after debounce");
                    send_door_alarm();  // This will set alarm_pending if not joined
                } else {
                    LOG_INF("Door closed during debounce - false alarm");
                }
                
                // Reset flag regardless
                door_opened_flag = false;
            }
        }
        
        /* Handle pending alarm */
        if (alarm_pending) {
            if (try_join_for_alarm()) {
                // Joined successfully, try to send alarm
                send_door_alarm();
            } else {
                // Join failed, will retry on next loop iteration
                LOG_INF("Join failed, will retry for pending alarm");
                k_msleep(5000);  // Wait 5 seconds before retry
            }
        }
        
        /* Check if ready for deep sleep */
        if (!alarm_pending && !door_opened_flag && join_attempts >= MAX_JOIN_ATTEMPTS) {
            LOG_INF("No pending alarms - ready for deep sleep");
            join_attempts = 0;  // Reset for next alarm
            // TODO: Enter deep sleep here when implemented
        }

		/* Heartbeat LED blink - only when diagnostics enabled */
		#if ENABLE_LED
				if (lorawan_joined && !alarm_pending) {
					led_on();
					k_msleep(100);
					led_off();
					k_msleep(900);
				} else if (alarm_pending) {
					// Fast blink when alarm pending
					led_toggle();
					k_msleep(250);
				} else {
					// Slow blink when not joined
					led_toggle();
					k_msleep(1000);
				}
		#else
				/* No LED - just sleep */
				k_msleep(1000);
		#endif
    }

    return 0;
}
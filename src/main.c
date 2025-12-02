/*
 * Copyright (c) 2020 Manivannan Sadhasivam <mani@kernel.org>
 * Copyright (c) 2025 CATIE
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#include <zephyr/storage/flash_map.h>
#include <zephyr/fs/nvs.h>

#include <zephyr/lorawan/lorawan.h>

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(hello_lora);
#define LOG_LEVEL CONFIG_LOG_MAX_LEVEL

/* Flash storage configuration */
static struct nvs_fs fs;
#define NVS_PARTITION        storage_partition
#define NVS_PARTITION_DEVICE FIXED_PARTITION_DEVICE(NVS_PARTITION)
#define NVS_PARTITION_OFFSET FIXED_PARTITION_OFFSET(NVS_PARTITION)

/* Flash storage ID definition */
#define NONCE_ID 1

/* Customize based on network configuration */
#define LORAWAN_DEV_EUI  {0xFE, 0xFF, 0xFF, 0xFF, 0xFD, 0xFF, 0x00, 0x00}
#define LORAWAN_JOIN_EUI {0xFE, 0xFF, 0xFF, 0xFF, 0xFD, 0xFF, 0xC0, 0xDE}
#define LORAWAN_APP_KEY                                                                            \
	{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,                                           \
	 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

#define DELAY       K_MSEC(60000) /* LoRaWAN uplink send delay */
#define UPLINK_PORT 2             /* LoRaWAN uplink port */

char data[51]; /* Buffer for LoRaWAN payload */

/* Board IOs */
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Sensor */
static const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(bme280));

/* Downlink callback */
static void dl_callback(uint8_t port, uint8_t flags, int16_t rssi, int8_t snr, uint8_t len,
			const uint8_t *hex_data)
{
	LOG_INF("Port %d, Pending %d, RSSI %ddB, SNR %ddBm, Time %d", port,
		flags & LORAWAN_DATA_PENDING, rssi, snr, !!(flags & LORAWAN_TIME_UPDATED));
	if (hex_data) {
		LOG_HEXDUMP_INF(hex_data, len, "Payload: ");
	}
}

static void lorwan_datarate_changed(enum lorawan_datarate dr)
{
	uint8_t unused, max_size;

	lorawan_get_payload_sizes(&unused, &max_size);
	LOG_INF("New Datarate: DR_%d, Max Payload %d", dr, max_size);
}

int main(void)
{
	int ret;

	/*
	 * Initialize LED
	 */

	if (!gpio_is_ready_dt(&led)) {
		LOG_ERR("LED device not ready");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		LOG_ERR("Failed to configure LED pin: %d", ret);
		return ret;
	}

	/*
	 * Initialize button
	 */

	if (!gpio_is_ready_dt(&button)) {
		LOG_ERR("Button device not ready");
		return 0;
	}

	if (gpio_pin_configure_dt(&button, GPIO_INPUT)) {
		LOG_ERR("Failed to configure button pin");
		return 0;
	}

	/*
	 * Initialize BME280 sensor device
	 */

	if (dev == NULL) {
		LOG_ERR("Device not found");
		return -ENODEV;
	}

	if (!device_is_ready(dev)) {
		LOG_ERR("Device %s not ready", dev->name);
		return -EIO;
	}

	/*
	 * Initialize file system for NVS
	 */

	struct flash_pages_info info;

	fs.flash_device = NVS_PARTITION_DEVICE;
	if (!device_is_ready(fs.flash_device)) {
		LOG_ERR("Flash device %s is not ready", fs.flash_device->name);
		return 0;
	}
	fs.offset = NVS_PARTITION_OFFSET;
	ret = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);
	if (ret) {
		LOG_ERR("Unable to get page info, ret=%d", ret);
		return 0;
	}
	fs.sector_size = info.size;
	fs.sector_count = 3U;

	ret = nvs_mount(&fs);
	if (ret) {
		LOG_ERR("Flash Init failed, ret=%d", ret);
		return 0;
	}

	/*
	 * Initialize LoRaWAN stack
	 */

	const struct device *lora_dev;
	struct lorawan_join_config join_cfg;
	uint8_t dev_eui[] = LORAWAN_DEV_EUI;
	uint8_t join_eui[] = LORAWAN_JOIN_EUI;
	uint8_t app_key[] = LORAWAN_APP_KEY;
	struct lorawan_downlink_cb downlink_cb = {.port = LW_RECV_PORT_ANY, .cb = dl_callback};

	lora_dev = DEVICE_DT_GET(DT_ALIAS(lora0));
	if (!device_is_ready(lora_dev)) {
		LOG_ERR("%s: device not ready.", lora_dev->name);
		return 0;
	}

	ret = lorawan_set_region(LORAWAN_REGION_EU868);
	if (ret < 0) {
		LOG_ERR("lorawan_set_region failed: %d", ret);
		return 0;
	}

	ret = lorawan_start();
	if (ret < 0) {
		LOG_ERR("lorawan_start failed: %d", ret);
		return 0;
	}

	lorawan_register_downlink_callback(&downlink_cb);
	lorawan_register_dr_changed_callback(lorwan_datarate_changed);

	ret = lorawan_set_class(LORAWAN_CLASS_A);
	if (ret < 0) {
		LOG_ERR("lorawan_set_class failed: %d", ret);
		return 0;
	}

	/*
	 * Join the LoRaWAN network using OTAA
	 */

	join_cfg.mode = LORAWAN_ACT_OTAA;
	join_cfg.dev_eui = dev_eui;
	join_cfg.otaa.join_eui = join_eui;
	join_cfg.otaa.app_key = app_key;
	join_cfg.otaa.nwk_key = app_key;

	/* Get nonce from NVS */
	uint16_t last_nonce = 0xFFFF;
	ret = nvs_read(&fs, NONCE_ID, &last_nonce, sizeof(last_nonce));
	if (ret > 0) { /* item was found, show it */
		LOG_DBG("Last nonce: %d", last_nonce);
	}
	join_cfg.otaa.dev_nonce = last_nonce + 1; /* Increment nonce at each join attempt */
	ret = nvs_write(&fs, NONCE_ID, &join_cfg.otaa.dev_nonce, sizeof(join_cfg.otaa.dev_nonce));
	if (ret < 0) {
		LOG_ERR("Failed to store nonce: %d", ret);
		return 0;
	}

	LOG_INF("Joining network over OTAA");
	ret = lorawan_join(&join_cfg);
	if (ret < 0) {
		LOG_ERR("lorawan_join_network failed: %d", ret);
		return 0;
	}

	LOG_INF("Sending data...");
	struct sensor_value temperature_raw;
	struct sensor_value humidity_raw;
	struct sensor_value pressure_raw;
	while (1) {
		/*
		 * Get data from sensor
		 */

		ret = sensor_sample_fetch(dev);
		if (ret < 0) {
			LOG_WRN("Could not fetch sample (%d)", ret);
			continue;
		}

		ret = sensor_channel_get(dev, SENSOR_CHAN_AMBIENT_TEMP, &temperature_raw);
		if (ret < 0) {
			LOG_WRN("ERROR: Could not get temperature (%d)", ret);
			continue;
		}
		ret = sensor_channel_get(dev, SENSOR_CHAN_HUMIDITY, &humidity_raw);
		if (ret < 0) {
			LOG_WRN("ERROR: Could not get humidity (%d)", ret);
			continue;
		}
		ret = sensor_channel_get(dev, SENSOR_CHAN_PRESS, &pressure_raw);
		if (ret < 0) {
			LOG_WRN("ERROR: Could not get pressure (%d)", ret);
			continue;
		}

		/*
		 * Publish data
		 */

		double temperature = sensor_value_to_float(&temperature_raw);
		double humidity = sensor_value_to_float(&humidity_raw);
		double pressure = sensor_value_to_float(&pressure_raw) * 10;
		snprintf(data, sizeof(data), "t:%.1f, rh:%.1f,p:%.1f", temperature, humidity,
			 pressure);
		data[sizeof(data) - 1] = '\0';
		LOG_DBG("Payload: %s", data);
		ret = lorawan_send(UPLINK_PORT, data, strlen(data), LORAWAN_MSG_UNCONFIRMED);

		/*
		 * Note: The stack may return -EAGAIN if the provided data
		 * length exceeds the maximum possible one for the region and
		 * datarate.
		 */
		if (ret == -EAGAIN) {
			LOG_ERR("lorawan_send failed: %d. Continuing...", ret);
			continue;
		}

		if (ret < 0) {
			LOG_ERR("lorawan_send failed: %d", ret);
			return 0;
		}

		LOG_INF("Data sent!");

		k_sleep(DELAY);
	}
}

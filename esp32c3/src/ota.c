#include "ota.h"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"

#include "config.h"

static const char *TAG = "ota";

static esp_ota_handle_t handle;
static const esp_partition_t *target;
static uint32_t expected, written;
static int active;

esp_err_t ota_begin(uint32_t size)
{
	if (active)
		ota_abort();
	target = esp_ota_get_next_update_partition(NULL);
	if (!target || size > target->size)
		return ESP_ERR_INVALID_SIZE;
	esp_err_t err = esp_ota_begin(target, size, &handle);
	if (err != ESP_OK)
		return err;
	expected = size;
	written = 0;
	active = 1;
	ESP_LOGI(TAG, "begin %lu bytes into %s", (unsigned long)size, target->label);
	return ESP_OK;
}

esp_err_t ota_write(uint32_t offset, const uint8_t *data, size_t len)
{
	if (!active)
		return ESP_ERR_INVALID_STATE;
	/* A resent chunk we already have: acknowledge it again */
	if (offset + len <= written)
		return ESP_OK;
	if (offset != written)
		return ESP_ERR_INVALID_ARG;
	esp_err_t err = esp_ota_write(handle, data, len);
	if (err == ESP_OK)
		written += len;
	return err;
}

esp_err_t ota_end(void)
{
	if (!active)
		return ESP_ERR_INVALID_STATE;
	active = 0;
	if (written != expected) {
		esp_ota_abort(handle);
		return ESP_ERR_INVALID_SIZE;
	}
	esp_err_t err = esp_ota_end(handle);
	if (err != ESP_OK)
		return err;
	ESP_LOGI(TAG, "image ok, booting %s next", target->label);
	return esp_ota_set_boot_partition(target);
}

void ota_abort(void)
{
	if (active)
		esp_ota_abort(handle);
	active = 0;
}

static void confirm(void *arg)
{
	esp_ota_mark_app_valid_cancel_rollback();
	ESP_LOGI(TAG, "image confirmed");
}

void ota_confirm_later(void)
{
	esp_ota_img_states_t state;
	if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) != ESP_OK ||
		state != ESP_OTA_IMG_PENDING_VERIFY)
		return;
	const esp_timer_create_args_t args = {.callback = confirm, .name = "ota_ok"};
	esp_timer_handle_t t;
	esp_timer_create(&args, &t);
	esp_timer_start_once(t, OTA_CONFIRM_MS * 1000ULL);
}

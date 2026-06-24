#include "bsp_i2c.h"

static i2c_master_dev_handle_t motor_dev_handle = NULL;
static i2c_master_bus_handle_t bus_handle = NULL;

int bsp_i2c_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port    = I2C_MASTER_PORT, // I2C_NUM_0
        .sda_io_num  = I2C_SDA_GPIO, // GPIO_NUM_5
        .scl_io_num  = I2C_SCL_GPIO, // GPIO_NUM_4
        .clk_source  = I2C_CLK_SRC_DEFAULT, // 100 MHz
        .glitch_ignore_cnt = 7, // 7 cycles
        .flags.enable_internal_pullup = true, // enable internal pullup
    };

    if (i2c_new_master_bus(&bus_cfg, &bus_handle) != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed");
        return -1;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = 0x26,
        .scl_speed_hz    = I2C_MASTER_FREQ,
    };

    if (i2c_master_bus_add_device(bus_handle, &dev_cfg, &motor_dev_handle) != ESP_OK) {
        ESP_LOGE(TAG, "I2C device add failed");
        return -1;
    }

    ESP_LOGI(TAG, "I2C initialized: SCL=GPIO%d SDA=GPIO%d addr=0x26",
             I2C_SCL_GPIO, I2C_SDA_GPIO);
    return 0;
}

int bsp_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, const uint8_t *data)
{
    /* Build buffer: [reg_addr | data[0] ... data[len-1]] */
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) return -1;

    buf[0] = reg_addr;
    memcpy(buf + 1, data, len);

    esp_err_t ret = i2c_master_transmit(motor_dev_handle, buf, len + 1, pdMS_TO_TICKS(500));
    if (ret != ESP_OK) {
        /* Rate-limit: log each failing register at most once per second */
        static uint32_t last_log_ms[256] = {0};
        uint32_t now = esp_log_timestamp();
        if (now - last_log_ms[reg_addr] >= 1000) {
            ESP_LOGE(TAG, "I2C write err: reg=0x%02x ret=%d", reg_addr, ret);
            last_log_ms[reg_addr] = now;
        }
        return -1;
    }
    return 0;
}

int bsp_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t *buf)
{
    esp_err_t ret = i2c_master_transmit_receive(
        motor_dev_handle,
        &reg_addr, 1,
        buf, len,
        pdMS_TO_TICKS(100)
    );
    if (ret != ESP_OK) {
        /* Rate-limit: log each failing register at most once per second */
        static uint32_t last_log_ms[256] = {0};
        uint32_t now = esp_log_timestamp();
        if (now - last_log_ms[reg_addr] >= 1000) {
            ESP_LOGE(TAG, "I2C read err: reg=0x%02x ret=%d", reg_addr, ret);
            last_log_ms[reg_addr] = now;
        }
        return -1;
    }
    return 0;
}

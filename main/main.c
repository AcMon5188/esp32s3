#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_err.h"

// ==================== 配置区 ====================
#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_SDA_IO   GPIO_NUM_8
#define I2C_MASTER_SCL_IO   GPIO_NUM_9
#define I2C_MASTER_FREQ_HZ  100000
#define MPU6050_ADDR        0x68

#define CH_COUNT            6
static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};

#define UART_PORT           UART_NUM_0
#define UART_BAUD_RATE      115200
// =================================================

#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B

// 滤波系数 0.05~0.2 越小越稳
#define FILTER_ALPHA  0.1f
static float lpf_gx = 0, lpf_gy = 0, lpf_gz = 0;

static esp_err_t uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_PORT, &uart_config);
    return uart_driver_install(UART_PORT, 1024, 0, 0, NULL, 0);
}

static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

static esp_err_t mpu6050_write_byte(uint8_t reg, uint8_t data)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t mpu6050_read_bytes(uint8_t reg, uint8_t *data, size_t len)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU6050_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, len, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

static esp_err_t mpu6050_init(void)
{
    for (int i = 0; i < 5; i++) {
        esp_err_t ret = mpu6050_write_byte(MPU6050_REG_PWR_MGMT_1, 0x00);
        if (ret == ESP_OK) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return ESP_OK;
}

// 已自带低通滤波，陀螺仪静止不乱晃
void mpu6050_read_data(float *ax, float *ay, float *az, float *gx, float *gy, float *gz)
{
    uint8_t buf[14];
    mpu6050_read_bytes(MPU6050_REG_ACCEL_XOUT_H, buf, 14);

    int16_t acc_x = (buf[0] << 8) | buf[1];
    int16_t acc_y = (buf[2] << 8) | buf[3];
    int16_t acc_z = (buf[4] << 8) | buf[5];

    int16_t gyro_x = (buf[8] << 8) | buf[9];
    int16_t gyro_y = (buf[10] << 8) | buf[11];
    int16_t gyro_z = (buf[12] << 8) | buf[13];

    // 加速度直接输出
    *ax = acc_x / 16384.0f;
    *ay = acc_y / 16384.0f;
    *az = acc_z / 16384.0f;

    // 陀螺仪原始值
    float rx = gyro_x / 131.0f;
    float ry = gyro_y / 131.0f;
    float rz = gyro_z / 131.0f;

    // 低通滤波 平滑防抖
    lpf_gx = lpf_gx + FILTER_ALPHA * (rx - lpf_gx);
    lpf_gy = lpf_gy + FILTER_ALPHA * (ry - lpf_gy);
    lpf_gz = lpf_gz + FILTER_ALPHA * (rz - lpf_gz);

    *gx = lpf_gx;
    *gy = lpf_gy;
    *gz = lpf_gz;
}

void mpu6050_task(void *arg)
{
    uart_init();
    i2c_master_init();
    mpu6050_init();

    float data[CH_COUNT];
    float ax, ay, az, gx, gy, gz;

    while (1) {
        mpu6050_read_data(&ax, &ay, &az, &gx, &gy, &gz);

        data[0] = ax;
        data[1] = ay;
        data[2] = az;
        data[3] = gx;
        data[4] = gy;
        data[5] = gz;

        uart_write_bytes(UART_PORT, (const char*)data, sizeof(data));
        uart_write_bytes(UART_PORT, tail, sizeof(tail));

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    xTaskCreate(mpu6050_task, "mpu6050_task", 4096, NULL, 5, NULL);
}
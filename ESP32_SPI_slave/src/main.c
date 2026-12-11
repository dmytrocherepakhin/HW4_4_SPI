/*
 * ESP32-S3 (ESP-IDF): емулятор датчика температури, SPI slave.
 *
 * Обмін обслуговується перериваннями драйвера spi_slave: задача ставить
 * транзакцію в чергу й спить, доки переривання не повідомить про її кінець.
 *
 * Кадр завжди 4 байти:
 *   master -> [CMD, 0, 0, 0]
 *   наступний кадр: slave -> [CMD, DATA_H, DATA_L, CRC]
 *   CRC = CMD ^ DATA_H ^ DATA_L ^ 0xA5
 *
 * Піни (SPI2): MOSI = 11, MISO = 13, SCLK = 12, CS = 10
 */

#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_MOSI 11
#define PIN_MISO 13
#define PIN_SCLK 12
#define PIN_CS 10

#define SENSOR_HOST SPI2_HOST
#define FRAME_LEN 4

/* Команди (мають збігатися з кодом STM32) */
#define CMD_NOP 0x00
#define CMD_READ_TEMP 0x01
#define CMD_READ_ID 0x02
#define RSP_UNKNOWN 0xEE

#define SENSOR_ID 0x0032

static const char *TAG = "sensor";

/* Емуляція: температура плавно ходить між 20.00 і 30.00 °C */
static int16_t emulate_temperature(void)
{
    static int16_t temp = 2000; /* сотi долi °C */
    static int16_t step = 25;

    temp += step;
    if (temp >= 3000 || temp <= 2000)
    {
        step = -step;
    }
    return temp;
}

static void build_response(uint8_t *tx, uint8_t code, uint16_t value)
{
    tx[0] = code;
    tx[1] = (uint8_t)(value >> 8);
    tx[2] = (uint8_t)(value & 0xFF);
    tx[3] = (uint8_t)(tx[0] ^ tx[1] ^ tx[2] ^ 0xA5);
}

void app_main(void)
{
    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    spi_slave_interface_config_t slave = {
        .spics_io_num = PIN_CS,
        .mode = 0,
        .queue_size = 1,
    };

    /* Без DMA: зручно для коротких кадрів по 4 байти */
    ESP_ERROR_CHECK(spi_slave_initialize(SENSOR_HOST, &bus, &slave, SPI_DMA_DISABLED));

    /* Щоб не ловити завади, коли master ще не запущений */
    gpio_set_pull_mode(PIN_CS, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(PIN_SCLK, GPIO_PULLDOWN_ONLY);

    static uint8_t tx[FRAME_LEN];
    static uint8_t rx[FRAME_LEN];
    uint8_t last_cmd = CMD_NOP;

    ESP_LOGI(TAG, "SPI sensor emulator ready");

    while (1)
    {
        spi_slave_transaction_t t = {
            .length = FRAME_LEN * 8, /* у бітах */
            .tx_buffer = tx,
            .rx_buffer = rx,
        };
        memset(rx, 0, sizeof(rx));
        ESP_ERROR_CHECK(spi_slave_queue_trans(SENSOR_HOST, &t, portMAX_DELAY));

        /* лог пишемо вже після того, як slave готовий до наступного кадру */
        if (last_cmd != CMD_NOP)
        {
            ESP_LOGI(TAG, "command 0x%02X", last_cmd);
        }

        /* задача спить, доки переривання SPI не завершить транзакцію */
        spi_slave_transaction_t *done;
        ESP_ERROR_CHECK(spi_slave_get_trans_result(SENSOR_HOST, &done, portMAX_DELAY));

        last_cmd = CMD_NOP;
        uint8_t cmd = (done->trans_len ==  8) ? rx[0] : CMD_NOP;

        memset(tx, 0, sizeof(tx));
        switch (cmd)
        {
        case CMD_NOP: /* master щойно забрав відповідь */
            break;
        case CMD_READ_TEMP:
            build_response(tx, cmd, (uint16_t)emulate_temperature());
            last_cmd = cmd;
            break;
        case CMD_READ_ID:
            build_response(tx, cmd, SENSOR_ID);
            last_cmd = cmd;
            break;
        default:
            build_response(tx, RSP_UNKNOWN, 0);
            last_cmd = cmd;
            break;
        }
    }
}

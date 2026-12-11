/*
 * STM32F411 (Black Pill) + HAL
 * SPI master: раз на секунду запитує температуру в ESP32 (емулятор датчика,
 * SPI slave) і виводить її в UART.
 *
 * Як це працює:
 *   1. Раз на секунду SysTick ставить прапорець update_due.
 *   2. main() надсилає по SPI команду, чекає, поки slave підготує відповідь,
 *      і другим кадром забирає її.
 *   3. Обмін по SPI виконується в перериваннях (HAL_SPI_TransmitReceive_IT).
 *   4. Температура друкується в UART (115200 8N1).
 *      Команда get-log повторно виводить останнє значення.
 *
 * Протокол (кожен кадр 4 байти, CS низький на весь кадр):
 *   кадр 1: master -> [CMD, 0, 0, 0]
 *   кадр 2: master -> [NOP, 0, 0, 0]
 *           slave  -> [CMD, DATA_H, DATA_L, CRC]
 *   CRC = CMD ^ DATA_H ^ DATA_L ^ 0xA5
 *
 * Піни:
 *   USART2: PA2 = TX, PA3 = RX (AF7)
 *   SPI1:   PA4 = CS (звичайний вихід), PA5 = SCK, PA6 = MISO, PA7 = MOSI (AF5)
 */

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* ====================== налаштування ====================== */

/* Команди (мають збігатися з кодом ESP32) */
#define CMD_NOP 0x00       /* нічого не робити, лише забрати відповідь */
#define CMD_READ_TEMP 0x01 /* температура в сотих долях °C, int16 */
#define CMD_READ_ID 0x02   /* ідентифікатор датчика */

#define FRAME_LEN 4
#define SENSOR_ID 0x0032

#define CS_PORT GPIOA
#define CS_PIN GPIO_PIN_4

#define SPI_TIMEOUT_MS 50U  /* максимальний час передачі кадру */
#define SLAVE_PREPARE_MS 5U /* пауза, щоб slave встиг підготувати відповідь */
#define UPDATE_PERIOD_MS 1000U
#define CMD_BUF_LEN 48 /* максимальна довжина команди з UART */

/* ====================== глобальні змінні ====================== */

UART_HandleTypeDef huart2;
SPI_HandleTypeDef hspi1;

/* --- прийом по UART (заповнюється в перериванні) --- */
static uint8_t rx_byte;
static char cmd_buf[CMD_BUF_LEN];
static uint8_t cmd_len = 0;
static char cmd_ready[CMD_BUF_LEN];
static volatile bool cmd_pending = false;

/* --- передача по UART --- */
static uint8_t tx_buf[64];

/* --- стан поточної передачі SPI (змінюється в перериваннях) --- */
enum
{
    SPI_XFER_BUSY,
    SPI_XFER_OK,
    SPI_XFER_FAIL
};
static volatile uint8_t spi_state = SPI_XFER_OK;

static volatile bool update_due = false;

/* Останнє успішно прийняте значення (для get-log) */
static bool last_valid = false;
static int16_t last_temp_c100 = 0;

/* ====================== ініціалізація периферії ====================== */

static void GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* USART2: PA2 = TX, PA3 = RX */
    g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    /* SPI1: PA5 = SCK, PA6 = MISO, PA7 = MOSI */
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin = CS_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = 0;
    HAL_GPIO_Init(CS_PORT, &g);
    /* CS: спочатку виставляємо високий рівень (slave не вибраний) */
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
}

static void UART2_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);

    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

static void SPI1_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();

    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 1;

    HAL_SPI_Init(&hspi1);

    HAL_NVIC_SetPriority(SPI1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

/* ====================== обмін по SPI ====================== */

/* Передає й одночасно приймає один кадр у режимі переривань.
   Поки передача триває, процесор спить у __WFI(). */
static bool spi_frame(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    spi_state = SPI_XFER_BUSY; /* ДО запуску, бо переривання може спрацювати одразу */
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);

    if (HAL_SPI_TransmitReceive_IT(&hspi1, tx, rx, len) != HAL_OK)
    {
        HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
        return false;
    }

    uint32_t start = HAL_GetTick();

    while (spi_state == SPI_XFER_BUSY)
    {
        if ((HAL_GetTick() - start) > SPI_TIMEOUT_MS)
        {
            HAL_SPI_Abort(&hspi1);
            HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
            return false;
        }

        __WFI();
    }
    return (spi_state == SPI_XFER_OK);
}

/* Надсилає команду і забирає 16-бітну відповідь.
   Повертає false, якщо обмін не вдався або відповідь пошкоджена. */
static bool sensor_command(uint8_t cmd, uint16_t *value)
{
    uint8_t tx[FRAME_LEN] = {cmd, 0, 0, 0};
    uint8_t rx[FRAME_LEN] = {0};

    if (!spi_frame(tx, rx, 1)) // Передаємо лише перший байт масиву
    {
        return false;
    }
    HAL_Delay(SLAVE_PREPARE_MS);

    tx[0] = CMD_NOP;

    if (!spi_frame(tx, rx, FRAME_LEN))
    {
        return false;
    }
    HAL_Delay(SLAVE_PREPARE_MS);

    if (rx[0] != cmd || rx[3] != (uint8_t)(rx[0] ^ rx[1] ^ rx[2] ^ 0xA5))
    {
        return false;
    }

    *value = (uint16_t)((rx[1] << 8) | rx[2]);
    return true;
}

/* ====================== програма ====================== */

/* 2345 -> "23.45", -530 -> "-5.30" */
static void print_temp(int16_t c100)
{
    int32_t a = (c100 < 0) ? -(int32_t)c100 : c100;
    printf("T=%s%ld.%02ld C\r\n", (c100 < 0) ? "-" : "", (long)(a / 100), (long)(a % 100));
}

static void read_and_print(void)
{
    uint16_t raw;

    if (!sensor_command(CMD_READ_TEMP, &raw))
    {
        printf("SPI sensor error\r\n");
        return;
    }

    last_temp_c100 = (int16_t)raw;
    last_valid = true;
    print_temp(last_temp_c100);
}

static void handle_command(const char *cmd)
{
    if (strcmp(cmd, "get-log") == 0)
    {
        if (last_valid)
        {
            print_temp(last_temp_c100);
        }
        else
        {
            printf("No data yet\r\n");
        }
    }
    else
    {
        printf("Unknown command: %s\r\nUse: get-log\r\n", cmd);
    }
}

void Error_Handler(void);

int main(void)
{
    HAL_Init();
    GPIO_Init();
    UART2_Init();
    SPI1_Init();

    setvbuf(stdout, NULL, _IONBF, 0);

    printf("SPI temperature sensor demo\r\n");

    uint16_t id = 0;
    if (sensor_command(CMD_READ_ID, &id) && id == SENSOR_ID)
    {
        printf("Sensor found, id = 0x%04X\r\n", id);
    }
    else
    {
        printf("Sensor not found\r\n");
    }

    while (1)
    {
        if (cmd_pending)
        {
            handle_command(cmd_ready);
            cmd_pending = false;
        }

        if (update_due)
        {
            update_due = false;
            read_and_print();
        }

        __WFI();
    }
}

/* ====================== обробники переривань і callback-и ====================== */

#ifdef __cplusplus
extern "C"
{
#endif
    void SysTick_Handler(void)
    {
        static uint32_t ms = 0;

        HAL_IncTick();
        if (++ms >= UPDATE_PERIOD_MS)
        {
            ms = 0;
            update_due = true;
        }
    }

    void USART2_IRQHandler(void)
    {
        HAL_UART_IRQHandler(&huart2);
    }

    void SPI1_IRQHandler(void)
    {
        HAL_SPI_IRQHandler(&hspi1);
    }

    /* кадр передано й прийнято: відпускаємо CS */
    void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
    {
        if (hspi->Instance == SPI1)
        {
            HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
            spi_state = SPI_XFER_OK;
        }
    }

    void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
    {
        if (hspi->Instance == SPI1)
        {
            HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
            spi_state = SPI_XFER_FAIL;
        }
    }

    /* Прийнято один байт з UART. Збираємо рядок до CR або LF. */
    void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
    {
        if (huart->Instance == USART2)
        {
            if (rx_byte == '\r' || rx_byte == '\n')
            {
                if (cmd_len > 0 && !cmd_pending)
                {
                    cmd_buf[cmd_len] = '\0';
                    memcpy(cmd_ready, cmd_buf, cmd_len + 1);
                    cmd_pending = true;
                }
                cmd_len = 0;
            }
            else if (cmd_len < CMD_BUF_LEN - 1)
            {
                cmd_buf[cmd_len++] = (char)rx_byte;
            }

            HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
        }
    }

    void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
    {
        if (huart->Instance == USART2)
        {
            HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
        }
    }

    /* Підключає printf до UART (передача в перериванні) */
    int _write(int fd, char *ptr, int len)
    {
        (void)fd;
        int sent = 0;

        while (sent < len)
        {
            int n = len - sent;
            if (n > (int)sizeof(tx_buf))
            {
                n = (int)sizeof(tx_buf);
            }

            while (huart2.gState != HAL_UART_STATE_READY)
            {
            }
            for (int i = 0; i < n; i++)
            {
                tx_buf[i] = (uint8_t)ptr[sent + i];
            }
            HAL_UART_Transmit_IT(&huart2, tx_buf, (uint16_t)n);
            sent += n;
        }
        return len;
    }
#ifdef __cplusplus
}
#endif

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

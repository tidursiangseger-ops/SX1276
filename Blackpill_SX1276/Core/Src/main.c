/* main.c - GCS, STM32F411CEU6 Black Pill
 * Pakai LoRa.c / LoRa.h versi modif (frekuensi dalam Hz)
 */
#include "main.h"
#include "LoRa.h"
#include "telemetry.h"

/* ===== HARUS SAMA DENGAN TX ===== */
#define RF_SYNC_WORD   0x12

SPI_HandleTypeDef  hspi1;

static LoRa myLoRa;

/* pantau variabel ini di Live Expressions */
uint8_t  rx_buf[256];
uint8_t  rx_len;
int      rx_rssi;
float    rx_snr;
uint32_t rx_count;
uint32_t crc_error_count;
uint32_t bad_packet, ack_sent, dup_count;
static int last_seq = -1;
Telemetry rx_data;                 /* nilai mentah */
double   lat_deg, lon_deg;         /* sudah dikonversi */
float    heading_deg, x_m, y_m;
uint16_t lora_status;      /* 200 = OK, 404 = tidak terdeteksi */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);

static void handle_rx(void)
{
    if (LoRa_read(&myLoRa, REG_IRQ_FLAGS) & 0x20) {
        LoRa_write(&myLoRa, REG_IRQ_FLAGS, 0xFF);
        crc_error_count++;
        return;
    }

    uint8_t len = LoRa_receive_IT(&myLoRa, rx_buf, sizeof(rx_buf) - 1);
    if (len == 0) return;
    rx_buf[len] = '\0';

    rx_len  = len;
    rx_rssi = LoRa_getRSSI(&myLoRa);   /* offset HF sudah di library */
    rx_snr  = LoRa_getSNR(&myLoRa);

    if (!unpackTelemetry(rx_buf, len, &rx_data)) { bad_packet++; return; }
    if (rx_buf[3] == last_seq) {
        dup_count++;               /* kiriman ulang: cukup balas ACK lagi */
    } else {
        last_seq = rx_buf[3];
        rx_count++;
    }

    lat_deg     = rx_data.lat / 1e7;
    lon_deg     = rx_data.lon / 1e7;
    heading_deg = rx_data.heading / 100.0f;
    x_m         = rx_data.pos_x / 100.0f;
    y_m         = rx_data.pos_y / 100.0f;

    /* half duplex: beri waktu kapal pindah ke RX, lalu balas */
    uint8_t ack[ACK_LEN] = { 'I', 'T', 'S', 'A', rx_buf[3] };
    HAL_Delay(50);
    if (LoRa_transmit(&myLoRa, ack, ACK_LEN, 1000)) ack_sent++;
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    myLoRa = newLoRa();
    myLoRa.CS_port    = NSS_GPIO_Port;
    myLoRa.CS_pin     = NSS_Pin;
    myLoRa.reset_port = RST_GPIO_Port;
    myLoRa.reset_pin  = RST_Pin;
    myLoRa.DIO0_port  = DIO0_GPIO_Port;
    myLoRa.DIO0_pin   = DIO0_Pin;
    myLoRa.hSPIx      = &hspi1;

    myLoRa.frequency       = RF_FREQ_HZ;
    myLoRa.spreadingFactor = LORA_SF_7;
    myLoRa.bandwidth       = LORA_BW_250_KHZ;
    myLoRa.codingRate      = LORA_CR_4_5;
    myLoRa.preamble        = 8;

    lora_status = LoRa_init(&myLoRa);
    if (lora_status != LORA_OK) {
        while (1) { HAL_Delay(1000); }
    }
    LoRa_setSyncWord(&myLoRa, RF_SYNC_WORD);
    LoRa_write(&myLoRa, REG_IRQ_FLAGS, 0xFF);
    LoRa_startReceiving(&myLoRa);

    while (1) {
        if (HAL_GPIO_ReadPin(DIO0_GPIO_Port, DIO0_Pin) == GPIO_PIN_SET) {
            handle_rx();
        }
    }
}

/* HSE 25 MHz -> SYSCLK 100 MHz */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 25;
    osc.PLL.PLLN       = 200;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;  /* 3.125 MHz */
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial     = 10;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RST_GPIO_Port, RST_Pin, GPIO_PIN_SET);

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = NSS_Pin;
    HAL_GPIO_Init(NSS_GPIO_Port, &g);
    g.Pin   = RST_Pin;
    HAL_GPIO_Init(RST_GPIO_Port, &g);

    /* DIO0 cukup dibaca levelnya, tanpa interrupt */
    g.Pin  = DIO0_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(DIO0_GPIO_Port, &g);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

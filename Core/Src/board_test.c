#include "board_test.h"
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* USART3 is the console. Commands are single characters, no newline needed. */
static uint32_t motor_started;
static uint8_t motor_running;
static uint32_t led_tick;
static uint8_t led_state;

static void print(const char *s)
{
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void stop_motors(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    /* TIM1 preload is enabled: transfer zero to the active registers now. */
    htim1.Instance->EGR = TIM_EGR_UG;
    motor_running = 0;
}

static void start_motor(uint32_t channel)
{
    stop_motors();
    __HAL_TIM_SET_COMPARE(&htim1, channel, 800); /* 25%, 20 kHz */
    motor_started = HAL_GetTick();
    motor_running = 1;
    print("Motor test: 25% for 2 seconds; s stops.\r\n");
}

static void scan_i2c(I2C_HandleTypeDef *bus)
{
    char line[40];
    unsigned found = 0;
    stop_motors();
    print("Scanning 7-bit addresses 08-77...\r\n");
    for (unsigned addr = 0x08; addr <= 0x77; ++addr) {
        if (HAL_I2C_IsDeviceReady(bus, (uint16_t)(addr << 1), 1, 5) == HAL_OK) {
            (void)snprintf(line, sizeof line, "ACK: 0x%02X\r\n", addr);
            print(line);
            ++found;
        }
    }
    if (!found) print("No ACK; check wiring, power and pull-ups.\r\n");
    print("Scan complete.\r\n");
}

static void uart_loopback(UART_HandleTypeDef *uart)
{
    uint8_t tx = 0x55, rx = 0;
    stop_motors();
    __HAL_UART_FLUSH_DRREGISTER(uart);
    if (HAL_UART_Transmit(uart, &tx, 1, 20) == HAL_OK &&
        HAL_UART_Receive(uart, &rx, 1, 20) == HAL_OK && rx == tx)
        print("UART loopback PASS (0x55).\r\n");
    else
        print("UART loopback FAIL; connect TX to RX.\r\n");
}

static void spi_loopback(void)
{
    /* CubeMX configured SPI1 for 4-bit frames, mode 0. */
    uint8_t tx[] = { 0x05, 0x0a, 0x00, 0x0f };
    uint8_t rx[sizeof tx] = {0};
    stop_motors();
    HAL_GPIO_WritePin(SPI1_CS1_GPIO_Port, SPI1_CS1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SPI1_CS2_GPIO_Port, SPI1_CS2_Pin, GPIO_PIN_SET);
    if (HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof tx, 100) == HAL_OK &&
        memcmp(tx, rx, sizeof tx) == 0)
        print("SPI loopback PASS (4-bit frames).\r\n");
    else
        print("SPI loopback FAIL; connect MOSI to MISO, disconnect devices.\r\n");
}

static uint32_t get_us(void)
{
    uint32_t reload = SysTick->LOAD + 1U;
    uint32_t tick1, tick2, val;
    do {
        tick1 = HAL_GetTick();
        val = SysTick->VAL;
        tick2 = HAL_GetTick();
    } while (tick1 != tick2);
    return tick1 * 1000U + ((reload - 1U - val) * 1000U) / reload;
}

static void delay_us(uint32_t us)
{
    uint32_t start = get_us();
    while ((uint32_t)(get_us() - start) < us) {
    }
}

static void read_encoders(void)
{
    char line[64];
    int32_t enc2 = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    int16_t enc3 = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    (void)snprintf(line, sizeof line, "Encoders: TIM2=%ld, TIM3=%d\r\n", (long)enc2, (int)enc3);
    print(line);
}

static void zero_encoders(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    print("Encoders zeroed.\r\n");
}

static void read_adc(void)
{
    char line[64];
    if (HAL_ADC_Start(&hadc1) == HAL_OK &&
        HAL_ADC_PollForConversion(&hadc1, 20) == HAL_OK) {
        uint32_t raw = HAL_ADC_GetValue(&hadc1);
        uint32_t mv = (raw * 3300U) / 4095U;
        (void)snprintf(line, sizeof line, "ADC1 CH10 (PB2): raw=%lu, ~%lu mV (Vref=3.3V)\r\n",
                       (unsigned long)raw, (unsigned long)mv);
        print(line);
    } else {
        print("ADC1 read FAIL.\r\n");
    }
    (void)HAL_ADC_Stop(&hadc1);
}

static void test_ultrasonic(void)
{
    char line[64];
    uint32_t wait_start, echo_start, pulse_us, dist_mm;

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    delay_us(4);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    delay_us(15);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

    wait_start = get_us();
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET) {
        if ((uint32_t)(get_us() - wait_start) >= 30000U) {
            print("Ultrasonic TIMEOUT (no echo rising edge).\r\n");
            return;
        }
    }

    echo_start = get_us();
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET) {
        if ((uint32_t)(get_us() - echo_start) >= 30000U) {
            print("Ultrasonic TIMEOUT (echo high > 30 ms).\r\n");
            return;
        }
    }

    pulse_us = (uint32_t)(get_us() - echo_start);
    dist_mm = (pulse_us * 343U) / 2000U;
    (void)snprintf(line, sizeof line, "Ultrasonic: %lu us (~%lu mm)\r\n",
                   (unsigned long)pulse_us, (unsigned long)dist_mm);
    print(line);
}

static void set_mos(uint8_t on)
{
    HAL_GPIO_WritePin(MOS_GPIO_Port, MOS_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    print(on ? "MOS (PB12): ON (HIGH)\r\n" : "MOS (PB12): OFF (LOW)\r\n");
}

static void help(void)
{
    print("\r\nBoard test, USART3 115200 8N1; send one character:\r\n"
          "h help; l/L left motor; r/R right motor; s stop\r\n"
          "1/2/3 servo 1000/1500/2000 us; x servo off\r\n"
          "e/E read/zero encoders (TIM2/TIM3); a read ADC1 (PB2)\r\n"
          "d ultrasonic trigger/echo (PA12/PB15); m/M MOS on/off (PB12)\r\n"
          "i I2C1 scan; j I2C2 scan; u UART1 loopback; v UART2 loopback\r\n"
          "p SPI1 loopback; LEDs blink and key changes are reported automatically.\r\n");
}

static void handle_command(uint8_t cmd)
{
    switch (cmd) {
    case 'h': case '?': help(); break;
    case 'l': start_motor(TIM_CHANNEL_1); break; /* PA8 FI_L */
    case 'L': start_motor(TIM_CHANNEL_2); break; /* PA9 BI_L */
    case 'r': start_motor(TIM_CHANNEL_3); break; /* PA10 FI_R */
    case 'R': start_motor(TIM_CHANNEL_4); break; /* PA11 BI_R */
    case 's': stop_motors(); print("Motors stopped.\r\n"); break;
    case '1': case '2': case '3':
        __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, cmd == '1' ? 1000 : cmd == '2' ? 1500 : 2000);
        if (HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
        print("Servo PWM enabled.\r\n"); break;
    case 'x': (void)HAL_TIM_PWM_Stop(&htim14, TIM_CHANNEL_1); print("Servo PWM off.\r\n"); break;
    case 'e': read_encoders(); break;
    case 'E': zero_encoders(); break;
    case 'a': read_adc(); break;
    case 'd': test_ultrasonic(); break;
    case 'm': set_mos(1); break;
    case 'M': set_mos(0); break;
    case 'i': scan_i2c(&hi2c1); break;
    case 'j': scan_i2c(&hi2c2); break;
    case 'u': uart_loopback(&huart1); break;
    case 'v': uart_loopback(&huart2); break;
    case 'p': spi_loopback(); break;
    case '\r': case '\n': break;
    default: print("Unknown command; send h for help.\r\n"); break;
    }
}

static void poll_keys(void)
{
    static const uint16_t pins[] = { KEY1_Pin, KEY2_Pin, KEY3_Pin };
    static uint8_t raw[3] = {1, 1, 1}, stable[3] = {1, 1, 1};
    static uint32_t changed[3];
    char line[32];
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < 3; ++i) {
        uint8_t value = (uint8_t)HAL_GPIO_ReadPin(GPIOD, pins[i]);
        if (value != raw[i]) { raw[i] = value; changed[i] = now; }
        if (value != stable[i] && (uint32_t)(now - changed[i]) >= 30) {
            stable[i] = value;
            (void)snprintf(line, sizeof line, "KEY%u %s\r\n", i + 1, value ? "released" : "pressed");
            print(line);
        }
    }
}

void BoardTest_Init(void)
{
    HAL_GPIO_WritePin(SPI1_CS1_GPIO_Port, SPI1_CS1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SPI1_CS2_GPIO_Port, SPI1_CS2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOS_GPIO_Port, MOS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    stop_motors();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) Error_Handler();
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) Error_Handler();
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) Error_Handler();
    help();
}

void BoardTest_Poll(void)
{
    uint8_t cmd;
    uint32_t now = HAL_GetTick();
    if (motor_running && (uint32_t)(now - motor_started) >= 2000) {
        stop_motors();
        print("Motor test complete.\r\n");
    }
    if ((uint32_t)(now - led_tick) >= 500) {
        led_tick = now;
        led_state = !led_state;
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, led_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, led_state ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
    poll_keys();
    if (HAL_UART_Receive(&huart3, &cmd, 1, 1) == HAL_OK) handle_command(cmd);
}

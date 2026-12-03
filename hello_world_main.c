
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "esp_err.h"

// ============== PIN CONFIGURATION =================
#define PUMP_PWM_GPIO          18
#define PRESSURE_ADC_CHANNEL  ADC_CHANNEL_6

#define UART_RX_GPIO           16
#define UART_TX_GPIO           17

// ============== PWM CONFIGURATION =================
#define PWM_FREQUENCY          1000
#define PWM_RESOLUTION         LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY           1023
#define PUMP_DUTY              512

// ============== BPM CONFIGURATION =================
#define MIN_BPM                40
#define MAX_BPM                180

// ============== PRESSURE CONFIGURATION =============
#define MAX_PRESSURE_MMHG      300.0f
#define DEFAULT_PMAX           250.0f
#define ADC_MAX_VALUE          4095

// ============== UART CONFIGURATION ================
#define UART_PORT              UART_NUM_1
#define UART_BAUD_RATE         115200
#define UART_BUFFER_SIZE       1024

// ============== TIMING =============================
#define SAMPLE_INTERVAL_MS     10
#define PRINT_INTERVAL_MS      100

// ============== SYSTEM STATES ======================
typedef enum {
    STATE_IDLE,
    STATE_RUNNING,
    STATE_FAULT
} system_state_t;

// ============== GLOBAL VARIABLES ===================
static adc_oneshot_unit_handle_t adc_handle;

static system_state_t system_state = STATE_IDLE;

static uint32_t bpm = 120;
static float pressure_limit = DEFAULT_PMAX;

static float pressure_min = MAX_PRESSURE_MMHG;
static float pressure_max = 0.0f;

static float filtered_pressure = 0.0f;
static bool filter_initialized = false;

// ============== UART RESPONSE FUNCTION =============
static void uart_printf(const char *format, ...)
{
    char buffer[256];

    va_list args;
    va_start(args, format);

    int length = vsnprintf(buffer, sizeof(buffer), format, args);

    va_end(args);

    if (length > 0) {
        if (length >= sizeof(buffer)) {
            length = sizeof(buffer) - 1;
        }

        uart_write_bytes(UART_PORT, buffer, length);
    }
}

// ============== STATE NAME =========================
static const char *get_state_name(void)
{
    switch (system_state) {
        case STATE_IDLE:
            return "IDLE";

        case STATE_RUNNING:
            return "RUNNING";

        case STATE_FAULT:
            return "FAULT";

        default:
            return "UNKNOWN";
    }
}

// ============== PWM INITIALIZATION ================
static void pump_pwm_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .gpio_num = PUMP_PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));
}

// ============== PUMP CONTROL ======================
static void pump_set_duty(uint32_t duty)
{
    if (duty > PWM_MAX_DUTY) {
        duty = PWM_MAX_DUTY;
    }

    ESP_ERROR_CHECK(
        ledc_set_duty(
            LEDC_LOW_SPEED_MODE,
            LEDC_CHANNEL_0,
            duty
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            LEDC_LOW_SPEED_MODE,
            LEDC_CHANNEL_0
        )
    );
}

// ============== ADC INITIALIZATION ================
static void pressure_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(&init_config, &adc_handle)
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            PRESSURE_ADC_CHANNEL,
            &channel_config
        )
    );
}

// ============== UART1 INITIALIZATION ==============
static void uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(
        uart_driver_install(
            UART_PORT,
            UART_BUFFER_SIZE,
            0,
            0,
            NULL,
            0
        )
    );

    ESP_ERROR_CHECK(
        uart_param_config(UART_PORT, &uart_config)
    );

    ESP_ERROR_CHECK(
        uart_set_pin(
            UART_PORT,
            UART_TX_GPIO,
            UART_RX_GPIO,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE
        )
    );
}

// ============== PRESSURE CONVERSION ===============
static float adc_to_pressure(int adc_value)
{
    return ((float)adc_value / ADC_MAX_VALUE)
           * MAX_PRESSURE_MMHG;
}

// ============== UART COMMAND PROCESSING ===========
static void process_command(char *command)
{
    unsigned int value;
    float limit;

    command[strcspn(command, "\r\n")] = '\0';

    uart_printf("\r\nCommand received: %s\r\n", command);

    if (strcmp(command, "START") == 0) {

        if (system_state == STATE_FAULT) {
            uart_printf("ERROR: Clear fault before starting!\r\n");
        }
        else {
            system_state = STATE_RUNNING;
            uart_printf("Pump controller STARTED.\r\n");
        }
    }

    else if (strcmp(command, "STOP") == 0) {

        system_state = STATE_IDLE;
        pump_set_duty(0);

        uart_printf("Pump STOPPED.\r\n");
    }

    else if (strcmp(command, "STATUS") == 0) {

        uart_printf("\r\n========== SYSTEM STATUS ==========\r\n");
        uart_printf("State          : %s\r\n", get_state_name());
        uart_printf("BPM            : %lu\r\n", (unsigned long)bpm);
        uart_printf("Pressure       : %.1f mmHg\r\n", filtered_pressure);
        uart_printf("Pressure Limit : %.1f mmHg\r\n", pressure_limit);
        uart_printf("Pump           : %s\r\n",
                    system_state == STATE_RUNNING ? "RUNNING" : "OFF");
        uart_printf("===================================\r\n");
    }

    else if (sscanf(command, "SET BPM %u", &value) == 1) {

        if (value >= MIN_BPM && value <= MAX_BPM) {
            bpm = value;

            uart_printf("BPM updated successfully: %lu\r\n",
                        (unsigned long)bpm);
        }
        else {
            uart_printf("ERROR: BPM must be between 40 and 180.\r\n");
        }
    }

    else if (sscanf(command, "SET PMAX %f", &limit) == 1) {

        if (limit >= 50.0f &&
            limit <= MAX_PRESSURE_MMHG) {

            pressure_limit = limit;

            uart_printf("Pressure limit updated: %.1f mmHg\r\n",
                        pressure_limit);
        }
        else {
            uart_printf("ERROR: Pressure limit must be 50-300 mmHg.\r\n");
        }
    }

    else if (strcmp(command, "CLEAR FAULT") == 0) {

        if (system_state == STATE_FAULT) {

            if (filtered_pressure < pressure_limit) {

                system_state = STATE_IDLE;

                uart_printf("FAULT CLEARED.\r\n");
                uart_printf("System returned to IDLE.\r\n");
            }
            else {
                uart_printf("ERROR: Pressure still above limit.\r\n");
            }
        }
        else {
            uart_printf("No active fault.\r\n");
        }
    }

    else if (strlen(command) > 0) {

        uart_printf("Unknown command.\r\n");
        uart_printf("Available commands:\r\n");
        uart_printf("START, STOP, STATUS\r\n");
        uart_printf("SET BPM 100\r\n");
        uart_printf("SET PMAX 240\r\n");
        uart_printf("CLEAR FAULT\r\n");
    }
}

// ============== UART COMMAND READING ==============
static void uart_command_task(void)
{
    static char command_buffer[100];
    static int index = 0;

    uint8_t received_char;

    while (uart_read_bytes(
        UART_PORT,
        &received_char,
        1,
        0
    ) > 0) {

        if (received_char == '\n' ||
            received_char == '\r') {

            if (index > 0) {
                command_buffer[index] = '\0';

                process_command(command_buffer);

                index = 0;
            }
        }
        else if (index < sizeof(command_buffer) - 1) {

            command_buffer[index++] = (char)received_char;
        }
        else {
            index = 0;
            uart_printf("ERROR: Command too long.\r\n");
        }
    }
}

// ============== MAIN APPLICATION ==================
void app_main(void)
{
    printf("\n");
    printf("====================================\n");
    printf(" MINI FLOW MODEL PUMP CONTROLLER\n");
    printf(" STEP 6 + STEP 7\n");
    printf(" STATE MACHINE + UART CONTROL\n");
    printf("====================================\n");

    pump_pwm_init();
    pressure_adc_init();
    uart_init();

    pump_set_duty(0);

    printf("PWM initialized successfully.\n");
    printf("Pressure ADC initialized successfully.\n");
    printf("UART1 initialized: 115200 baud.\n");

    printf("UART1 RX: GPIO16\n");
    printf("UART1 TX: GPIO17\n");

    printf("SYSTEM READY - STATE: IDLE\n");

    int64_t last_sample_time = esp_timer_get_time();
    int64_t last_print_time = last_sample_time;

    int adc_value = 0;

    uart_printf("timestamp,adc,pressure,bpm,state\r\n");

    // Welcome message on UART1
    uart_printf("\r\n");
    uart_printf("MINI FLOW MODEL PUMP CONTROLLER\r\n");
    uart_printf("UART1 COMMAND INTERFACE READY\r\n");
    uart_printf("Type STATUS to check the system.\r\n");
    uart_printf("====================================\r\n");

    while (1) {

        // Read commands through UART1
        uart_command_task();

        int64_t now = esp_timer_get_time();

        // Sample pressure every 10 ms
        if (now - last_sample_time >=
            SAMPLE_INTERVAL_MS * 1000LL) {

            last_sample_time = now;

            ESP_ERROR_CHECK(
                adc_oneshot_read(
                    adc_handle,
                    PRESSURE_ADC_CHANNEL,
                    &adc_value
                )
            );

            float raw_pressure =
                adc_to_pressure(adc_value);

            // Pressure low-pass filter
            if (!filter_initialized) {
                filtered_pressure = raw_pressure;
                filter_initialized = true;
            }
            else {
                filtered_pressure =
                    (0.8f * filtered_pressure) +
                    (0.2f * raw_pressure);
            }

            // Overpressure safety protection
            if (system_state != STATE_FAULT &&
                raw_pressure > pressure_limit) {

                system_state = STATE_FAULT;

                pump_set_duty(0);

                printf("\n");
                printf("OVERPRESSURE FAULT!\n");
                printf("Pressure: %.1f mmHg\n", raw_pressure);
                printf("Pump STOPPED!\n");
                printf("STATE: FAULT\n");

                uart_printf("\r\nOVERPRESSURE FAULT!\r\n");
                uart_printf("Pressure: %.1f mmHg\r\n", raw_pressure);
                uart_printf("Pump STOPPED!\r\n");
            }

            // Pump BPM control
            if (system_state == STATE_RUNNING) {

                if (filtered_pressure > pressure_max) {
                    pressure_max = filtered_pressure;
                }

                if (filtered_pressure < pressure_min) {
                    pressure_min = filtered_pressure;
                }

                uint32_t cycle_ms = 60000 / bpm;
                uint32_t on_time = cycle_ms / 2;

                uint32_t elapsed_ms =
                    (uint32_t)(now / 1000);

                uint32_t phase_ms =
                    elapsed_ms % cycle_ms;

                if (phase_ms < on_time) {
                    pump_set_duty(PUMP_DUTY);
                }
                else {
                    pump_set_duty(0);
                }
            }
            else {
                pump_set_duty(0);
            }
        }

        // CSV monitoring at 10 Hz on UART1
        if (now - last_print_time >=
            PRINT_INTERVAL_MS * 1000LL) {

            last_print_time = now;

            uart_printf("%lld,%d,%.1f,%lu,%s\r\n",
                        (long long)(now / 1000),
                        adc_value,
                        filtered_pressure,
                        (unsigned long)bpm,
                        get_state_name());
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

#include "esp_common.h"
#include "freertos/FreeRTOS.h"
#define pdMS_TO_TICKS(ms) ((portTickType)((ms) / portTICK_RATE_MS))
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "gpio.h"

// NodeMCU Right-Side Header GPIO Mapping
#define PIN_BIT1   5    // D1 (GPIO5): Distance Bit 1 (Active LOW)
#define PIN_BIT0   4    // D2 (GPIO4): Distance Bit 0 (Active LOW)
#define PIN_EMERG  0    // D3 (GPIO0): Emergency ISR (Active LOW, onboard FLASH btn)

#define LED_LOW    14   // D5 (GPIO14): LED 1 (FAR)
#define LED_MED    12   // D6 (GPIO12): LED 2 (NEAR)
#define LED_HIGH   13   // D7 (GPIO13): LED 3 (CRITICAL)

typedef struct {
    int distanceCm;
    int zone;            // 0=SAFE, 1=FAR, 2=NEAR, 3=CRITICAL, 4=EMERGENCY_ISR
    uint32 timestampUs;
} SensorMsg_t;

static xQueueHandle xDistanceQueue;
static xSemaphoreHandle xStateMutex;

static volatile int sharedDistance = 150;
static volatile int sharedZone = 0;
static volatile uint32 lastIsrTimeUs = 0;

uint32 ICACHE_FLASH_ATTR user_rf_cal_sector_set(void)
{
    flash_size_map size_map = system_get_flash_size_map();
    uint32 rf_cal_sec = 0;
    switch (size_map) {
        case FLASH_SIZE_4M_MAP_256_256:    rf_cal_sec = 128 - 5;  break;
        case FLASH_SIZE_8M_MAP_512_512:    rf_cal_sec = 256 - 5;  break;
        case FLASH_SIZE_16M_MAP_512_512:
        case FLASH_SIZE_16M_MAP_1024_1024: rf_cal_sec = 512 - 5;  break;
        case FLASH_SIZE_32M_MAP_512_512:
        case FLASH_SIZE_32M_MAP_1024_1024: rf_cal_sec = 1024 - 5; break;
        case FLASH_SIZE_64M_MAP_1024_1024: rf_cal_sec = 2048 - 5; break;
        case FLASH_SIZE_128M_MAP_1024_1024:rf_cal_sec = 4096 - 5; break;
        default: rf_cal_sec = 0; break;
    }
    return rf_cal_sec;
}

static const char* zoneName(int z)
{
    switch (z) {
        case 0: return "SAFE";
        case 1: return "FAR";
        case 2: return "NEAR";
        case 3: return "CRITICAL";
        case 4: return "EMERGENCY_ISR";
        default: return "UNKNOWN";
    }
}

// Direct hardware register drive for GPIO 14 (D5), 12 (D6), 13 (D7)
static void setLeds(int count)
{
    uint32 allMask = (1 << LED_LOW) | (1 << LED_MED) | (1 << LED_HIGH);
    uint32 onMask = 0;
    if (count >= 1) onMask |= (1 << LED_LOW);
    if (count >= 2) onMask |= (1 << LED_MED);
    if (count >= 3) onMask |= (1 << LED_HIGH);
    uint32 offMask = allMask & (~onMask);

    GPIO_REG_WRITE(GPIO_ENABLE_W1TS_ADDRESS, allMask);
    if (onMask)  GPIO_REG_WRITE(GPIO_OUT_W1TS_ADDRESS, onMask);
    if (offMask) GPIO_REG_WRITE(GPIO_OUT_W1TC_ADDRESS, offMask);
}

static void onEmergencyISR(void *arg)
{
    uint32 gpio_status = GPIO_REG_READ(GPIO_STATUS_ADDRESS);
    if (gpio_status) {
        GPIO_REG_WRITE(GPIO_STATUS_W1TC_ADDRESS, gpio_status);
    }

    uint32 now = system_get_time();
    if ((now - lastIsrTimeUs) < 50000) {
        return;
    }
    lastIsrTimeUs = now;

    portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
    SensorMsg_t msg = { 5, 4, now };
    xQueueSendToFrontFromISR(xDistanceQueue, &msg, &xHigherPriorityTaskWoken);
    portEND_SWITCHING_ISR(xHigherPriorityTaskWoken);
}

// Task 1: Periodic Sensor Polling (50 ms period, Priority 3)
static void vSensorTask(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    const portTickType xPeriod = pdMS_TO_TICKS(50);

    for (;;) {
        int em = GPIO_INPUT_GET(GPIO_ID_PIN(PIN_EMERG));
        if (em == 0) {
            SensorMsg_t emsg = { 5, 4, system_get_time() };
            xQueueSendToFront(xDistanceQueue, &emsg, 0);
            vTaskDelayUntil(&xLastWakeTime, xPeriod);
            continue;
        }

        int b1 = GPIO_INPUT_GET(GPIO_ID_PIN(PIN_BIT1));
        int b0 = GPIO_INPUT_GET(GPIO_ID_PIN(PIN_BIT0));
        int state = (b1 << 1) | b0;

        SensorMsg_t msg;
        msg.timestampUs = system_get_time();

        switch (state) {
            case 3: msg.distanceCm = 150; msg.zone = 0; break; // Both open -> SAFE
            case 2: msg.distanceCm = 80;  msg.zone = 1; break; // D2=GND    -> FAR
            case 1: msg.distanceCm = 40;  msg.zone = 2; break; // D1=GND    -> NEAR
            case 0: msg.distanceCm = 15;  msg.zone = 3; break; // Both=GND  -> CRITICAL
        }

        xQueueSend(xDistanceQueue, &msg, 0);
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// Task 2: Event-Driven Haptic Alert (Highest Priority 4)
static void vHapticTask(void *pvParameters)
{
    SensorMsg_t msg;
    int lastZone = -1;
    uint32 emergHoldUntilUs = 0;

    for (;;) {
        if (xQueueReceive(xDistanceQueue, &msg, portMAX_DELAY) == pdTRUE) {
            uint32 now = system_get_time();

            if (msg.zone == 4) {
                emergHoldUntilUs = now + 500000; // Hold 3-LED emergency alert for 500 ms
            } else if (msg.zone == 0 && (int32)(emergHoldUntilUs - now) > 0) {
                continue;
            }

            setLeds(msg.zone);
            uint32 latencyUs = now - msg.timestampUs;

            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                sharedDistance = msg.distanceCm;
                sharedZone = msg.zone;
                xSemaphoreGive(xStateMutex);
            }

            if (msg.zone != lastZone || msg.zone == 4) {
                int activeLeds = (msg.zone >= 3) ? 3 : msg.zone;
                printf("[HapticTask | Prio 4] Zone=%s (%d cm) | LEDs=%d/3 | Latency=%u us\n",
                       zoneName(msg.zone), msg.distanceCm, activeLeds, latencyUs);
                lastZone = msg.zone;
            }
        }
    }
}

// Task 3: Background Telemetry Logger (Lowest Priority 1, every 1000 ms)
static void vTelemetryTask(void *pvParameters)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));

        int dist = 0, z = 0;
        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
            dist = sharedDistance;
            z = sharedZone;
            xSemaphoreGive(xStateMutex);
        }

        printf("[Telemetry  | Prio 1] Health=OK | Distance=%d cm (%s)\n",
               dist, zoneName(z));
    }
}

void user_init(void)
{
    uart_div_modify(0, UART_CLK_FREQ / 115200);

    PIN_FUNC_SELECT(PERIPHS_IO_MUX_MTMS_U, FUNC_GPIO14); // D5
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_MTDI_U, FUNC_GPIO12); // D6
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_MTCK_U, FUNC_GPIO13); // D7
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO5_U, FUNC_GPIO5); // D1
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO4_U, FUNC_GPIO4); // D2
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO0_U, FUNC_GPIO0); // D3

    GPIO_ConfigTypeDef io_out;
    io_out.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_12 | GPIO_Pin_13;
    io_out.GPIO_Mode = GPIO_Mode_Output;
    io_out.GPIO_Pullup = GPIO_PullUp_DIS;
    io_out.GPIO_IntrType = GPIO_PIN_INTR_DISABLE;
    gpio_config(&io_out);

    // Sequential 1 -> 2 -> 3 LED startup verification
    for (int step = 1; step <= 3; step++) {
        setLeds(step);
        for (int d = 0; d < 6; d++) os_delay_us(50000);
    }
    setLeds(0);

    GPIO_ConfigTypeDef io_in;
    io_in.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_4;
    io_in.GPIO_Mode = GPIO_Mode_Input;
    io_in.GPIO_Pullup = GPIO_PullUp_EN;
    io_in.GPIO_IntrType = GPIO_PIN_INTR_DISABLE;
    gpio_config(&io_in);

    GPIO_ConfigTypeDef io_isr;
    io_isr.GPIO_Pin = GPIO_Pin_0;
    io_isr.GPIO_Mode = GPIO_Mode_Input;
    io_isr.GPIO_Pullup = GPIO_PullUp_EN;
    io_isr.GPIO_IntrType = GPIO_PIN_INTR_NEGEDGE;
    gpio_config(&io_isr);

    xDistanceQueue = xQueueCreate(10, sizeof(SensorMsg_t));
    xStateMutex = xSemaphoreCreateMutex();

    gpio_intr_handler_register(onEmergencyISR, NULL);
    _xt_isr_unmask(1 << ETS_GPIO_INUM);

    xTaskCreate(vTelemetryTask, (signed char *)"Telemetry", 512, NULL, 1, NULL);
    xTaskCreate(vSensorTask,    (signed char *)"Sensor",    512, NULL, 3, NULL);
    xTaskCreate(vHapticTask,    (signed char *)"Haptic",    512, NULL, 4, NULL);
}

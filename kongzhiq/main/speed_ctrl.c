/*
 * 外部力反馈方向盘的按钮速度控制。
 * 该控制器没有油门和刹车踏板，只用 GPIO35/36 递增或递减目标速度。
 */
#include "speed_ctrl.h"

#include "driver/gpio.h"
#include "esp_log.h"

static float g_speed;
static bool g_request_event;
static bool g_release_event;
static bool g_emergency_previous;
static bool g_speed_up_previous;
static bool g_speed_down_previous;
static bool g_request_previous;
static bool g_release_previous;

static const char *TAG = "speed_ctrl";

/* 所有面板开关均使用内部上拉，按下时为低电平。 */
static bool pressed(int pin)
{
    return gpio_get_level((gpio_num_t)pin) == 0;
}

void speed_ctrl_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_EMERGENCY) |
                        (1ULL << PIN_SPEED_UP) |
                        (1ULL << PIN_SPEED_DOWN) |
                        (1ULL << PIN_REQUEST) |
                        (1ULL << PIN_RELEASE),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    /* 一次性配置急停、速度和控制权按键。 */
    (void)gpio_config(&io_conf);
    g_speed = 0.0f;
    g_request_event = false;
    g_release_event = false;
    g_emergency_previous = pressed(PIN_EMERGENCY);
    g_speed_up_previous = pressed(PIN_SPEED_UP);
    g_speed_down_previous = pressed(PIN_SPEED_DOWN);
    g_request_previous = pressed(PIN_REQUEST);
    g_release_previous = pressed(PIN_RELEASE);
}

float speed_ctrl_update(float dt_sec)
{
    bool emergency = pressed(PIN_EMERGENCY);
    bool up = pressed(PIN_SPEED_UP);
    bool down = pressed(PIN_SPEED_DOWN);
    bool request = pressed(PIN_REQUEST);
    bool release = pressed(PIN_RELEASE);

    if (emergency != g_emergency_previous) {
        ESP_LOGI(TAG, "GPIO0 %s -> EMERGENCY STOP, speed=0",
                 emergency ? "GND/PRESSED" : "RELEASED");
        g_emergency_previous = emergency;
    }
    if (up != g_speed_up_previous) {
        ESP_LOGI(TAG, "GPIO35 %s -> SPEED +50/s",
                 up ? "GND/PRESSED" : "RELEASED");
        g_speed_up_previous = up;
    }
    if (down != g_speed_down_previous) {
        ESP_LOGI(TAG, "GPIO36 %s -> SPEED -30/s",
                 down ? "GND/PRESSED" : "RELEASED");
        g_speed_down_previous = down;
    }

    /* GPIO37/38 只在按下沿产生一次事件，避免长按重复发送控制权命令。 */
    g_request_event = request && !g_request_previous;
    g_release_event = release && !g_release_previous;
    if (g_request_event) ESP_LOGI(TAG, "GPIO37 GND/PRESSED -> REQUEST TAKEOVER");
    if (g_release_event) ESP_LOGI(TAG, "GPIO38 GND/PRESSED -> RELEASE CONTROL");
    g_request_previous = request;
    g_release_previous = release;

    /* 急停、释放控制或同时按下加减速键时立即归零。 */
    if (emergency || release || (up && down)) {
        g_speed = 0.0f;
        return g_speed;
    }
    /* GPIO35 向 +50 增加，GPIO36 向 -50 减少。 */
    if (down) g_speed -= SPEED_DOWN_RATE * dt_sec;
    else if (up) g_speed += SPEED_UP_RATE * dt_sec;

    if (g_speed > SPEED_MAX) g_speed = SPEED_MAX;
    if (g_speed < SPEED_MIN) g_speed = SPEED_MIN;
    return g_speed;
}

float speed_ctrl_get(void) { return g_speed; }

void speed_ctrl_set(float speed)
{
    g_speed = speed;
    if (g_speed > SPEED_MAX) g_speed = SPEED_MAX;
    if (g_speed < SPEED_MIN) g_speed = SPEED_MIN;
}

void speed_ctrl_stop(void) { g_speed = 0.0f; }

void speed_ctrl_read_inputs(uint8_t *speed_up, uint8_t *speed_down,
                            uint8_t *emergency)
{
    if (speed_up) *speed_up = pressed(PIN_SPEED_UP);
    if (speed_down) *speed_down = pressed(PIN_SPEED_DOWN);
    if (emergency) *emergency = pressed(PIN_EMERGENCY);
}

bool speed_ctrl_take_request_event(void)
{
    /* 读取并消费一次性接管请求事件。 */
    bool event = g_request_event;
    g_request_event = false;
    return event;
}

bool speed_ctrl_take_release_event(void)
{
    /* 读取并消费一次性释放事件。 */
    bool event = g_release_event;
    g_release_event = false;
    return event;
}

bool speed_ctrl_emergency_pressed(void)
{
    return pressed(PIN_EMERGENCY);
}

/**
 * @file    display_mgr.c
 * @brief   非阻塞 OLED 显示管理器。
 *
 * @details
 * 数据来源：启动、自检、人驾和智能驾驶模块通过 DispMgr_*() 提交显示快照。
 * 数据去向：低优先级 display_task() 复制快照后，独占调用 OLED 驱动刷新屏幕。
 *
 * 控制路径只改内存，不直接进行较慢的 I2C/SPI 刷屏。采用“最后一帧覆盖”而非消息
 * 队列，是因为仪表只需要最新状态，过时画面没有播放价值；这样还能限制内存占用，
 * 避免显示拥塞反向阻塞 10 ms 控制周期。
 */

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "display_mgr.h"
#include "Config/system_config.h"
#include "oled.h"

#define DISP_STATUS_LEN  24U
#define DISP_TASK_STACK  3072U
#define DISP_TASK_PRIO   2U

typedef enum {
    DISP_VIEW_NONE = 0,
    DISP_VIEW_BOOT,
    DISP_VIEW_HOMING,
    DISP_VIEW_HOMING_DONE,
    DISP_VIEW_SELF_CHECK,
    DISP_VIEW_DRIVE,
    DISP_VIEW_OVER_RANGE,
    DISP_VIEW_DONE,
    DISP_VIEW_SMART_DRIVE,
    DISP_VIEW_SMART_MESSAGE,
} disp_view_t;

typedef struct {
    disp_view_t view;                  /**< 来源：各 DispMgr_* API；决定渲染分支。 */
    bool success;                      /**< 来源：回零结果；去向：HOME OK/FAIL 文本。 */
    float motor_angle;                 /**< 来源：电机编码器；保留给诊断/扩展显示。 */
    float ackermann_angle;             /**< 来源：转向映射；去向：当前前轮角显示。 */
    float speed;                       /**< 来源：踏板积分或智能指令；去向：车速显示。 */
    char gear[4];                      /**< 来源：踏板/协议挡位；本地副本避免悬空指针。 */
    char status[DISP_STATUS_LEN];      /**< 来源：故障/阶段 API；去向：第一行提示。 */
    char link[8];                      /**< 来源：ESP-NOW 小车链路；去向：N:1/N:0。 */
    uint16_t steering_range_degrees;   /**< 1440 双圈或 720 单圈；所有画面共享。 */
    uint32_t seq;                      /**< 每次提交递增；显示任务据此跳过重复帧。 */
} disp_state_t;

/** 以下对象由提交方和显示任务共享，访问 s_pending 时必须先取得 s_disp_mutex。 */
static SemaphoreHandle_t s_disp_mutex = NULL;
static TaskHandle_t s_disp_task = NULL;
static disp_state_t s_pending = {0};
static bool s_task_started = false;

static bool vehicle_link_online(const char *link)
{
    return link != NULL && strcmp(link, "N:OK") == 0;
}

static void format_range_line(const disp_state_t *state, char out[32])
{
    unsigned range_degrees = state->steering_range_degrees == 720U ? 720U : 1440U;
    unsigned turns = range_degrees == 720U ? 1U : 2U;
    snprintf(out, 32, "RANGE %u/%uTURN N:%u",
             range_degrees,
             turns,
             vehicle_link_online(state->link) ? 1U : 0U);
}

static void render_status_page(const disp_state_t *state, const char *headline)
{
    char range_line[32];
    format_range_line(state, range_line);
    OLED_ShowString(0, 0, headline, 16, 1);
    OLED_ShowString(0, 24, range_line, 8, 1);
}

static void render_drive_page(const disp_state_t *state)
{
    char line[32];
    char gear = state->gear[0] != '\0' ? state->gear[0] : '?';
    float display_speed = state->speed < 0.0f ? -state->speed : state->speed;

    OLED_ShowString(0, 0, "WHEEL       ACKERMANN", 8, 1);

    snprintf(line, sizeof(line), "%+05.0fdeg    %+05.1fdeg",
             state->motor_angle,
             state->ackermann_angle);
    OLED_ShowString(0, 8, line, 8, 1);

    snprintf(line, sizeof(line), "GEAR %c  SPD %5.1fkm/h", gear, display_speed);
    OLED_ShowString(0, 16, line, 8, 1);

    format_range_line(state, line);
    OLED_ShowString(0, 24, line, 8, 1);
}

static void render_state(const disp_state_t *state)
{
    char buf[32];

    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));

    switch (state->view) {
    case DISP_VIEW_BOOT:
        render_status_page(state, "BOOTING");
        break;

    case DISP_VIEW_HOMING:
        render_status_page(state, "HOMING");
        break;

    case DISP_VIEW_HOMING_DONE:
        if (state->success) {
            render_status_page(state, "HOME OK");
        } else {
            render_status_page(state, "HOME FAIL");
        }
        break;

    case DISP_VIEW_SELF_CHECK:
        snprintf(buf, sizeof(buf), "%.16s", state->status);
        render_status_page(state, buf);
        break;

    case DISP_VIEW_DRIVE:
        render_drive_page(state);
        break;

    case DISP_VIEW_OVER_RANGE:
        render_status_page(state, "RELEASE");
        break;

    case DISP_VIEW_DONE:
        render_status_page(state, "DONE");
        break;

    case DISP_VIEW_SMART_DRIVE:
        render_drive_page(state);
        break;

    case DISP_VIEW_SMART_MESSAGE:
        snprintf(buf, sizeof(buf), "%.16s", state->status);
        render_status_page(state, buf);
        break;

    case DISP_VIEW_NONE:
    default:
        render_status_page(state, "WAIT STATUS");
        break;
    }

    OLED_Refresh();
}

static void submit_state(const disp_state_t *state)
{
    /* 调用方通常传入栈上临时结构，必须立即按值复制，不能保存其地址。 */
    disp_state_t next = *state;

    if (s_disp_mutex == NULL) {
        snprintf(next.link, sizeof(next.link), "%s", s_pending.link);
        next.steering_range_degrees = s_pending.steering_range_degrees;
        s_pending = next;
        render_state(&next);
        return;
    }

    /* 控制任务不等待显示锁。拿不到锁时丢弃本帧，下一控制周期会再次提交更新值。 */
    if (xSemaphoreTake(s_disp_mutex, 0) == pdTRUE) {
        snprintf(next.link, sizeof(next.link), "%s", s_pending.link);
        next.steering_range_degrees = s_pending.steering_range_degrees;
        next.seq = s_pending.seq + 1U;
        s_pending = next;
        xSemaphoreGive(s_disp_mutex);
    }

    if (!s_task_started) {
        render_state(&next);
    }
}

static void display_task(void *arg)
{
    (void)arg;

    uint32_t rendered_seq = 0U;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        disp_state_t local;
        bool should_render = false;

        if (xSemaphoreTake(s_disp_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            if (s_pending.seq != rendered_seq) {
                local = s_pending;
                rendered_seq = s_pending.seq;
                should_render = true;
            }
            xSemaphoreGive(s_disp_mutex);
        }

        /* local 是锁内取得的稳定副本；实际 OLED IO 在锁外执行，缩短共享区占用时间。 */
        if (should_render) {
            render_state(&local);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DISPLAY_TASK_PERIOD_MS));
    }
}

void DispMgr_Init(void)
{
    OLED_Init();
    /* The controller OLED is physically mounted upside down. */
    OLED_DisplayTurn(1U);
    OLED_Clear();
    s_pending.steering_range_degrees = 1440U;

    if (s_disp_mutex == NULL) {
        s_disp_mutex = xSemaphoreCreateMutex();
    }

    if (s_disp_mutex != NULL && s_disp_task == NULL) {
        BaseType_t ret = xTaskCreatePinnedToCore(
            display_task,
            "display_mgr",
            DISP_TASK_STACK,
            NULL,
            DISP_TASK_PRIO,
            &s_disp_task,
            tskNO_AFFINITY
        );
        s_task_started = (ret == pdPASS);
        if (!s_task_started) {
            s_disp_task = NULL;
        }
    }
}

void DispMgr_Boot(void)
{
    disp_state_t state = {
        .view = DISP_VIEW_BOOT,
    };
    submit_state(&state);
}

void DispMgr_Homing(void)
{
    disp_state_t state = {
        .view = DISP_VIEW_HOMING,
    };
    submit_state(&state);
}

void DispMgr_HomingDone(bool success)
{
    disp_state_t state = {
        .view = DISP_VIEW_HOMING_DONE,
        .success = success,
    };
    submit_state(&state);
}

void DispMgr_SelfCheck(const char *status)
{
    disp_state_t state = {
        .view = DISP_VIEW_SELF_CHECK,
    };

    if (status != NULL) {
        snprintf(state.status, sizeof(state.status), "%s", status);
    }

    submit_state(&state);
}

void DispMgr_DriveMode(float motor_angle, float ackermann_angle, float speed, const char *gear_text)
{
    disp_state_t state = {
        .view = DISP_VIEW_DRIVE,
        .motor_angle = motor_angle,
        .ackermann_angle = ackermann_angle,
        .speed = speed,
    };

    if (gear_text != NULL) {
        snprintf(state.gear, sizeof(state.gear), "%s", gear_text);
    }

    submit_state(&state);
}

void DispMgr_OverRange(void)
{
    disp_state_t state = {
        .view = DISP_VIEW_OVER_RANGE,
    };
    submit_state(&state);
}

void DispMgr_Done(void)
{
    disp_state_t state = {
        .view = DISP_VIEW_DONE,
    };
    submit_state(&state);
}

void DispMgr_SmartDrive(float motor_angle,
                        float actual_ackermann,
                        float target_ackermann,
                        float signed_speed,
                        const char *gear_text,
                        const char *execution_text)
{
    disp_state_t state = {
        .view = DISP_VIEW_SMART_DRIVE,
        .motor_angle = motor_angle,
        .ackermann_angle = actual_ackermann,
        .speed = signed_speed,
    };
    /* 目标角和执行状态不再挤占主仪表，接口参数保留以兼容控制层。 */
    (void)target_ackermann;
    (void)execution_text;

    if (gear_text != NULL) {
        snprintf(state.gear, sizeof(state.gear), "%s", gear_text);
    }
    submit_state(&state);
}

void DispMgr_SmartMessage(const char *message)
{
    disp_state_t state = {
        .view = DISP_VIEW_SMART_MESSAGE,
    };
    if (message != NULL) {
        snprintf(state.status, sizeof(state.status), "%s", message);
    }
    submit_state(&state);
}

void DispMgr_LinkStatus(const char *code)
{
    if (code == NULL) return;

    if (s_disp_mutex != NULL) {
        disp_state_t local;
        bool render_now = false;
        if (xSemaphoreTake(s_disp_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            snprintf(s_pending.link, sizeof(s_pending.link), "%s", code);
            s_pending.seq++;
            local = s_pending;
            render_now = !s_task_started;
            xSemaphoreGive(s_disp_mutex);
        }
        if (render_now) {
            render_state(&local);
        }
        return;
    }

    snprintf(s_pending.link, sizeof(s_pending.link), "%s", code);
    render_state(&s_pending);
}

void DispMgr_ControlStatus(bool esp8266_online,
                           bool smart_mode,
                           uint16_t steering_range_degrees)
{
    (void)esp8266_online;
    (void)smart_mode;

    if (s_disp_mutex != NULL) {
        disp_state_t local;
        bool render_now = false;
        if (xSemaphoreTake(s_disp_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            if (s_pending.steering_range_degrees != steering_range_degrees) {
                s_pending.steering_range_degrees = steering_range_degrees;
                s_pending.seq++;
                local = s_pending;
                render_now = !s_task_started;
            }
            xSemaphoreGive(s_disp_mutex);
        }
        if (render_now) {
            render_state(&local);
        }
        return;
    }

    s_pending.steering_range_degrees = steering_range_degrees;
}

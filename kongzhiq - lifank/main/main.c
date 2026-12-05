/**
 * @file    main.c
 * @brief   控制端启动顺序与最高层安全门。
 *
 * 启动数据流：硬件驱动初始化 -> 电机回已保存机械零点 -> 左/右/回中自检 ->
 * HumanDrive_Run() 常驻控制循环。任何会导致转向坐标不可信的失败都进入锁存故障，
 * 仅保留显示和后台链路，不再向电机下发驾驶指令。这样写是为了满足“故障后必须
 * 明确复位才能恢复”的嵌入式失效安全原则，不能简单 return 后让系统继续运行。
 */

#include "app_common.h"
#include "app_modes.h"
#include "display_mgr.h"
#include "espnow_controller.h"
#include "motor_service.h"
#include "pedal.h"
#include "usart.h"

#define MOTOR_POWER_ON_DELAY_MS   500U
#define HOMING_HOST_TIMEOUT_MS  15000U

static void latch_startup_fault(const char *message)
{
    /* message 来自具体初始化/回零模块，送往显示管理器供现场定位；无论 message
       是否为空，第一动作都是释放电机，确保错误显示本身不会延迟安全停机。 */
    MotorService_SafeRelease();
    if (message != NULL) {
        DispMgr_SmartMessage(message);
    }

    /* 回零或自检失败意味着转向坐标不可信。保持显示/链路后台任务运行以便诊断，
       但绝不进入驾驶模式；while 锁存等待人工断电/复位。 */
    while (1) {
        DelayMs(1000U);
    }
}

void app_main(void)
{
    /* 先初始化显示，使后续任一硬件初始化错误都有现场提示，而不是留下黑屏。 */
    DispMgr_Init();
    DispMgr_Boot();

    if (!usart_init()) {
        latch_startup_fault("MOTOR UART FAIL");
    }

    if (!Pedal_Init()) {
        latch_startup_fault("PEDAL INIT FAIL");
    }

    /* 车辆 ESP-NOW 是独立后台服务。车辆未上电只会改变 N:xx 链路提示，不应阻塞
       本机电机回零，因此这里记录初始化动作但不把无线离线作为启动致命故障。 */
    (void)ControllerEspNow_Init();

    DelayMs(MOTOR_POWER_ON_DELAY_MS);
    DispMgr_Homing();

    /* 两个输出由电机服务层根据串口应答填写。目前顶层只按枚举结果放行，但仍接收
       诊断值，便于调试器观察并保持 API 的完整性，不能传入未初始化的野指针。 */
    motor_homing_status_t homing_status = {0};
    float homed_angle = 0.0f;
    motor_home_result_t home_result =
        MotorService_HomeStoredOrigin(HOMING_HOST_TIMEOUT_MS,
                                      &homing_status,
                                      &homed_angle);
    (void)homing_status;
    (void)homed_angle;

    if (home_result != MOTOR_HOME_OK) {
        DispMgr_HomingDone(false);
        DelayMs(1000U);
        latch_startup_fault(MotorService_HomeResultText(home_result));
    }

    DispMgr_HomingDone(true);
    DelayMs(1000U);

    if (!SelfCheck_Execute()) {
        latch_startup_fault(NULL);
    }

    HumanDrive_Run();
}

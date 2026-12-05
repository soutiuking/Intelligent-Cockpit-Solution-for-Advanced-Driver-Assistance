/**
 * @file    motor_service.h
 * @brief   转向电机的安全业务接口与诊断结果。
 *
 * 本层屏蔽厂家串口帧细节。输入角度单位统一为 degree、速度单位统一为 r/min，输出
 * 枚举供启动/控制状态机作安全决策；调用方不得根据显示字符串代替枚举判断。
 */

#ifndef MOTOR_SERVICE_H
#define MOTOR_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t raw;             /**< 电机原始 S_OFLAG 字节，供日志保留完整现场。 */
    bool encoder_ready;      /**< 编码器就绪位；未就绪时禁止运动。 */
    bool calibration_ready;  /**< 校准就绪位；未就绪时机械坐标不可信。 */
    bool homing;             /**< 当前正在回零。 */
    bool homing_failed;      /**< 电机报告回零失败。 */
    bool over_temperature;   /**< 过温保护位；上层必须阻止继续使能。 */
    bool over_current;       /**< 过流保护位；上层必须阻止继续使能。 */
} motor_homing_status_t;

typedef enum {
    MOTOR_HOME_OK = 0,
    MOTOR_HOME_NO_LINK,
    MOTOR_HOME_TX_FAILED,
    MOTOR_HOME_NOT_READY,
    MOTOR_HOME_PROTECTED,
    MOTOR_HOME_COMMAND_REJECTED,
    MOTOR_HOME_FAILED,
    MOTOR_HOME_TIMEOUT,
    MOTOR_HOME_POSITION_INVALID,
} motor_home_result_t;

typedef enum {
    MOTOR_ORIGIN_SET_OK = 0,
    MOTOR_ORIGIN_SET_TX_FAILED,
    MOTOR_ORIGIN_SET_NO_REPLY,
    MOTOR_ORIGIN_SET_REJECTED,
    MOTOR_ORIGIN_SET_ZERO_SYNC_FAILED,
} motor_origin_set_result_t;

bool MotorService_ReadAngle(float *angle, uint32_t timeout_ms);
bool MotorService_ReadHomingStatus(motor_homing_status_t *status,
                                   uint32_t timeout_ms);

motor_home_result_t MotorService_HomeStoredOrigin(uint32_t timeout_ms,
                                                  motor_homing_status_t *final_status,
                                                  float *final_angle);

bool MotorService_MoveAbsolute(float target_angle,
                               float speed_rpm,
                               float tolerance_deg,
                               uint32_t timeout_ms,
                               uint16_t max_current_ma);

bool MotorService_Enable(bool enabled, uint32_t timeout_ms);
void MotorService_SafeRelease(void);
motor_origin_set_result_t MotorService_StoreCurrentAsOrigin(void);

const char *MotorService_HomeResultText(motor_home_result_t result);

#endif /* MOTOR_SERVICE_H */

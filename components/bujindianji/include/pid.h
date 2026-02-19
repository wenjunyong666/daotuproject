#ifndef GIMBAL_TRACKER_H
#define GIMBAL_TRACKER_H

#include "fysetc_e4_driver.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ================================================
// 数据结构声明
// ================================================

// PID控制器结构体
typedef struct pid_controller_t {
    float kp;           // 比例系数
    float ki;           // 积分系数
    float kd;           // 微分系数
    float integral;     // 积分累计
    float prev_error;   // 上次误差
    float output_limit; // 输出限幅
    float integral_limit; // 积分限幅
    float sample_time;  // 采样时间（秒）
    uint32_t last_time; // 上次更新时间
} pid_controller_t;

// 云台追踪器结构体
typedef struct gimbal_tracker_t {
    // 目标位置
    float target_x;     // 目标X坐标（步数）
    float target_y;     // 目标Y坐标（步数）
    float current_x;    // 当前X坐标
    float current_y;    // 当前Y坐标
    float velocity_x;   // X轴速度（RPM）
    float velocity_y;   // Y轴速度（RPM）
    
    // PID控制器
    pid_controller_t pid_x;
    pid_controller_t pid_y;
    
    // 控制参数
    float dead_zone;        // 死区范围（步数）
    float max_speed_rpm;    // 最大转速（RPM）
    float min_speed_rpm;    // 最小转速（RPM）
    float accel_limit;      // 加速度限制
    
    // 状态标志
    bool enabled;
    bool tracking;
    bool position_reached;
    
    // 电机控制
    motor_id_t motor_x_id;
    motor_id_t motor_y_id;
    triple_motor_handle_t motor_handle;
    
    // 位置单位转换
    float steps_per_degree_x; // X轴每度步数
    float steps_per_degree_y; // Y轴每度步数
    
    // 编码器相关（如果需要）
    float encoder_resolution_x; // X轴编码器分辨率
    float encoder_resolution_y; // Y轴编码器分辨率
    
    // 调试统计
    uint32_t update_count;
    float max_error_x;
    float max_error_y;
} gimbal_tracker_t;

// ================================================
// PID控制函数声明
// ================================================

/**
 * @brief 初始化PID控制器
 * @param pid PID控制器指针
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 * @param output_limit 输出限幅
 * @param integral_limit 积分限幅
 * @param sample_time 采样时间（秒）
 */
void pid_init(pid_controller_t* pid, float kp, float ki, float kd, 
              float output_limit, float integral_limit, float sample_time);

/**
 * @brief 更新PID计算
 * @param pid PID控制器指针
 * @param error 当前误差
 * @param current_time 当前时间（毫秒）
 * @return PID输出值
 */
float pid_update(pid_controller_t* pid, float error, uint32_t current_time);

/**
 * @brief 重置PID控制器
 * @param pid PID控制器指针
 */
void pid_reset(pid_controller_t* pid);

// ================================================
// 云台追踪器函数声明
// ================================================

/**
 * @brief 创建云台追踪器
 * @param motor_handle 电机系统句柄
 * @param motor_x_id X轴电机ID
 * @param motor_y_id Y轴电机ID
 * @param steps_per_degree_x X轴每度步数
 * @param steps_per_degree_y Y轴每度步数
 * @return 追踪器句柄，失败返回NULL
 */
gimbal_tracker_t* gimbal_tracker_create(triple_motor_handle_t motor_handle, 
                                       motor_id_t motor_x_id, motor_id_t motor_y_id,
                                       float steps_per_degree_x, float steps_per_degree_y);

/**
 * @brief 启用/禁用追踪器
 * @param tracker 追踪器句柄
 * @param enable 启用标志
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_enable(gimbal_tracker_t* tracker, bool enable);

/**
 * @brief 设置目标位置（角度单位）
 * @param tracker 追踪器句柄
 * @param angle_x X轴角度（度）
 * @param angle_y Y轴角度（度）
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_set_target_angle(gimbal_tracker_t* tracker, float angle_x, float angle_y);

/**
 * @brief 设置目标位置（步数单位）
 * @param tracker 追踪器句柄
 * @param steps_x X轴步数
 * @param steps_y Y轴步数
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_set_target_steps(gimbal_tracker_t* tracker, int32_t steps_x, int32_t steps_y);

/**
 * @brief 更新当前位置
 * @param tracker 追踪器句柄
 * @param pos_x X轴位置
 * @param pos_y Y轴位置
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_update_position(gimbal_tracker_t* tracker, float pos_x, float pos_y);

/**
 * @brief 更新追踪器状态（主控制函数）
 * @param tracker 追踪器句柄
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_update(gimbal_tracker_t* tracker);

/**
 * @brief 平滑移动到目标位置
 * @param tracker 追踪器句柄
 * @param angle_x X轴目标角度
 * @param angle_y Y轴目标角度
 * @param max_speed_rpm 最大速度（RPM）
 * @param acceleration_rpm_s 加速度（RPM/s）
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_move_smooth(gimbal_tracker_t* tracker, float angle_x, float angle_y, 
                                    float max_speed_rpm, float acceleration_rpm_s);

/**
 * @brief 获取追踪器状态
 * @param tracker 追踪器句柄
 * @param error_x X轴误差（输出）
 * @param error_y Y轴误差（输出）
 * @param velocity_x X轴速度（输出）
 * @param velocity_y Y轴速度（输出）
 * @param position_reached 是否到达目标（输出）
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_get_status(gimbal_tracker_t* tracker, 
                                   float* error_x, float* error_y,
                                   float* velocity_x, float* velocity_y,
                                   bool* position_reached);

/**
 * @brief 调整PID参数
 * @param tracker 追踪器句柄
 * @param kp_x X轴比例系数
 * @param ki_x X轴积分系数
 * @param kd_x X轴微分系数
 * @param kp_y Y轴比例系数
 * @param ki_y Y轴积分系数
 * @param kd_y Y轴微分系数
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_tune_pid(gimbal_tracker_t* tracker, 
                                 float kp_x, float ki_x, float kd_x,
                                 float kp_y, float ki_y, float kd_y);

/**
 * @brief 设置控制参数
 * @param tracker 追踪器句柄
 * @param dead_zone_steps 死区步数
 * @param max_speed_rpm 最大速度（RPM）
 * @param min_speed_rpm 最小速度（RPM）
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_set_params(gimbal_tracker_t* tracker,
                                   float dead_zone_steps,
                                   float max_speed_rpm,
                                   float min_speed_rpm);

/**
 * @brief 停止追踪
 * @param tracker 追踪器句柄
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_stop(gimbal_tracker_t* tracker);

/**
 * @brief 销毁追踪器
 * @param tracker 追踪器句柄
 * @return ESP_OK 成功，其他错误码失败
 */
esp_err_t gimbal_tracker_destroy(gimbal_tracker_t* tracker);

/**
 * @brief 计算当前位置到目标位置的距离（角度）
 * @param tracker 追踪器句柄
 * @return 距离（度）
 */
float gimbal_tracker_get_distance_angle(gimbal_tracker_t* tracker);

/**
 * @brief 计算当前位置到目标位置的距离（步数）
 * @param tracker 追踪器句柄
 * @return 距离（步数）
 */
float gimbal_tracker_get_distance_steps(gimbal_tracker_t* tracker);

// ================================================
// 辅助函数声明
// ================================================

/**
 * @brief RPM转换为步数/秒
 * @param rpm 转速（RPM）
 * @param steps_per_rev 每转步数
 * @return 步数/秒
 */
float rpm_to_steps_per_sec(float rpm, float steps_per_rev);

/**
 * @brief 步数/秒转换为RPM
 * @param steps_per_sec 步数/秒
 * @param steps_per_rev 每转步数
 * @return 转速（RPM）
 */
float steps_per_sec_to_rpm(float steps_per_sec, float steps_per_rev);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_TRACKER_H
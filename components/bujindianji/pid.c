#include "pid.h"
#include <math.h>
#include <stdlib.h>
#include "esp_timer.h"
#include "esp_log.h"

// 日志标签
static const char* TAG = "GIMBAL_TRACKER";

// ================================================
// PID控制函数实现
// ================================================

void pid_init(pid_controller_t* pid, float kp, float ki, float kd, 
              float output_limit, float integral_limit, float sample_time) {
    if (pid == NULL) {
        return;
    }
    
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_limit = output_limit;
    pid->integral_limit = integral_limit;
    pid->sample_time = sample_time;
    pid->last_time = 0;
}

float pid_update(pid_controller_t* pid, float error, uint32_t current_time) {
    if (pid == NULL) {
        return 0.0f;
    }
    
    // 计算时间间隔
    float dt;
    if (pid->last_time == 0) {
        dt = pid->sample_time;
    } else {
        dt = (current_time - pid->last_time) / 1000.0f; // 转换为秒
        if (dt <= 0) dt = pid->sample_time;
    }
    
    // 积分项（带积分限幅）
    pid->integral += error * dt;
    if (pid->integral > pid->integral_limit) {
        pid->integral = pid->integral_limit;
    } else if (pid->integral < -pid->integral_limit) {
        pid->integral = -pid->integral_limit;
    }
    
    // 微分项（带滤波）
    float derivative = 0;
    if (dt > 0) {
        derivative = (error - pid->prev_error) / dt;
        // 简单的低通滤波
        derivative = 0.6f * derivative + 0.4f * (pid->prev_error / dt);
    }
    
    // PID输出计算
    float output = pid->kp * error + 
                   pid->ki * pid->integral + 
                   pid->kd * derivative;
    
    // 输出限幅
    if (output > pid->output_limit) {
        output = pid->output_limit;
    } else if (output < -pid->output_limit) {
        output = -pid->output_limit;
    }
    
    // 更新状态
    pid->prev_error = error;
    pid->last_time = current_time;
    
    return output;
}

void pid_reset(pid_controller_t* pid) {
    if (pid == NULL) {
        return;
    }
    
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->last_time = 0;
}

// ================================================
// 辅助函数实现
// ================================================

// 计算两点距离（步数）
static float calculate_distance_steps(float x1, float y1, float x2, float y2) {
    float dx = x2 - x1;
    float dy = y2 - y1;
    return sqrtf(dx*dx + dy*dy);
}

// 限制速度值
static float limit_speed(float speed_rpm, float min_rpm, float max_rpm) {
    if (speed_rpm > max_rpm) return max_rpm;
    if (speed_rpm < -max_rpm) return -max_rpm;
    if (fabsf(speed_rpm) < min_rpm) {
        return (speed_rpm > 0) ? min_rpm : -min_rpm;
    }
    return speed_rpm;
}

float rpm_to_steps_per_sec(float rpm, float steps_per_rev) {
    return (rpm * steps_per_rev) / 60.0f;
}

float steps_per_sec_to_rpm(float steps_per_sec, float steps_per_rev) {
    if (steps_per_rev == 0) {
        return 0.0f;
    }
    return (steps_per_sec * 60.0f) / steps_per_rev;
}

// 从电机驱动器获取当前位置（开环控制）
static void get_current_position_from_motors(gimbal_tracker_t* tracker) {
    if (tracker == NULL || tracker->motor_handle == NULL) {
        return;
    }
    
    // 从电机驱动器获取当前位置（步数）
    tracker->current_x = (float)triple_motor_get_position(tracker->motor_handle, tracker->motor_x_id);
    tracker->current_y = (float)triple_motor_get_position(tracker->motor_handle, tracker->motor_y_id);
}

// ================================================
// 云台追踪器函数实现
// ================================================

gimbal_tracker_t* gimbal_tracker_create(triple_motor_handle_t motor_handle, 
                                       motor_id_t motor_x_id, motor_id_t motor_y_id,
                                       float steps_per_degree_x, float steps_per_degree_y) {
    if (motor_handle == NULL) {
        ESP_LOGE(TAG, "Motor handle is NULL");
        return NULL;
    }
    
    gimbal_tracker_t* tracker = (gimbal_tracker_t*)malloc(sizeof(gimbal_tracker_t));
    if (tracker == NULL) {
        ESP_LOGE(TAG, "Failed to allocate tracker memory");
        return NULL;
    }
    
    // 初始化基本参数
    tracker->motor_handle = motor_handle;
    tracker->motor_x_id = motor_x_id;
    tracker->motor_y_id = motor_y_id;
    
    tracker->steps_per_degree_x = steps_per_degree_x;
    tracker->steps_per_degree_y = steps_per_degree_y;
    
    // 默认目标位置
    tracker->target_x = 0.0f;
    tracker->target_y = 0.0f;
    tracker->current_x = 0.0f;
    tracker->current_y = 0.0f;
    tracker->velocity_x = 0.0f;
    tracker->velocity_y = 0.0f;
    
    // 控制参数
    tracker->dead_zone = 5.0f;          // 5步的死区
    tracker->max_speed_rpm = 300.0f;    // 最大300 RPM
    tracker->min_speed_rpm = 10.0f;     // 最小10 RPM
    tracker->accel_limit = 1000.0f;     // 加速度限制
    
    // 状态标志
    tracker->enabled = false;
    tracker->tracking = false;
    tracker->position_reached = true;
    
    // 编码器分辨率
    tracker->encoder_resolution_x = steps_per_degree_x;
    tracker->encoder_resolution_y = steps_per_degree_y;
    
    // 调试统计
    tracker->update_count = 0;
    tracker->max_error_x = 0.0f;
    tracker->max_error_y = 0.0f;
    
    // 初始化PID控制器
    float sample_time = 0.01f; // 10ms采样周期
    float output_limit = 500.0f; // 输出限幅
    
    // X轴PID
    pid_init(&tracker->pid_x, 
            2.0f,   // Kp
            0.05f,  // Ki
            0.1f,   // Kd
            output_limit,
            100.0f, // 积分限幅
            sample_time);
    
    // Y轴PID
    pid_init(&tracker->pid_y,
            1.5f,   // Kp
            0.03f,  // Ki
            0.08f,  // Kd
            output_limit,
            100.0f, // 积分限幅
            sample_time);
    
    ESP_LOGI(TAG, "Gimbal tracker created successfully");
    ESP_LOGI(TAG, "X steps/deg: %.2f, Y steps/deg: %.2f", 
             steps_per_degree_x, steps_per_degree_y);
    
    return tracker;
}

esp_err_t gimbal_tracker_enable(gimbal_tracker_t* tracker, bool enable) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->enabled = enable;
    
    // 同时启用/禁用电机
    if (enable) {
        triple_motor_enable(tracker->motor_handle, tracker->motor_x_id, true);
        triple_motor_enable(tracker->motor_handle, tracker->motor_y_id, true);
        
        // 重置PID控制器
        pid_reset(&tracker->pid_x);
        pid_reset(&tracker->pid_y);
        
        ESP_LOGI(TAG, "Tracker enabled");
    } else {
        // 停止电机
        triple_motor_stop(tracker->motor_handle, tracker->motor_x_id, false);
        triple_motor_stop(tracker->motor_handle, tracker->motor_y_id, false);
        
        tracker->tracking = false;
        ESP_LOGI(TAG, "Tracker disabled");
    }
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_set_target_angle(gimbal_tracker_t* tracker, float angle_x, float angle_y) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // 转换为步数
    tracker->target_x = angle_x * tracker->steps_per_degree_x;
    tracker->target_y = angle_y * tracker->steps_per_degree_y;
    
    tracker->position_reached = false;
    tracker->tracking = true;
    
    ESP_LOGI(TAG, "Target set to: X=%.2f° (%d steps), Y=%.2f° (%d steps)",
             angle_x, (int)tracker->target_x,
             angle_y, (int)tracker->target_y);
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_set_target_steps(gimbal_tracker_t* tracker, int32_t steps_x, int32_t steps_y) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->target_x = (float)steps_x;
    tracker->target_y = (float)steps_y;
    
    tracker->position_reached = false;
    tracker->tracking = true;
    
    //ESP_LOGI(TAG, "Target set to: X=%d steps, Y=%d steps", steps_x, steps_y);
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_update_position(gimbal_tracker_t* tracker, float pos_x, float pos_y) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->current_x = pos_x;
    tracker->current_y = pos_y;
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_update(gimbal_tracker_t* tracker) {
    if (tracker == NULL || !tracker->enabled || !tracker->tracking) {
        return ESP_ERR_INVALID_STATE;
    }
    
    uint32_t current_time = esp_timer_get_time() / 1000; // 当前时间（毫秒）
    
    // 1. 获取当前位置
    get_current_position_from_motors(tracker);
    
    // 2. 计算位置误差（步数）
    float error_x = tracker->target_x - tracker->current_x;
    float error_y = tracker->target_y - tracker->current_y;
    
    // 更新最大误差统计
    if (fabsf(error_x) > tracker->max_error_x) {
        tracker->max_error_x = fabsf(error_x);
    }
    if (fabsf(error_y) > tracker->max_error_y) {
        tracker->max_error_y = fabsf(error_y);
    }
    
    // 3. 计算总距离误差
    float distance_error = calculate_distance_steps(
        tracker->current_x, tracker->current_y,
        tracker->target_x, tracker->target_y
    );
    
    // 4. 检查是否到达目标位置（死区判断）
    if (distance_error < tracker->dead_zone) {
        if (!tracker->position_reached) {
            ESP_LOGI(TAG, "Position reached! Error: X=%.1f, Y=%.1f steps", 
                    error_x, error_y);
            
            // 停止电机
            triple_motor_stop(tracker->motor_handle, tracker->motor_x_id, false);
            triple_motor_stop(tracker->motor_handle, tracker->motor_y_id, false);
            
            tracker->position_reached = true;
            tracker->velocity_x = 0.0f;
            tracker->velocity_y = 0.0f;
            
            // 重置PID积分项
            pid_reset(&tracker->pid_x);
            pid_reset(&tracker->pid_y);
        }
        return ESP_OK;
    } else {
        tracker->position_reached = false;
    }
    
    // 5. 使用PID计算控制输出（速度指令，步数/秒）
    float speed_x_steps = pid_update(&tracker->pid_x, error_x, current_time);
    float speed_y_steps = pid_update(&tracker->pid_y, error_y, current_time);
    
    // 6. 添加前馈控制
    const float FEEDFORWARD_GAIN = 0.3f;
    const float LARGE_ERROR_THRESHOLD = 50.0f; // 步数
    
    if (distance_error > LARGE_ERROR_THRESHOLD) {
        // 归一化方向向量
        float dir_x = error_x / distance_error;
        float dir_y = error_y / distance_error;
        
        // 添加前馈控制项
        speed_x_steps += dir_x * FEEDFORWARD_GAIN * distance_error;
        speed_y_steps += dir_y * FEEDFORWARD_GAIN * distance_error;
    }
    
    // 7. 将速度转换为RPM并限制范围
    // 假设电机配置
    float steps_per_rev_x = 200.0f * 16.0f; // 假设：200步/转 * 16细分
    float steps_per_rev_y = 200.0f * 16.0f;
    
    float speed_x_rpm = steps_per_sec_to_rpm(speed_x_steps, steps_per_rev_x);
    float speed_y_rpm = steps_per_sec_to_rpm(speed_y_steps, steps_per_rev_y);
    
    // 限制速度范围
    speed_x_rpm = limit_speed(speed_x_rpm, tracker->min_speed_rpm, tracker->max_speed_rpm);
    speed_y_rpm = limit_speed(speed_y_rpm, tracker->min_speed_rpm, tracker->max_speed_rpm);
    
    // 8. 设置电机速度和方向
    bool dir_x = (speed_x_rpm > 0);
    bool dir_y = (speed_y_rpm > 0);
    
    triple_motor_set_direction(tracker->motor_handle, tracker->motor_x_id, dir_x);
    triple_motor_set_direction(tracker->motor_handle, tracker->motor_y_id, dir_y);
    
    // 设置速度（绝对值）
    uint32_t abs_speed_x_rpm = (uint32_t)fabsf(speed_x_rpm);
    uint32_t abs_speed_y_rpm = (uint32_t)fabsf(speed_y_rpm);
    
    // 如果速度很小，使用最小速度
    if (abs_speed_x_rpm < tracker->min_speed_rpm) {
        abs_speed_x_rpm = (uint32_t)tracker->min_speed_rpm;
    }
    if (abs_speed_y_rpm < tracker->min_speed_rpm) {
        abs_speed_y_rpm = (uint32_t)tracker->min_speed_rpm;
    }
    
    // 设置电机速度
    esp_err_t err_x = triple_motor_set_speed(tracker->motor_handle, tracker->motor_x_id, abs_speed_x_rpm);
    esp_err_t err_y = triple_motor_set_speed(tracker->motor_handle, tracker->motor_y_id, abs_speed_y_rpm);
    
    if (err_x != ESP_OK || err_y != ESP_OK) {
        ESP_LOGW(TAG, "Failed to set motor speeds");
    }
    
    // 9. 启动连续运动
    // 需要根据电机驱动器的具体实现调用适当的函数
    // 这里假设需要调用move函数来启动连续运动
    if (abs_speed_x_rpm > 0) {
        triple_motor_move(tracker->motor_handle, tracker->motor_x_id, INT32_MAX); // 大数值表示连续运动
    }
    if (abs_speed_y_rpm > 0) {
        triple_motor_move(tracker->motor_handle, tracker->motor_y_id, INT32_MAX);
    }
    
    // 10. 更新内部速度记录
    tracker->velocity_x = speed_x_rpm;
    tracker->velocity_y = speed_y_rpm;
    
    // 11. 更新统计
    tracker->update_count++;
    
    // 调试输出
    if (tracker->update_count % 100 == 0) {
        ESP_LOGD(TAG, "Pos: X=%.0f/%.0f, Y=%.0f/%.0f | Err: X=%.1f, Y=%.1f | Speed: X=%.0f, Y=%.0f RPM",
                tracker->current_x, tracker->target_x,
                tracker->current_y, tracker->target_y,
                error_x, error_y,
                speed_x_rpm, speed_y_rpm);
    }
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_move_smooth(gimbal_tracker_t* tracker, float angle_x, float angle_y, 
                                    float max_speed_rpm, float acceleration_rpm_s) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // 保存原始参数
    float original_max_speed = tracker->max_speed_rpm;
    
    // 临时设置参数
    tracker->max_speed_rpm = max_speed_rpm;
    
    // 设置目标
    esp_err_t err = gimbal_tracker_set_target_angle(tracker, angle_x, angle_y);
    
    // 恢复原始参数
    tracker->max_speed_rpm = original_max_speed;
    
    return err;
}

esp_err_t gimbal_tracker_get_status(gimbal_tracker_t* tracker, 
                                   float* error_x, float* error_y,
                                   float* velocity_x, float* velocity_y,
                                   bool* position_reached) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (error_x) *error_x = tracker->target_x - tracker->current_x;
    if (error_y) *error_y = tracker->target_y - tracker->current_y;
    if (velocity_x) *velocity_x = tracker->velocity_x;
    if (velocity_y) *velocity_y = tracker->velocity_y;
    if (position_reached) *position_reached = tracker->position_reached;
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_tune_pid(gimbal_tracker_t* tracker, 
                                 float kp_x, float ki_x, float kd_x,
                                 float kp_y, float ki_y, float kd_y) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->pid_x.kp = kp_x;
    tracker->pid_x.ki = ki_x;
    tracker->pid_x.kd = kd_x;
    
    tracker->pid_y.kp = kp_y;
    tracker->pid_y.ki = ki_y;
    tracker->pid_y.kd = kd_y;
    
    // 重置PID控制器
    pid_reset(&tracker->pid_x);
    pid_reset(&tracker->pid_y);
    
    ESP_LOGI(TAG, "PID parameters tuned: X[%.2f, %.2f, %.2f], Y[%.2f, %.2f, %.2f]",
            kp_x, ki_x, kd_x, kp_y, ki_y, kd_y);
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_set_params(gimbal_tracker_t* tracker,
                                   float dead_zone_steps,
                                   float max_speed_rpm,
                                   float min_speed_rpm) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->dead_zone = dead_zone_steps;
    tracker->max_speed_rpm = max_speed_rpm;
    tracker->min_speed_rpm = min_speed_rpm;
    
    ESP_LOGI(TAG, "Control params set: dead_zone=%.1f, max_speed=%.0f, min_speed=%.0f",
            dead_zone_steps, max_speed_rpm, min_speed_rpm);
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_stop(gimbal_tracker_t* tracker) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    tracker->tracking = false;
    
    // 停止电机
    triple_motor_stop(tracker->motor_handle, tracker->motor_x_id, false);
    triple_motor_stop(tracker->motor_handle, tracker->motor_y_id, false);
    
    // 重置PID
    pid_reset(&tracker->pid_x);
    pid_reset(&tracker->pid_y);
    
    tracker->velocity_x = 0.0f;
    tracker->velocity_y = 0.0f;
    
    ESP_LOGI(TAG, "Tracking stopped");
    
    return ESP_OK;
}

esp_err_t gimbal_tracker_destroy(gimbal_tracker_t* tracker) {
    if (tracker == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // 停止追踪
    gimbal_tracker_stop(tracker);
    
    // 禁用电机
    triple_motor_enable(tracker->motor_handle, tracker->motor_x_id, false);
    triple_motor_enable(tracker->motor_handle, tracker->motor_y_id, false);
    
    // 输出统计信息
    ESP_LOGI(TAG, "Tracker destroyed. Stats: updates=%" PRIu32 ", max_error_x=%.1f, max_error_y=%.1f",
            tracker->update_count, tracker->max_error_x, tracker->max_error_y);
    
    // 释放内存
    free(tracker);
    
    return ESP_OK;
}

float gimbal_tracker_get_distance_angle(gimbal_tracker_t* tracker) {
    if (tracker == NULL) {
        return 0.0f;
    }
    
    float dx = (tracker->target_x - tracker->current_x) / tracker->steps_per_degree_x;
    float dy = (tracker->target_y - tracker->current_y) / tracker->steps_per_degree_y;
    return sqrtf(dx*dx + dy*dy);
}

float gimbal_tracker_get_distance_steps(gimbal_tracker_t* tracker) {
    if (tracker == NULL) {
        return 0.0f;
    }
    
    return calculate_distance_steps(
        tracker->current_x, tracker->current_y,
        tracker->target_x, tracker->target_y
    );
}
#ifndef __FY_SETC_E4_DRIVER_H__
#define __FY_SETC_E4_DRIVER_H__

#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// 注意：不要在头文件中定义TAG，避免重复定义
// #define TAG "TRIPLE_MOTOR"

#define NUM_MOTORS 3

// 电机模式枚举（针对2相驱动）
typedef enum {
    MODE_2PHASE_FULL_STEP = 0,      // 2相全步进模式
} motor_mode_t;

// 电机ID
typedef enum {
    MOTOR_1 = 0,  // 第一个电机
    MOTOR_2,      // 第二个电机
    MOTOR_3       // 第三个电机
} motor_id_t;

// 电机配置结构（A4988驱动）
typedef struct {
    motor_id_t id;                  // 电机ID
    const char *name;              // 电机名称
    
    // 2相驱动器引脚（A4988）
    gpio_num_t step_pin;           // STEP引脚
    gpio_num_t dir_pin;            // DIR引脚
    gpio_num_t enable_pin;         // ENABLE引脚（可选）
    
    // 可选引脚
    gpio_num_t sleep_pin;          // SLEEP引脚（可选）
    gpio_num_t reset_pin;          // RESET引脚（可选）
    
    // 电机参数
    uint32_t base_steps;           // 基础步数/转（如200）
    uint32_t gear_ratio;           // 减速比（如1:1）
    uint32_t total_steps_rev;      // 总步数/转（base_steps * gear_ratio）
    
    // 速度参数
    uint32_t max_rpm;              // 最大转速（RPM）
    uint32_t min_rpm;              // 最小转速（RPM）
    uint32_t default_speed;        // 默认速度（RPM）
    uint32_t homing_speed;         // 归零速度（RPM）
    
    // 加速度参数
    uint32_t acceleration;         // 加速度（steps/sec²）
    uint32_t deceleration;         // 减速度（steps/sec²）
    
    // 初始设置
    motor_mode_t default_mode;     // 默认模式（固定为全步进）
    bool reverse_direction;        // 反向方向
    bool enable_at_start;          // 启动时使能
    
    // 位置限制
    int32_t soft_limit_min;        // 软限位最小值
    int32_t soft_limit_max;        // 软限位最大值
    bool use_soft_limit;           // 是否使用软限位
} motor_config_2p4p_t;

// 电机状态结构
typedef struct {
    motor_id_t id;                 // 电机ID
    const char *name;             // 电机名称
    
    // 位置信息
    int32_t current_position;     // 当前位置（步数）
    int32_t target_position;      // 目标位置（步数）
    int32_t steps_remaining;      // 剩余步数
    
    // 速度信息
    uint32_t current_rpm;         // 当前转速（RPM）
    uint32_t target_rpm;          // 目标转速（RPM）
    uint32_t current_steps_sec;   // 当前步频（steps/sec）
    
    // 控制状态
    bool direction;               // 方向：true=正向/顺时针
    bool enabled;                 // 使能状态
    motor_mode_t mode;            // 当前模式
    
    // 定时器
    esp_timer_handle_t step_timer; // 步进定时器
    uint64_t step_interval_us;    // 步进间隔（微秒）
    uint64_t min_interval_us;     // 最小间隔（微秒）
    uint64_t max_interval_us;     // 最大间隔（微秒）
    
    // 运动状态
    bool is_moving;               // 是否在移动
    bool is_accelerating;         // 是否在加速
    bool is_decelerating;         // 是否在减速
    bool homing;                  // 是否在归零
    
    // 错误状态
    bool error;                   // 错误标志
    uint32_t error_code;          // 错误代码
} motor_status_t;

// 三电机系统句柄（前向声明）
typedef struct triple_motor_system_t *triple_motor_handle_t;

// ==================== API函数 ====================

/**
 * @brief 创建三电机系统
 * @param configs 三个电机的配置数组
 * @return triple_motor_handle_t 系统句柄，失败返回NULL
 */
triple_motor_handle_t triple_motor_create(const motor_config_2p4p_t configs[NUM_MOTORS]);

/**
 * @brief 初始化三电机系统
 * @param handle 系统句柄
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_init(triple_motor_handle_t handle);

/**
 * @brief 使能/禁用单个电机
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param enable true=使能，false=禁用
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_enable(triple_motor_handle_t handle, motor_id_t motor_id, bool enable);

/**
 * @brief 使能/禁用所有电机
 * @param handle 系统句柄
 * @param enable true=使能，false=禁用
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_enable_all(triple_motor_handle_t handle, bool enable);

/**
 * @brief 设置电机方向
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param clockwise true=顺时针，false=逆时针
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_set_direction(triple_motor_handle_t handle, motor_id_t motor_id, bool clockwise);

/**
 * @brief 设置电机速度
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param rpm 转速（RPM）
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_set_speed(triple_motor_handle_t handle, motor_id_t motor_id, uint32_t rpm);

/**
 * @brief 相对移动
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param steps 移动步数（正数向前，负数向后）
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_move(triple_motor_handle_t handle, motor_id_t motor_id, int32_t steps);

/**
 * @brief 绝对位置移动
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param position 目标位置（步数）
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_move_to(triple_motor_handle_t handle, motor_id_t motor_id, int32_t position);

/**
 * @brief 停止电机
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param immediate true=立即停止，false=平滑停止
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_stop(triple_motor_handle_t handle, motor_id_t motor_id, bool immediate);

/**
 * @brief 停止所有电机
 * @param handle 系统句柄
 * @param immediate true=立即停止，false=平滑停止
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_stop_all(triple_motor_handle_t handle, bool immediate);

/**
 * @brief 电机归零
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param limit_pin 限位开关引脚
 * @param active_low true=低电平有效，false=高电平有效
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_home(triple_motor_handle_t handle, motor_id_t motor_id, 
                           gpio_num_t limit_pin, bool active_low);

/**
 * @brief 获取电机状态
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @param status 状态输出指针
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_get_status(triple_motor_handle_t handle, motor_id_t motor_id, motor_status_t *status);

/**
 * @brief 获取电机当前位置
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @return int32_t 当前位置（步数）
 */
int32_t triple_motor_get_position(triple_motor_handle_t handle, motor_id_t motor_id);

/**
 * @brief 设置当前位置为零点
 * @param handle 系统句柄
 * @param motor_id 电机ID
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_set_zero(triple_motor_handle_t handle, motor_id_t motor_id);

/**
 * @brief 同步移动多个电机
 * @param handle 系统句柄
 * @param motor_ids 电机ID数组
 * @param steps 步数数组
 * @param num_motors 电机数量
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_move_sync(triple_motor_handle_t handle, motor_id_t motor_ids[], 
                                int32_t steps[], uint8_t num_motors);

/**
 * @brief 销毁三电机系统，释放资源
 * @param handle 系统句柄
 * @return esp_err_t 错误代码
 */
esp_err_t triple_motor_destroy(triple_motor_handle_t handle);

#ifdef __cplusplus
}
#endif

#endif /* __FY_SETC_E4_DRIVER_H__ */
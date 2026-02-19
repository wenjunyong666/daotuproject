#ifndef __FYSETC_E4_TRIPLE_CONFIG_H__
#define __FYSETC_E4_TRIPLE_CONFIG_H__

#include "fysetc_e4_driver.h"
#include "sdkconfig.h"

// ==================== 驱动模式配置 ====================
// 根据menuconfig选择的驱动模式自动配置

#ifdef CONFIG_DRIVER_STEP_DIR
    // STEP/DIR模式：A4988/DRV8825/TMC2208驱动
    // 适用于：NEMA17、改装28BYJ-48
    #define DRIVER_MODE_STEP_DIR    1
    #define DRIVER_MODE_4PHASE      0
#elif defined(CONFIG_DRIVER_4PHASE_GPIO)
    // 4相GPIO直接控制模式：ULN2003驱动
    // 适用于：标准28BYJ-48（4相5线）
    #define DRIVER_MODE_STEP_DIR    0
    #define DRIVER_MODE_4PHASE      1
#else
    // 默认使用STEP/DIR模式
    #define DRIVER_MODE_STEP_DIR    1
    #define DRIVER_MODE_4PHASE      0
#endif

// ==================== STEP/DIR模式配置 ====================
#if DRIVER_MODE_STEP_DIR

// 控制改装后的28BYJ-48电机（2相4线双极性）+ A4988驱动

// 电机1引脚（X轴）
#define MOTOR1_STEP_PIN     CONFIG_MOTOR_X_STEP_PIN
#define MOTOR1_DIR_PIN      CONFIG_MOTOR_X_DIR_PIN
#define MOTOR1_ENABLE_PIN   CONFIG_MOTOR_X_ENABLE_PIN
#define MOTOR1_LIMIT_MIN    GPIO_NUM_1
#define MOTOR1_LIMIT_MAX    GPIO_NUM_3

// 电机2引脚（Y轴）
#define MOTOR2_STEP_PIN     CONFIG_MOTOR_Y_STEP_PIN
#define MOTOR2_DIR_PIN      CONFIG_MOTOR_Y_DIR_PIN
#define MOTOR2_ENABLE_PIN   CONFIG_MOTOR_Y_ENABLE_PIN
#define MOTOR2_LIMIT_MIN    GPIO_NUM_6
#define MOTOR2_LIMIT_MAX    GPIO_NUM_7

// 电机3引脚（Z轴）
#define MOTOR3_STEP_PIN     CONFIG_MOTOR_Z_STEP_PIN
#define MOTOR3_DIR_PIN      CONFIG_MOTOR_Z_DIR_PIN
#define MOTOR3_ENABLE_PIN   CONFIG_MOTOR_Z_ENABLE_PIN
#define MOTOR3_LIMIT_MIN    GPIO_NUM_8
#define MOTOR3_LIMIT_MAX    GPIO_NUM_9

// 改装28BYJ-48 + A4988 配置
#define BYJ48_STEPS_PER_REV  32      // 电机本身：32步/圈（全步）
#define BYJ48_GEAR_RATIO     64      // 减速比：1:64
#define BYJ48_TOTAL_STEPS    2048    // 输出轴：2048步/圈（全步）

// 速度限制（从menuconfig读取）
#define BYJ48_MAX_RPM       CONFIG_MOTOR_MAX_SPEED
#define BYJ48_MIN_RPM       1
#define BYJ48_DEFAULT_SPEED CONFIG_MOTOR_DEFAULT_SPEED
#define BYJ48_HOMING_SPEED  3
#define BYJ48_ACCELERATION  CONFIG_MOTOR_ACCELERATION
#define BYJ48_DECELERATION  CONFIG_MOTOR_ACCELERATION

// ==================== 4相GPIO模式配置 ====================
#elif DRIVER_MODE_4PHASE

// 标准28BYJ-48（4相5线单极性）+ ULN2003驱动

// 电机1引脚（X轴）- 4相
#define MOTOR1_IN1_PIN      CONFIG_MOTOR_X_IN1_PIN
#define MOTOR1_IN2_PIN      CONFIG_MOTOR_X_IN2_PIN
#define MOTOR1_IN3_PIN      CONFIG_MOTOR_X_IN3_PIN
#define MOTOR1_IN4_PIN      CONFIG_MOTOR_X_IN4_PIN
#define MOTOR1_LIMIT_MIN    GPIO_NUM_1
#define MOTOR1_LIMIT_MAX    GPIO_NUM_3

// 电机2引脚（Y轴）- 4相
#define MOTOR2_IN1_PIN      CONFIG_MOTOR_Y_IN1_PIN
#define MOTOR2_IN2_PIN      CONFIG_MOTOR_Y_IN2_PIN
#define MOTOR2_IN3_PIN      CONFIG_MOTOR_Y_IN3_PIN
#define MOTOR2_IN4_PIN      CONFIG_MOTOR_Y_IN4_PIN
#define MOTOR2_LIMIT_MIN    GPIO_NUM_6
#define MOTOR2_LIMIT_MAX    GPIO_NUM_7

// 电机3引脚（Z轴）- 4相
#define MOTOR3_IN1_PIN      CONFIG_MOTOR_Z_IN1_PIN
#define MOTOR3_IN2_PIN      CONFIG_MOTOR_Z_IN2_PIN
#define MOTOR3_IN3_PIN      CONFIG_MOTOR_Z_IN3_PIN
#define MOTOR3_IN4_PIN      CONFIG_MOTOR_Z_IN4_PIN
#define MOTOR3_LIMIT_MIN    GPIO_NUM_8
#define MOTOR3_LIMIT_MAX    GPIO_NUM_9

// 标准28BYJ-48配置
#define BYJ48_STEPS_PER_REV  64      // 4相半步：64步/圈（内部）
#define BYJ48_GEAR_RATIO     64      // 减速比：1:64
#define BYJ48_TOTAL_STEPS    4096    // 输出轴：4096步/圈

// 速度限制（从menuconfig读取）
#define BYJ48_MAX_RPM       CONFIG_MOTOR_MAX_SPEED
#define BYJ48_MIN_RPM       1
#define BYJ48_DEFAULT_SPEED CONFIG_MOTOR_DEFAULT_SPEED
#define BYJ48_HOMING_SPEED  5
#define BYJ48_ACCELERATION  CONFIG_MOTOR_ACCELERATION
#define BYJ48_DECELERATION  CONFIG_MOTOR_ACCELERATION

#endif // DRIVER_MODE

// ==================== 创建电机配置函数 ====================

#if DRIVER_MODE_STEP_DIR

// STEP/DIR模式配置
static inline void create_triple_motor_config(motor_config_2p4p_t configs[NUM_MOTORS])
{
    // 电机1配置（X轴）
    configs[MOTOR_1] = (motor_config_2p4p_t){
        .id = MOTOR_1,
        .name = "Motor_X",
        .step_pin = MOTOR1_STEP_PIN,
        .dir_pin = MOTOR1_DIR_PIN,
        .enable_pin = MOTOR1_ENABLE_PIN,
        .sleep_pin = GPIO_NUM_NC,
        .reset_pin = GPIO_NUM_NC,
        .base_steps = BYJ48_STEPS_PER_REV,
        .gear_ratio = BYJ48_GEAR_RATIO,
        .max_rpm = BYJ48_MAX_RPM,
        .min_rpm = BYJ48_MIN_RPM,
        .default_speed = BYJ48_DEFAULT_SPEED,
        .homing_speed = BYJ48_HOMING_SPEED,
        .acceleration = BYJ48_ACCELERATION,
        .deceleration = BYJ48_DECELERATION,
        .default_mode = MODE_2PHASE_FULL_STEP,
        .reverse_direction = false,
        .enable_at_start = false,
        .soft_limit_min = 0,
        .soft_limit_max = 200000,
        .use_soft_limit = true
    };

    // 电机2配置（Y轴）
    configs[MOTOR_2] = (motor_config_2p4p_t){
        .id = MOTOR_2,
        .name = "Motor_Y",
        .step_pin = MOTOR2_STEP_PIN,
        .dir_pin = MOTOR2_DIR_PIN,
        .enable_pin = MOTOR2_ENABLE_PIN,
        .sleep_pin = GPIO_NUM_NC,
        .reset_pin = GPIO_NUM_NC,
        .base_steps = BYJ48_STEPS_PER_REV,
        .gear_ratio = BYJ48_GEAR_RATIO,
        .max_rpm = BYJ48_MAX_RPM,
        .min_rpm = BYJ48_MIN_RPM,
        .default_speed = BYJ48_DEFAULT_SPEED,
        .homing_speed = BYJ48_HOMING_SPEED,
        .acceleration = BYJ48_ACCELERATION,
        .deceleration = BYJ48_DECELERATION,
        .default_mode = MODE_2PHASE_FULL_STEP,
        .reverse_direction = false,
        .enable_at_start = false,
        .soft_limit_min = 0,
        .soft_limit_max = 200000,
        .use_soft_limit = true
    };

    // 电机3配置（Z轴）
    configs[MOTOR_3] = (motor_config_2p4p_t){
        .id = MOTOR_3,
        .name = "Motor_Z",
        .step_pin = MOTOR3_STEP_PIN,
        .dir_pin = MOTOR3_DIR_PIN,
        .enable_pin = MOTOR3_ENABLE_PIN,
        .sleep_pin = GPIO_NUM_NC,
        .reset_pin = GPIO_NUM_NC,
        .base_steps = BYJ48_STEPS_PER_REV,
        .gear_ratio = BYJ48_GEAR_RATIO,
        .max_rpm = BYJ48_MAX_RPM,
        .min_rpm = BYJ48_MIN_RPM,
        .default_speed = BYJ48_DEFAULT_SPEED,
        .homing_speed = BYJ48_HOMING_SPEED,
        .acceleration = BYJ48_ACCELERATION,
        .deceleration = BYJ48_DECELERATION,
        .default_mode = MODE_2PHASE_FULL_STEP,
        .reverse_direction = false,
        .enable_at_start = false,
        .soft_limit_min = -100000,
        .soft_limit_max = 100000,
        .use_soft_limit = false
    };
}

#elif DRIVER_MODE_4PHASE

// 4相GPIO模式配置（当前代码库主要支持STEP/DIR，4相模式需要额外实现）
#warning "4-Phase GPIO mode selected but not fully implemented. Falling back to STEP/DIR compatible configuration."

// 提供占位配置
static inline void create_triple_motor_config(motor_config_2p4p_t configs[NUM_MOTORS])
{
    // TODO: 完整的4相驱动实现需要：
    // 1. 不同的数据结构（4个GPIO引脚）
    // 2. 相位表驱动逻辑
    // 3. 步进序列生成
    // 当前代码仅提供基本框架
}

#endif // DRIVER_MODE

#endif /* __FYSETC_E4_TRIPLE_CONFIG_H__ */

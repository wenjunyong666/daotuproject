#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include <inttypes.h>

// 包含步进电机组件
#include "fysetc_e4_driver.h"  // 添加这一行，包含电机驱动头文件

#define MAIN_TAG "MAIN_APP"

//  //引脚定义 - 根据你的接线修改
// #define PULSE_PIN     GPIO_NUM_27
// #define DIR_PIN       GPIO_NUM_26
// #define ENABLE_PIN    GPIO_NUM_25
// #define TAG "APP"
// void app_main(void)
// {
//     ESP_LOGI(TAG, "=== 基础脉冲发生器 ===");
    
//     // 1. 配置GPIO
//     gpio_config_t io_conf = {
//         .pin_bit_mask = (1ULL << PULSE_PIN) | (1ULL << DIR_PIN) | (1ULL << ENABLE_PIN),
//         .mode = GPIO_MODE_OUTPUT,
//         .pull_up_en = GPIO_PULLUP_DISABLE,
//         .pull_down_en = GPIO_PULLDOWN_DISABLE,
//         .intr_type = GPIO_INTR_DISABLE
//     };
//     gpio_config(&io_conf);
    
//     // 2. 初始状态
//     gpio_set_level(ENABLE_PIN, 0);  // 使能电机 (A4988: 0=使能)
//     gpio_set_level(DIR_PIN, 1);     // 设置方向 (1=正转)
//     gpio_set_level(PULSE_PIN, 0);   // 初始低电平
    
//    ESP_LOGI(TAG, "电机已使能，方向: 正转");
//     ESP_LOGI(TAG, "开始连续脉冲...");
//     ESP_LOGI(TAG, "频率: 约200Hz (5ms周期)");
//     ESP_LOGI(TAG, "按EN按钮停止");
    
//     // 3. 连续脉冲循环
//     uint32_t pulse_count = 0;
//     while (1) {
//         // 产生一个脉冲
//         gpio_set_level(PULSE_PIN, 1);      // 上升沿
//         esp_rom_delay_us(30);               // 高电平宽度 5us
//         gpio_set_level(PULSE_PIN, 0);      // 下降沿
//         esp_rom_delay_us(30);
//         pulse_count++;
        
//         // 每1000个脉冲打印一次
//         if (pulse_count % 1000 == 0) {
//             ESP_LOGI(TAG, "已发送 %lu 个脉冲", pulse_count);
//         }
        
//         // 脉冲间隔 (控制频率)
//         // 5ms间隔 = 200Hz
//         // 10ms间隔 = 100Hz
//         // 20ms间隔 = 50Hz
//         //vTaskDelay(5);      // 5ms间隔
//     }
// }
//在main.c中测试
void app_main(void)
{
    ESP_LOGI("TEST", "=== Basic 2-Phase Motor Test ===");
    
    // 创建最简单的2相步进电机配置
    motor_config_2p4p_t configs[NUM_MOTORS] = {
        {
            .id = 0,
            .name = "BasicMotor",
            .step_pin = GPIO_NUM_27,      // STEP引脚
            .dir_pin = GPIO_NUM_26,       // DIR引脚
            .enable_pin = GPIO_NUM_25,    // ENABLE引脚
            .base_steps = 32,            // 200步/圈（全步进）
            .gear_ratio = 64,              // 无减速比
            .default_speed = 20,          // 60 RPM
            .min_rpm = 1,
            .max_rpm = 2000,
            .acceleration = 1000,
            .deceleration = 1000,
            .reverse_direction = false,
            .use_soft_limit = false
        }
    };
        
    // 创建和初始化电机系统
    triple_motor_handle_t handle = triple_motor_create(configs);
    triple_motor_init(handle);
    
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // 使能电机
    ESP_LOGI("TEST", "Enabling motor...");
    triple_motor_enable(handle, 0, true);
    
    vTaskDelay(pdMS_TO_TICKS(100));
    while(1){
    // 向前移动1圈（200步）
    ESP_LOGI("TEST", "Moving 200 steps forward (1 revolution)...");
    triple_motor_move(handle, 0, 20000);
    
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    // 向后移动1圈
    ESP_LOGI("TEST", "Moving 200 steps backward...");
    triple_motor_move(handle, 0, -20000);
    
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    // 测试不同的速度
    ESP_LOGI("TEST", "Setting speed to 30 RPM...");
        triple_motor_set_speed(handle, 0, 2000);
    
    ESP_LOGI("TEST", "Moving 100 steps at 30 RPM...");
    triple_motor_move(handle, 0, 50000);
    
    vTaskDelay(pdMS_TO_TICKS(30000));
    
    // 停止并禁用
    ESP_LOGI("TEST", "Stopping motor...");
    triple_motor_stop(handle, 0, true);
    
    vTaskDelay(pdMS_TO_TICKS(100));
    
    ESP_LOGI("TEST", "Disabling motor...");
    triple_motor_enable(handle, 0, false);
    
    ESP_LOGI("TEST", "Test completed!");}
}

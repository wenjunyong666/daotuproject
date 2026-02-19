#include "fysetc_e4_driver.h"
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include "esp_rom_gpio.h"
#include "freertos/semphr.h"

// 标签定义
static const char *TAG = "TRIPLE_MOTOR";

// 内部结构定义
typedef struct motor_internal_t {
    motor_config_2p4p_t config;      // 配置
    motor_status_t status;           // 状态
    
    // 控制任务
    TaskHandle_t control_task;
    QueueHandle_t command_queue;
    SemaphoreHandle_t mutex;
    SemaphoreHandle_t timer_stop_semaphore;
    
    // 加速度控制
    uint32_t acceleration;
    uint32_t deceleration;
    uint32_t current_steps_sec_sq;   // 当前加速度值
    
    // 软限位
    int32_t soft_limit_min;
    int32_t soft_limit_max;
    bool use_soft_limit;
    
    // 步进计数
    uint32_t step_counter;
    
    // 定时器控制
    bool timer_stop_requested;
    bool homing_in_progress;
    gpio_num_t home_limit_pin;
    bool home_active_low;
    
    // 临界区保护
    portMUX_TYPE timer_spinlock;
    
} motor_internal_t;

typedef struct triple_motor_system_t {
    motor_internal_t motors[NUM_MOTORS];
    bool initialized;
    uint8_t active_motors;
} triple_motor_system_t;

// 内部命令类型
typedef enum {
    CMD_ENABLE = 0,
    CMD_SET_MODE,
    CMD_SET_DIR,
    CMD_SET_SPEED,
    CMD_MOVE,
    CMD_MOVE_TO,
    CMD_STOP,
    CMD_HOME,
    CMD_SET_ZERO
} motor_cmd_type_t;

typedef struct {
    motor_cmd_type_t type;
    union {
        struct { bool enable; } enable;
        struct { motor_mode_t mode; } mode;
        struct { bool clockwise; } dir;
        struct { uint32_t rpm; } speed;
        struct { int32_t steps; } move;
        struct { int32_t position; } move_to;
        struct { bool immediate; } stop;
        struct { 
            gpio_num_t limit_pin;
            bool active_low;
        } home;
    } data;
} internal_cmd_t;

// ================================================
// 静态函数声明
// ================================================
static void step_timer_callback(void *arg);
static void motor_control_task(void *arg);
static uint64_t calculate_step_interval(uint32_t steps_per_sec);
static esp_err_t send_motor_command(motor_internal_t *motor, internal_cmd_t *cmd);
static bool check_soft_limit(motor_internal_t *motor, int32_t target_position);
static void update_motor_speed(motor_internal_t *motor);
static esp_err_t handle_homing(motor_internal_t *motor);

// ================================================
// API函数实现
// ================================================

triple_motor_handle_t triple_motor_create(const motor_config_2p4p_t configs[NUM_MOTORS])
{
    if (configs == NULL) {
        ESP_LOGE(TAG, "Configs array is NULL");
        return NULL;
    }
    
    triple_motor_system_t *system = calloc(1, sizeof(triple_motor_system_t));
    if (system == NULL) {
        ESP_LOGE(TAG, "Failed to allocate system memory");
        return NULL;
    }
    
    for (int i = 0; i < NUM_MOTORS; i++) {
        motor_internal_t *motor = &system->motors[i];
        const motor_config_2p4p_t *config = &configs[i];
        
        // 复制配置
        motor->config = *config;
        
        // 验证必要引脚
        if (!GPIO_IS_VALID_GPIO(config->step_pin) || 
            !GPIO_IS_VALID_GPIO(config->dir_pin)) {
            ESP_LOGE(TAG, "Motor %d: Invalid step or dir pin", i);
            free(system);
            return NULL;
        }
        
        // 确保名称不为空
        if (motor->config.name == NULL) {
            char default_name[16];
            snprintf(default_name, sizeof(default_name), "motor_%d", i);
            motor->config.name = strdup(default_name);
            if (motor->config.name == NULL) {
                ESP_LOGE(TAG, "Motor %d: Failed to allocate name", i);
                free(system);
                return NULL;
            }
        }
        
        // 计算总步数
        if (motor->config.total_steps_rev == 0) {
            motor->config.total_steps_rev = motor->config.base_steps * motor->config.gear_ratio;
        }
        
        // 初始化状态结构
        memset(&motor->status, 0, sizeof(motor_status_t));
        motor->status.id = config->id;
        motor->status.name = motor->config.name;
        motor->status.current_position = 0;
        motor->status.target_position = 0;
        motor->status.steps_remaining = 0;
        motor->status.direction = !config->reverse_direction;
        motor->status.enabled = config->enable_at_start;
        motor->status.mode = config->default_mode;
        motor->status.is_moving = false;
        motor->status.is_accelerating = false;
        motor->status.is_decelerating = false;
        motor->status.homing = false;
        motor->status.error = false;
        motor->status.current_rpm = config->default_speed;
        motor->status.target_rpm = config->default_speed;
        
        // 计算步进间隔
        uint32_t min_steps_sec = (config->min_rpm * motor->config.total_steps_rev) / 60;
        uint32_t max_steps_sec = (config->max_rpm * motor->config.total_steps_rev) / 60;
        
        motor->status.max_interval_us = calculate_step_interval(min_steps_sec);
        motor->status.min_interval_us = calculate_step_interval(max_steps_sec);
        motor->status.step_interval_us = calculate_step_interval(
            (config->default_speed * motor->config.total_steps_rev) / 60);
        
        // 计算当前步频
        motor->status.current_steps_sec = (config->default_speed * motor->config.total_steps_rev) / 60;
        
        // 保存运动参数
        motor->acceleration = config->acceleration;
        motor->deceleration = config->deceleration;
        motor->current_steps_sec_sq = 0;
        
        // 软限位
        motor->soft_limit_min = config->soft_limit_min;
        motor->soft_limit_max = config->soft_limit_max;
        motor->use_soft_limit = config->use_soft_limit;
        
        // 初始化步进计数器
        motor->step_counter = 0;
        
        // 初始化spinlock（正确的方式）
        motor->timer_spinlock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
        
        // 创建RTOS对象
        motor->mutex = xSemaphoreCreateMutex();
        motor->command_queue = xQueueCreate(10, sizeof(internal_cmd_t));
        motor->timer_stop_semaphore = xSemaphoreCreateBinary();
        
        if (motor->mutex == NULL || motor->command_queue == NULL || 
            motor->timer_stop_semaphore == NULL) {
            ESP_LOGE(TAG, "Motor %d: Failed to create RTOS objects", i);
            // 清理已创建的对象
            for (int j = 0; j <= i; j++) {
                if (system->motors[j].mutex) {
                    vSemaphoreDelete(system->motors[j].mutex);
                }
                if (system->motors[j].command_queue) {
                    vQueueDelete(system->motors[j].command_queue);
                }
                if (system->motors[j].timer_stop_semaphore) {
                    vSemaphoreDelete(system->motors[j].timer_stop_semaphore);
                }
                // 释放名称内存
                if (system->motors[j].config.name != NULL && 
                    system->motors[j].config.name != configs[j].name) {
                    free((void*)system->motors[j].config.name);
                }
            }
            free(system);
            return NULL;
        }
        
        // 初始化其他控制标志
        motor->timer_stop_requested = false;
        motor->homing_in_progress = false;
        motor->home_limit_pin = GPIO_NUM_NC;
        motor->home_active_low = true;
        
        system->active_motors++;
        
        ESP_LOGI(TAG, "Motor %d (%s) created: steps/rev=%" PRIu32 ", min_rpm=%" PRIu32 ", max_rpm=%" PRIu32, 
                 i, motor->config.name, 
                 motor->config.total_steps_rev,
                 config->min_rpm,
                 config->max_rpm);
    }
    
    system->initialized = false;
    
    ESP_LOGI(TAG, "Triple motor system created with %d active motors", system->active_motors);
    
    return (triple_motor_handle_t)system;
}

esp_err_t triple_motor_init(triple_motor_handle_t handle)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    esp_err_t ret = ESP_OK;
    
    for (int i = 0; i < NUM_MOTORS; i++) {
        motor_internal_t *motor = &system->motors[i];
        
        // 配置2相驱动器引脚
        gpio_config_t io_conf_step = {
            .pin_bit_mask = (1ULL << motor->config.step_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        
        gpio_config_t io_conf_dir = {
            .pin_bit_mask = (1ULL << motor->config.dir_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        
        esp_err_t err = gpio_config(&io_conf_step);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Motor %d: Failed to configure STEP pin", i);
            ret = err;
            continue;
        }
        
        err = gpio_config(&io_conf_dir);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Motor %d: Failed to configure DIR pin", i);
            ret = err;
            continue;
        }
        
        // 初始化引脚状态
        gpio_set_level(motor->config.step_pin, 0);
        gpio_set_level(motor->config.dir_pin, motor->status.direction ? 1 : 0);
        
        // 配置可选引脚
        if (motor->config.enable_pin != GPIO_NUM_NC) {
            gpio_set_direction(motor->config.enable_pin, GPIO_MODE_OUTPUT);
            gpio_set_level(motor->config.enable_pin, motor->status.enabled ? 0 : 1);
        }
        
        if (motor->config.sleep_pin != GPIO_NUM_NC) {
            gpio_set_direction(motor->config.sleep_pin, GPIO_MODE_OUTPUT);
            gpio_set_level(motor->config.sleep_pin, motor->status.enabled ? 1 : 0);
        }
        
        if (motor->config.reset_pin != GPIO_NUM_NC) {
            gpio_set_direction(motor->config.reset_pin, GPIO_MODE_OUTPUT);
            gpio_set_level(motor->config.reset_pin, 1);
        }
        
        // 创建步进定时器
        ESP_LOGI(TAG, "Creating step timer for motor %d", i);
        esp_timer_create_args_t timer_args = {
            .callback = &step_timer_callback,
            .arg = motor,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "motor_step_timer",
            .skip_unhandled_events = false
        };
        
        err = esp_timer_create(&timer_args, &motor->status.step_timer);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Motor %d: Failed to create timer: %s", 
                    i, esp_err_to_name(err));
            ret = err;
            continue;
        }
        
        ESP_LOGI(TAG, "Motor %d: Timer created successfully", i);
        
        // 创建控制任务
        char task_name[16];
        snprintf(task_name, sizeof(task_name), "motor_ctrl_%d", i);
        
        BaseType_t task_ret = xTaskCreatePinnedToCore(
            motor_control_task,
            task_name,
            4096,
            motor,
            configMAX_PRIORITIES - 2,
            &motor->control_task,
            1
        );
        
        if (task_ret != pdPASS) {
            ESP_LOGE(TAG, "Motor %d: Failed to create control task", i);
            esp_timer_delete(motor->status.step_timer);
            motor->status.step_timer = NULL;
            ret = ESP_FAIL;
            continue;
        }
        
        ESP_LOGI(TAG, "Motor %d (%s) initialized", 
                i, motor->config.name);
    }
    
    system->initialized = (ret == ESP_OK);
    
    if (system->initialized) {
        ESP_LOGI(TAG, "Triple motor system initialized with %d motors", system->active_motors);
    }
    
    return ret;
}

esp_err_t triple_motor_enable(triple_motor_handle_t handle, motor_id_t motor_id, bool enable)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    internal_cmd_t cmd = {
        .type = CMD_ENABLE,
        .data.enable.enable = enable
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_enable_all(triple_motor_handle_t handle, bool enable)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    esp_err_t ret = ESP_OK;
    
    for (int i = 0; i < NUM_MOTORS; i++) {
        esp_err_t err = triple_motor_enable(handle, (motor_id_t)i, enable);
        if (err != ESP_OK) {
            ret = err;
        }
    }
    
    return ret;
}

esp_err_t triple_motor_set_direction(triple_motor_handle_t handle, motor_id_t motor_id, bool clockwise)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    internal_cmd_t cmd = {
        .type = CMD_SET_DIR,
        .data.dir.clockwise = clockwise
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_set_speed(triple_motor_handle_t handle, motor_id_t motor_id, uint32_t rpm)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    // 限制速度范围
    if (rpm < motor->config.min_rpm) rpm = motor->config.min_rpm;
    if (rpm > motor->config.max_rpm) rpm = motor->config.max_rpm;
    
    internal_cmd_t cmd = {
        .type = CMD_SET_SPEED,
        .data.speed.rpm = rpm
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_move(triple_motor_handle_t handle, motor_id_t motor_id, int32_t steps)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    if (steps == 0) {
        return ESP_OK;
    }
    
    // 检查软限位
    if (motor->use_soft_limit) {
        int32_t new_position = motor->status.current_position + steps;
        if (!check_soft_limit(motor, new_position)) {
            ESP_LOGW(TAG, "Motor %d: Move would exceed soft limits", motor_id);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    internal_cmd_t cmd = {
        .type = CMD_MOVE,
        .data.move.steps = steps
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_move_to(triple_motor_handle_t handle, motor_id_t motor_id, int32_t position)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    // 检查软限位
    if (motor->use_soft_limit) {
        if (!check_soft_limit(motor, position)) {
            ESP_LOGW(TAG, "Motor %d: Target position exceeds soft limits", motor_id);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    internal_cmd_t cmd = {
        .type = CMD_MOVE_TO,
        .data.move_to.position = position
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_stop(triple_motor_handle_t handle, motor_id_t motor_id, bool immediate)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    internal_cmd_t cmd = {
        .type = CMD_STOP,
        .data.stop.immediate = immediate
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_stop_all(triple_motor_handle_t handle, bool immediate)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    esp_err_t ret = ESP_OK;
    
    for (int i = 0; i < NUM_MOTORS; i++) {
        esp_err_t err = triple_motor_stop(handle, (motor_id_t)i, immediate);
        if (err != ESP_OK) {
            ret = err;
        }
    }
    
    return ret;
}

esp_err_t triple_motor_home(triple_motor_handle_t handle, motor_id_t motor_id, 
                           gpio_num_t limit_pin, bool active_low)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    internal_cmd_t cmd = {
        .type = CMD_HOME,
        .data.home.limit_pin = limit_pin,
        .data.home.active_low = active_low
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_get_status(triple_motor_handle_t handle, motor_id_t motor_id, motor_status_t *status)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS || status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        *status = motor->status;
        xSemaphoreGive(motor->mutex);
        return ESP_OK;
    }
    
    return ESP_FAIL;
}

int32_t triple_motor_get_position(triple_motor_handle_t handle, motor_id_t motor_id)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return 0;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    int32_t position = 0;
    
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        position = motor->status.current_position;
        xSemaphoreGive(motor->mutex);
    }
    
    return position;
}

esp_err_t triple_motor_set_zero(triple_motor_handle_t handle, motor_id_t motor_id)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL || motor_id >= NUM_MOTORS) {
        return ESP_ERR_INVALID_ARG;
    }
    
    motor_internal_t *motor = &system->motors[motor_id];
    
    internal_cmd_t cmd = {
        .type = CMD_SET_ZERO
    };
    
    return send_motor_command(motor, &cmd);
}

esp_err_t triple_motor_move_sync(triple_motor_handle_t handle, motor_id_t motor_ids[], 
                                int32_t steps[], uint8_t num_motors)
{
    if (handle == NULL || motor_ids == NULL || steps == NULL || num_motors == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // 先设置所有电机的方向
    for (int i = 0; i < num_motors; i++) {
        if (motor_ids[i] >= NUM_MOTORS) {
            continue;
        }
        
        bool dir = (steps[i] > 0);
        triple_motor_set_direction(handle, motor_ids[i], dir);
    }
    
    // 启动所有电机的移动
    for (int i = 0; i < num_motors; i++) {
        if (motor_ids[i] >= NUM_MOTORS) {
            continue;
        }
        
        triple_motor_move(handle, motor_ids[i], steps[i]);
    }
    
    return ESP_OK;
}

esp_err_t triple_motor_destroy(triple_motor_handle_t handle)
{
    triple_motor_system_t *system = (triple_motor_system_t *)handle;
    if (system == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // 停止所有电机
    triple_motor_stop_all(handle, true);
    
    // 销毁每个电机
    for (int i = 0; i < NUM_MOTORS; i++) {
        motor_internal_t *motor = &system->motors[i];
        
        // 删除定时器
        if (motor->status.step_timer != NULL) {
            esp_timer_delete(motor->status.step_timer);
        }
        
        // 删除任务
        if (motor->control_task != NULL) {
            vTaskDelete(motor->control_task);
        }
        
        // 删除RTOS对象
        if (motor->mutex) vSemaphoreDelete(motor->mutex);
        if (motor->command_queue) vQueueDelete(motor->command_queue);
        if (motor->timer_stop_semaphore) vSemaphoreDelete(motor->timer_stop_semaphore);
        
        // 释放名称内存
        if (motor->config.name != NULL) {
            free((void*)motor->config.name);
        }
    }
    
    // 释放系统内存
    free(system);
    
    ESP_LOGI(TAG, "Triple motor system destroyed");
    
    return ESP_OK;
}

// ================================================
// 内部函数实现
// ================================================

// 步进定时器回调函数（IRAM中运行）
static void IRAM_ATTR step_timer_callback(void *arg)
{
    motor_internal_t *motor = (motor_internal_t *)arg;
    
    // 进入临界区
    portENTER_CRITICAL_ISR(&motor->timer_spinlock);
    
    // 检查是否应该产生脉冲
    if (!motor->status.enabled || !motor->status.is_moving || motor->status.steps_remaining == 0) {
        portEXIT_CRITICAL_ISR(&motor->timer_spinlock);
        return;
    }
    
    // 生成步进脉冲 - 按照您的测试代码调整
    gpio_set_level(motor->config.step_pin, 1);     // 上升沿
    esp_rom_delay_us(200);                         // 200us高电平宽度（重要！）
    gpio_set_level(motor->config.step_pin, 0);     // 下降沿
    
    // 更新位置
    if (motor->status.direction) {
        motor->status.current_position++;
    } else {
        motor->status.current_position--;
    }
    
    // 更新步进计数器
    motor->step_counter++;
    
    // 更新剩余步数
    motor->status.steps_remaining--;
    
    // 检查是否完成移动
    if (motor->status.steps_remaining == 0) {
        motor->status.is_moving = false;
        motor->timer_stop_requested = true;
        
        // 触发信号量通知控制任务
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xSemaphoreGiveFromISR(motor->timer_stop_semaphore, &xHigherPriorityTaskWoken);
        
        // 如果需要，进行上下文切换
        if (xHigherPriorityTaskWoken) {
            portYIELD_FROM_ISR();
        }
    }
    
    portEXIT_CRITICAL_ISR(&motor->timer_spinlock);
}

// 计算步进间隔（微秒）
static uint64_t calculate_step_interval(uint32_t steps_per_sec)
{
    if (steps_per_sec == 0) {
        return UINT64_MAX;
    }
    
    return 1000000ULL / steps_per_sec;
}

// 发送电机命令
static esp_err_t send_motor_command(motor_internal_t *motor, internal_cmd_t *cmd)
{
    if (motor == NULL || cmd == NULL || motor->command_queue == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (xQueueSend(motor->command_queue, cmd, pdMS_TO_TICKS(100)) != pdPASS) {
        return ESP_ERR_TIMEOUT;
    }
    
    return ESP_OK;
}

// 检查软限位
static bool check_soft_limit(motor_internal_t *motor, int32_t target_position)
{
    if (!motor->use_soft_limit) {
        return true;
    }
    
    return (target_position >= motor->soft_limit_min && 
            target_position <= motor->soft_limit_max);
}

// 更新电机速度
static void update_motor_speed(motor_internal_t *motor)
{
    // 计算新的步进间隔
    uint32_t target_steps_sec = (motor->status.target_rpm * motor->config.total_steps_rev) / 60;
    motor->status.step_interval_us = calculate_step_interval(target_steps_sec);
    
    // 确保步进间隔在合理范围内（最小100us）
    if (motor->status.step_interval_us < 100) {
        motor->status.step_interval_us = 100;
    }
    
    // 如果定时器正在运行，更新它
    if (esp_timer_is_active(motor->status.step_timer)) {
        esp_timer_stop(motor->status.step_timer);
        esp_err_t err = esp_timer_start_periodic(motor->status.step_timer, 
                                                motor->status.step_interval_us);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Motor %s: Failed to update timer: %s", 
                    motor->config.name, esp_err_to_name(err));
        }
    }
}

// 处理归零操作
static esp_err_t handle_homing(motor_internal_t *motor)
{
    if (motor->home_limit_pin == GPIO_NUM_NC) {
        ESP_LOGE(TAG, "Motor %s: No limit pin configured for homing", 
                motor->config.name);
        return ESP_ERR_INVALID_ARG;
    }
    
    ESP_LOGI(TAG, "Motor %s: Starting homing procedure", motor->config.name);
    
    // 配置限位开关引脚
    gpio_set_direction(motor->home_limit_pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(motor->home_limit_pin, GPIO_PULLUP_ONLY);
    
    // 设置方向（向限位开关移动）
    bool homing_direction = !motor->home_active_low;
    gpio_set_level(motor->config.dir_pin, homing_direction ? 1 : 0);
    motor->status.direction = homing_direction;
    
    // 启动移动
    motor->status.is_moving = true;
    motor->status.steps_remaining = INT32_MAX; // 无限步数直到触发限位
    
    // 使用较慢的速度进行归零
    uint32_t homing_speed = motor->config.min_rpm;
    uint32_t homing_steps_sec = (homing_speed * motor->config.total_steps_rev) / 60;
    motor->status.step_interval_us = calculate_step_interval(homing_steps_sec);
    
    // 启动定时器
    esp_err_t err = esp_timer_start_periodic(motor->status.step_timer, 
                                            motor->status.step_interval_us);
    
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Motor %s: Failed to start homing timer: %s", 
                motor->config.name, esp_err_to_name(err));
        return err;
    }
    
    // 等待限位开关触发
    while (motor->status.is_moving) {
        int limit_state = gpio_get_level(motor->home_limit_pin);
        bool triggered = motor->home_active_low ? (limit_state == 0) : (limit_state == 1);
        
        if (triggered) {
            // 停止电机
            esp_timer_stop(motor->status.step_timer);
            motor->status.is_moving = false;
            motor->status.steps_remaining = 0;
            
            // 设置零点位置
            motor->status.current_position = 0;
            motor->status.target_position = 0;
            
            ESP_LOGI(TAG, "Motor %s: Homing completed, position set to zero", 
                    motor->config.name);
            break;
        }
        
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    return ESP_OK;
}

// 电机控制任务
static void motor_control_task(void *arg)
{
    motor_internal_t *motor = (motor_internal_t *)arg;
    internal_cmd_t cmd;
    
    // 定时器停止检查变量
    TickType_t last_wake_time = xTaskGetTickCount();
    
    ESP_LOGI(TAG, "Motor control task started for %s", motor->config.name);
    
    while (1) {
        // 检查定时器停止请求
        if (motor->timer_stop_requested) {
            if (xSemaphoreTake(motor->mutex, 0) == pdTRUE) {
                if (esp_timer_is_active(motor->status.step_timer)) {
                    esp_timer_stop(motor->status.step_timer);
                    ESP_LOGI(TAG, "Motor %s: Timer stopped by control task", 
                            motor->config.name);
                }
                motor->timer_stop_requested = false;
                motor->status.is_moving = false;
                xSemaphoreGive(motor->mutex);
            }
        }
        
        // 检查归零信号
        if (xSemaphoreTake(motor->timer_stop_semaphore, 0) == pdTRUE) {
            // 定时器已停止，可以处理归零或其他操作
        }
        
        // 处理归零操作
        if (motor->homing_in_progress) {
            handle_homing(motor);
            motor->homing_in_progress = false;
            motor->status.homing = false;
        }
        
        // 等待命令
        if (xQueueReceive(motor->command_queue, &cmd, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
                switch (cmd.type) {
                    case CMD_ENABLE:
                        motor->status.enabled = cmd.data.enable.enable;
                        
                        // 设置使能引脚（A4988: 0=使能, 1=禁用）
                        if (motor->config.enable_pin != GPIO_NUM_NC) {
                            gpio_set_level(motor->config.enable_pin, motor->status.enabled ? 0 : 1);
                        }
                        
                        // 设置休眠引脚
                        if (motor->config.sleep_pin != GPIO_NUM_NC) {
                            gpio_set_level(motor->config.sleep_pin, motor->status.enabled ? 1 : 0);
                        }
                        
                        ESP_LOGI(TAG, "Motor %s %s", motor->config.name,
                                motor->status.enabled ? "enabled" : "disabled");
                        break;
                        
                    case CMD_SET_MODE:
                        // 简单实现：只支持全步进模式，忽略其他模式
                        motor->status.mode = MODE_2PHASE_FULL_STEP;
                        ESP_LOGI(TAG, "Motor %s: Mode set to 2-phase full step", 
                                motor->config.name);
                        break;
                        
                    case CMD_SET_DIR:
                        motor->status.direction = cmd.data.dir.clockwise;
                        gpio_set_level(motor->config.dir_pin, motor->status.direction ? 1 : 0);
                        ESP_LOGI(TAG, "Motor %s: Direction set to %s", 
                                motor->config.name, motor->status.direction ? "CW" : "CCW");
                        break;
                        
                    case CMD_SET_SPEED:
                        motor->status.target_rpm = cmd.data.speed.rpm;
                        update_motor_speed(motor);
                        
                        ESP_LOGI(TAG, "Motor %s: Speed set to %" PRIu32 " RPM (interval: %" PRIu64 "us)", 
                                motor->config.name, motor->status.target_rpm, motor->status.step_interval_us);
                        break;
                        
                    case CMD_MOVE:
                        if (!motor->status.enabled) {
                            ESP_LOGW(TAG, "Motor %s: Not enabled, cannot move", 
                                    motor->config.name);
                            break;
                        }
                        
                        // 设置移动参数
                        motor->status.target_position = motor->status.current_position + 
                                                      cmd.data.move.steps;
                        motor->status.steps_remaining = abs(cmd.data.move.steps);
                        motor->status.direction = (cmd.data.move.steps > 0);
                        
                        // 设置方向引脚
                        gpio_set_level(motor->config.dir_pin, motor->status.direction ? 1 : 0);
                        
                        motor->status.is_moving = true;
                        motor->timer_stop_requested = false;
                        
                        // 计算步进间隔
                        update_motor_speed(motor);
                        
                        ESP_LOGI(TAG, "Motor %s: Moving %ld steps %s at %" PRIu64 "us interval", 
                                motor->config.name, 
                                (long)abs(cmd.data.move.steps),
                                motor->status.direction ? "CW" : "CCW",
                                motor->status.step_interval_us);
                        
                        // 停止可能正在运行的定时器
                        if (esp_timer_is_active(motor->status.step_timer)) {
                            esp_timer_stop(motor->status.step_timer);
                        }
                        
                        // 启动定时器
                        esp_err_t err = esp_timer_start_periodic(motor->status.step_timer, 
                                                                motor->status.step_interval_us);
                        
                        if (err != ESP_OK) {
                            ESP_LOGE(TAG, "Motor %s: Failed to start timer: %s", 
                                    motor->config.name, esp_err_to_name(err));
                            motor->status.is_moving = false;
                        }
                        break;
                        
                    case CMD_MOVE_TO:
                        if (!motor->status.enabled) {
                            ESP_LOGW(TAG, "Motor %s: Not enabled, cannot move", 
                                    motor->config.name);
                            break;
                        }
                        
                        motor->status.target_position = cmd.data.move_to.position;
                        motor->status.steps_remaining = abs(motor->status.target_position - 
                                                          motor->status.current_position);
                        motor->status.direction = (motor->status.target_position > 
                                                 motor->status.current_position);
                        
                        gpio_set_level(motor->config.dir_pin, motor->status.direction ? 1 : 0);
                        
                        motor->status.is_moving = true;
                        motor->timer_stop_requested = false;
                        
                        // 计算步进间隔
                        update_motor_speed(motor);
                        
                        ESP_LOGI(TAG, "Motor %s: Moving to position %" PRId32 " (%ld steps)", 
                                motor->config.name, 
                                motor->status.target_position,
                                (long)motor->status.steps_remaining);
                        
                        // 停止可能正在运行的定时器
                        if (esp_timer_is_active(motor->status.step_timer)) {
                            esp_timer_stop(motor->status.step_timer);
                        }
                        
                        // 启动定时器
                        err = esp_timer_start_periodic(motor->status.step_timer, 
                                                      motor->status.step_interval_us);
                        
                        if (err != ESP_OK) {
                            ESP_LOGE(TAG, "Motor %s: Failed to start timer: %s", 
                                    motor->config.name, esp_err_to_name(err));
                            motor->status.is_moving = false;
                        }
                        break;
                        
                    case CMD_STOP:
                        if (cmd.data.stop.immediate) {
                            if (esp_timer_is_active(motor->status.step_timer)) {
                                esp_timer_stop(motor->status.step_timer);
                            }
                            motor->status.is_moving = false;
                            motor->status.steps_remaining = 0;
                            motor->timer_stop_requested = false;
                            ESP_LOGI(TAG, "Motor %s: Immediate stop", 
                                    motor->config.name);
                        } else {
                            // 平滑停止：设置剩余步数为0，让定时器自然停止
                            motor->status.steps_remaining = 0;
                            ESP_LOGI(TAG, "Motor %s: Smooth stop requested", 
                                    motor->config.name);
                        }
                        break;
                        
                    case CMD_HOME:
                        motor->homing_in_progress = true;
                        motor->home_limit_pin = cmd.data.home.limit_pin;
                        motor->home_active_low = cmd.data.home.active_low;
                        motor->status.homing = true;
                        
                        ESP_LOGI(TAG, "Motor %s: Homing started with limit pin %d (%s active)", 
                                motor->config.name, motor->home_limit_pin,
                                motor->home_active_low ? "low" : "high");
                        break;
                        
                    case CMD_SET_ZERO:
                        motor->status.current_position = 0;
                        motor->status.target_position = 0;
                        ESP_LOGI(TAG, "Motor %s: Position set to zero", 
                                motor->config.name);
                        break;
                }
                xSemaphoreGive(motor->mutex);
            }
        }
        
        // 延时，避免占用太多CPU
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(10));
    }
}
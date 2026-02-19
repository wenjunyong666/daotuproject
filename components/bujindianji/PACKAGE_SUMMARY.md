# ESP-IDF 步进电机3D控制组件 - 完整包

## 组件概述

这是一个完整的ESP-IDF组件，用于通过2相步进电机驱动器（如A4988/DRV8825）控制3个4相步进电机（28BYJ-48），实现3维空间的精确运动控制。

### 核心特性
- ✅ **标准ESP-IDF组件格式**
- ✅ **2相驱动4相电机** - 创新的相位映射技术
- ✅ **3轴协调运动** - Bresenham 3D直线插补
- ✅ **圆弧插补** - DDA圆弧算法，支持3个平面
- ✅ **完整配置系统** - Kconfig集成
- ✅ **详细文档** - 包含使用指南和示例

## 文件列表

### 核心代码文件（7个）

#### 头文件（3个）
1. **include/bujindianji.h**
   - 组件配置和公共定义
   - 电机参数宏定义
   - 默认配置生成函数

2. **include/fysetc_e4_driver.h**
   - 三电机驱动系统API
   - 2相转4相核心定义
   - 电机控制接口

3. **include/motion_3d.h**
   - 3D运动控制API
   - 插补算法接口
   - 机器参数定义

#### 实现文件（3个）
4. **fysetc_e4_driver.c** (约960行)
   - 三电机驱动核心实现
   - 2相转4相映射表
   - 步进脉冲生成
   - 速度控制

5. **motion_3d.c** (约700行)
   - 3D运动算法实现
   - Bresenham直线插补
   - DDA圆弧插补
   - 速度规划

6. **bujindianji.c**
   - 基础测试代码
   - 配置示例

#### 示例文件（1个）
7. **example_motion_3d.c**
   - 完整的3D运动示例
   - 绘制正方形、圆形、立方体、螺旋线

### 配置文件（2个）

8. **CMakeLists.txt**
   - ESP-IDF组件注册
   - 源文件列表
   - 依赖声明

9. **Kconfig**
   - 组件配置选项
   - GPIO引脚配置
   - 电机参数配置
   - 机器参数配置

### 文档文件（4个）

10. **README.md**
    - 组件概述
    - 特性列表
    - 快速开始
    - API参考

11. **USAGE.md**
    - 详细使用指南
    - 项目集成步骤
    - 常见场景示例
    - 调试技巧

12. **FILE_STRUCTURE.md**
    - 文件结构说明
    - 核心功能位置
    - 数据流程图
    - 关键算法定位

13. **此文件 (PACKAGE_SUMMARY.md)**
    - 组件总览
    - 文件清单
    - 快速参考

## 技术亮点

### 1. 2相转4相驱动技术
```c
// 相位映射表 - 核心创新
static const four_phase_state_t phase_table_2phase_full[4] = {
    {1, 0, 1, 0},  // A+B+ → IN1=1, IN2=0, IN3=1, IN4=0
    {0, 1, 1, 0},  // A-B+
    {0, 1, 0, 1},  // A-B-
    {1, 0, 0, 1}   // A+B-
};
```

### 2. Bresenham 3D直线插补
- 高效的整数运算
- 无累积误差
- 保证轨迹精度

### 3. 多种驱动模式
- 2相全步进（最大力矩）
- 1-2相半步进（更平滑）
- 波驱动（节能）
- 微步进支持

## 快速集成指南

### 步骤1：复制组件
```bash
cp -r bujindianji your_project/components/
```

### 步骤2：配置项目
```cmake
# main/CMakeLists.txt
idf_component_register(
    SRCS "main.c"
    REQUIRES bujindianji
)
```

### 步骤3：编写代码
```c
#include "motion_3d.h"

void app_main(void) {
    // 创建电机系统
    motor_config_2p4p_t configs[3];
    create_triple_motor_config(configs);
    triple_motor_handle_t motors = triple_motor_create(configs);
    triple_motor_init(motors);

    // 创建3D控制器
    machine_params_t params = { /* ... */ };
    motion_3d_handle_t motion = motion_3d_create(motors, &params);
    motion_3d_init(motion);

    // 执行运动
    point3d_t target = {1000, 1000, 500};
    motion_3d_linear(motion, &target, 1000.0f);
    motion_3d_wait_idle(motion);
}
```

### 步骤4：配置和编译
```bash
idf.py menuconfig  # 配置GPIO和参数
idf.py build       # 编译
idf.py flash       # 烧录
```

## API快速参考

### 电机控制
```c
// 创建和初始化
triple_motor_handle_t system = triple_motor_create(configs);
triple_motor_init(system);

// 基本控制
triple_motor_enable(system, MOTOR_1, true);
triple_motor_set_speed(system, MOTOR_1, 10);  // RPM
triple_motor_move(system, MOTOR_1, 2048);     // 步数

// 状态查询
motor_status_t status;
triple_motor_get_status(system, MOTOR_1, &status);
```

### 3D运动
```c
// 创建和初始化
motion_3d_handle_t motion = motion_3d_create(motors, &params);
motion_3d_init(motion);

// 运动命令
motion_3d_rapid(motion, &target);              // G0快速定位
motion_3d_linear(motion, &target, 1000.0f);   // G1直线
motion_3d_arc(motion, &end, &center, true, 0, 800.0f);  // G2/G3圆弧
motion_3d_home(motion, 0x07);                  // G28归零

// 等待和停止
motion_3d_wait_idle(motion);
motion_3d_emergency_stop(motion);
```

## 配置参考

### Kconfig主要选项
```
CONFIG_MOTOR_MAX_SPEED=15              # 最大速度(RPM)
CONFIG_MOTOR_DEFAULT_SPEED=10          # 默认速度
CONFIG_MOTOR_ACCELERATION=200          # 加速度
CONFIG_STEPS_PER_MM_X=80               # X轴步数/毫米
CONFIG_MAX_FEEDRATE_X=3000             # X轴最大进给速度
CONFIG_MOTOR_X_STEP_PIN=12             # X轴STEP引脚
CONFIG_MOTION_3D_TASK_PRIORITY=6       # 任务优先级
```

### 机器参数
```c
machine_params_t params = {
    .steps_per_mm_x = 80,      // 根据机械结构调整
    .steps_per_mm_y = 80,
    .steps_per_mm_z = 400,
    .max_feedrate_x = 3000,    // mm/min
    .max_feedrate_y = 3000,
    .max_feedrate_z = 1000,
    .max_acceleration = 1000,  // mm/s²
};
```

## 硬件连接

### 标准连接方式
```
ESP32 → A4988/DRV8825 → ULN2003 → 28BYJ-48

X轴: GPIO12(STEP) + GPIO13(DIR) + GPIO14(EN)
Y轴: GPIO18(STEP) + GPIO19(DIR) + GPIO21(EN)
Z轴: GPIO26(STEP) + GPIO27(DIR) + GPIO32(EN)
```

### 电源要求
- ESP32：3.3V/5V
- A4988：8-35V (推荐12V)
- 28BYJ-48：5V/12V (根据型号)

## 性能指标

| 参数 | 数值 |
|------|------|
| 最大速度 | 15 RPM (28BYJ-48推荐) |
| 位置精度 | 1步 (0.176°) |
| 最小步进间隔 | 100μs |
| 内存占用 | 约18-20KB |
| 支持电机数 | 3轴 (可扩展) |
| 插补精度 | <1步 |

## 应用场景

1. **3D打印机**
   - XYZ三轴运动控制
   - 直线和圆弧插补
   - G代码执行

2. **绘图机/雕刻机**
   - 2D/3D路径规划
   - 高精度定位
   - 复杂图形绘制

3. **机械臂**
   - 多轴协调
   - 轨迹规划
   - 位置控制

4. **自动化设备**
   - 精确定位
   - 重复运动
   - 同步控制

## 示例程序

### 示例1：简单移动
```c
// 见 bujindianji.c
test_triple_motor_system();
```

### 示例2：3D运动
```c
// 见 example_motion_3d.c
draw_square(motion, 200, 800.0f);
draw_circle(motion, 100, 600.0f);
draw_cube(motion, 150, 800.0f);
draw_helix(motion, 80, 200, 3, 500.0f);
```

## 故障排除

### 常见问题
1. **电机不转** → 检查使能引脚、供电
2. **抖动** → 降低速度、调整加速度
3. **丢步** → 降低最大速度、检查负载
4. **位置偏差** → 校准步数/毫米参数

### 调试日志
```c
// 启用详细日志
CONFIG_LOG_DEFAULT_LEVEL_DEBUG=y
CONFIG_ENABLE_MOTION_DEBUG=y
```

## 扩展开发

### 可能的扩展
- [ ] S曲线加速度
- [ ] G代码解析器
- [ ] 4轴/5轴支持
- [ ] 实时位置反馈
- [ ] 断电续打
- [ ] Web界面控制

## 技术支持

### 文档资源
- **README.md** - 组件说明
- **USAGE.md** - 使用指南
- **FILE_STRUCTURE.md** - 代码结构
- **代码注释** - 详细说明

### 获取帮助
- 查看示例代码
- 检查配置选项
- 启用调试日志
- 提交Issue

## 版本信息

- **组件版本**: 1.0.0
- **ESP-IDF版本**: v4.0+
- **硬件**: ESP32系列
- **驱动器**: A4988/DRV8825
- **电机**: 28BYJ-48

## 许可证

本组件遵循ESP-IDF许可证。

---

**开始使用：**
1. 阅读 README.md 了解组件
2. 查看 USAGE.md 学习集成
3. 运行 example_motion_3d.c 示例
4. 根据需求修改配置
5. 开始您的项目！

**祝您使用愉快！** 🎉

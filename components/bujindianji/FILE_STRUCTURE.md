# 文件结构说明

## 组件文件清单

```
bujindianji/                          # 步进电机3D控制组件
│
├── include/                          # 公共头文件目录
│   ├── bujindianji.h                # 组件配置和初始化
│   ├── fysetc_e4_driver.h           # 三电机驱动系统API
│   └── motion_3d.h                  # 3D运动控制API
│
├── bujindianji.c                    # 基础测试和配置实现
├── fysetc_e4_driver.c               # 三电机驱动核心实现（2相转4相）
├── motion_3d.c                      # 3D运动算法实现（插补、规划）
├── example_motion_3d.c              # 完整的3D运动示例程序
│
├── CMakeLists.txt                   # ESP-IDF CMake构建文件
├── Kconfig                          # 组件配置选项（menuconfig）
├── README.md                        # 组件说明文档
└── USAGE.md                         # 详细使用指南
```

## 核心文件功能说明

### 头文件 (include/)

#### bujindianji.h
- 定义电机ID枚举
- 引脚配置宏
- 28BYJ-48电机参数定义
- `create_triple_motor_config()` 配置生成函数

#### fysetc_e4_driver.h
- 电机驱动模式定义（全步进、半步进、波驱动等）
- 4相电机相位状态结构
- 2相驱动控制结构
- 电机配置结构 `motor_config_2p4p_t`
- 电机状态结构 `motor_status_t`
- 三电机系统API函数声明

**主要API：**
```c
triple_motor_handle_t triple_motor_create(...)
esp_err_t triple_motor_init(...)
esp_err_t triple_motor_enable(...)
esp_err_t triple_motor_move(...)
esp_err_t triple_motor_get_status(...)
```

#### motion_3d.h
- 3D坐标点结构 `point3d_t`
- 运动类型定义（快速定位、直线、圆弧）
- 插补算法状态结构
- 速度规划结构
- 机器参数配置
- 3D运动控制API

**主要API：**
```c
motion_3d_handle_t motion_3d_create(...)
esp_err_t motion_3d_linear(...)      // G1直线插补
esp_err_t motion_3d_rapid(...)       // G0快速定位
esp_err_t motion_3d_arc(...)         // G2/G3圆弧插补
esp_err_t motion_3d_home(...)        // G28归零
```

### 源文件实现

#### fysetc_e4_driver.c (约960行)
**核心功能：**
1. **2相转4相映射表** (第38-65行)
   - `phase_table_2phase_full[]` - 2相全步进映射
   - `phase_table_1_2phase[]` - 1-2相半步进映射
   - `phase_table_wave[]` - 单相波驱动映射

2. **电机系统管理**
   - `triple_motor_create()` - 创建三电机系统
   - `triple_motor_init()` - 初始化GPIO、定时器、任务
   - `motor_control_task()` - 电机控制任务(第642行)

3. **步进控制**
   - `step_timer_callback()` - 步进定时器中断(第799行)
   - `update_phase_state()` - 更新4相状态(第854行)
   - `execute_step()` - 执行步进脉冲(第879行)

4. **速度控制**
   - `update_speed_profile()` - 梯形速度曲线(第896行)
   - 加速度/减速度控制

#### motion_3d.c (约700行)
**核心算法：**
1. **3D Bresenham直线插补** (第213-304行)
   - 计算各轴增量和方向
   - 误差累积法
   - 逐步插补保证轨迹精度

2. **3D圆弧插补** (第307-405行)
   - DDA方法
   - 支持XY、XZ、YZ三个平面
   - 角度分段插补

3. **运动任务管理**
   - `motion_task()` - 运动命令处理任务
   - 命令队列管理
   - 异步执行

4. **工具函数**
   - `point3d_distance()` - 距离计算
   - `mm_to_steps()` - 毫米转步数
   - `calculate_feedrate_delay()` - 进给速度计算

#### bujindianji.c
- 包含基本测试代码
- `test_triple_motor_system()` - 系统测试函数
- 演示单电机和多电机控制

#### example_motion_3d.c
**完整示例包括：**
1. `draw_square()` - 绘制正方形
2. `draw_circle()` - 绘制圆形（4段圆弧）
3. `draw_cube()` - 绘制3D立方体
4. `draw_helix()` - 绘制螺旋线
5. 完整的初始化→运动→清理流程

### 配置文件

#### CMakeLists.txt
```cmake
idf_component_register(
    SRCS "fysetc_e4_driver.c" "bujindianji.c" "motion_3d.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_timer
)
```
- 注册组件源文件
- 指定头文件目录
- 声明依赖的ESP-IDF组件

#### Kconfig
包含可配置项：
- 电机速度参数
- 运动控制参数（队列大小、任务优先级）
- 机器参数（步数/毫米、最大进给速度）
- GPIO引脚配置
- 调试选项

## 数据流程

```
用户代码
   ↓
motion_3d_linear() ← motion_3d.h API
   ↓
[命令队列]
   ↓
motion_task() ← motion_3d.c
   ↓
execute_linear_motion() ← Bresenham算法
   ↓
triple_motor_move() ← fysetc_e4_driver.h API
   ↓
[电机命令队列]
   ↓
motor_control_task() ← fysetc_e4_driver.c
   ↓
esp_timer_start() ← 启动步进定时器
   ↓
step_timer_callback() ← 定时器中断
   ↓
update_phase_state() ← 更新相位索引
   ↓
execute_step() ← 产生STEP脉冲
   ↓
GPIO → A4988 → 28BYJ-48
```

## 关键算法位置

### 2相转4相核心
- **位置**：fysetc_e4_driver.c:38-65
- **函数**：`phase_table_*` 映射表
- **说明**：定义如何将2相驱动信号映射到4相电机

### Bresenham 3D直线插补
- **位置**：motion_3d.c:213-304
- **函数**：`execute_linear_motion()`
- **说明**：3轴直线轨迹插补算法

### 圆弧插补
- **位置**：motion_3d.c:307-405
- **函数**：`execute_arc_motion()`
- **说明**：DDA圆弧插补算法

### 速度规划
- **位置**：fysetc_e4_driver.c:896-938
- **函数**：`update_speed_profile()`
- **说明**：梯形速度曲线实现

## 配置优先级

1. **Kconfig配置** (最低优先级)
   - 通过 `idf.py menuconfig` 设置
   - 影响所有实例的默认值

2. **代码配置** (中等优先级)
   - `create_triple_motor_config()` 生成默认配置
   - 可以在代码中修改配置结构

3. **运行时配置** (最高优先级)
   - 通过API函数动态修改
   - `triple_motor_set_speed()` 等函数

## 内存使用估算

- 每个电机实例：约2KB
- 3个电机总计：约6KB
- 3D运动控制器：约4KB
- 任务堆栈：8KB (可配置)
- **总计：约18-20KB**

## 任务结构

```
[app_main]
    ↓
[motion_task] (优先级6)
    ↓ ↓ ↓
[motor_ctrl_0] [motor_ctrl_1] [motor_ctrl_2] (优先级5)
    ↓ ↓ ↓
[esp_timer_task] (步进定时器中断)
```

## 编译宏定义

```c
#define NUM_MOTORS 3           // 电机数量
#define TAG "TRIPLE_MOTOR"     // 日志标签
#define MOTION_TAG "MOTION_3D" // 运动日志标签
```

## 下一步开发

如需扩展功能，可以考虑：
1. 添加S曲线加速度规划
2. 实现G代码解析器
3. 添加实时位置跟踪
4. 支持更多电机（4轴、5轴）
5. 添加碰撞检测
6. 实现断电续打功能

## 技术支持

参考文档：
- README.md - 组件概述
- USAGE.md - 详细使用指南
- 代码注释 - 函数级说明
```

完成！现在您有了一个完整的ESP-IDF格式的步进电机3D控制组件。

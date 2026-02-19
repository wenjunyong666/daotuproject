# Menuconfig 驱动模式切换指南

## 📌 功能说明

本系统现在支持在`menuconfig`中切换两种驱动模式：

1. **STEP/DIR模式**（默认）：使用A4988/DRV8825/TMC2208等驱动芯片
   - 适用于：NEMA17、NEMA23、改装的28BYJ-48
   - 接口：STEP、DIR、ENABLE（每个电机3个GPIO）

2. **4相GPIO模式**（开发中）：直接GPIO控制
   - 适用于：标准28BYJ-48（未改装）+ ULN2003驱动板
   - 接口：IN1、IN2、IN3、IN4（每个电机4个GPIO）
   - ⚠️ **注意**：此模式当前未完全实现，选择后会有警告

---

## 🔧 如何使用

### 1. 打开menuconfig

```bash
cd ~/your-project-path
idf.py menuconfig
```

### 2. 进入配置菜单

导航路径：
```
Component config
  └─→ Stepper Motor 3D Motion Control
       └─→ Motor Driver Type
```

或者直接在顶层菜单看到：
```
Stepper Motor 3D Motion Control
  └─→ Motor Driver Type
```

### 3. 选择驱动模式

```
Motor Driver Type
  [*] STEP/DIR Driver (A4988/DRV8825/TMC2208)    ← 当前使用这个
  [ ] 4-Phase GPIO Direct Control (ULN2003)      ← 开发中
```

使用**空格键**切换选项，按**回车**确认。

---

## ⚙️ STEP/DIR模式配置

### 选择此模式后，会出现以下配置项：

#### 1. 基本参数
```
Maximum motor speed (RPM): 10            ← 最大速度（改装28BYJ-48推荐10）
Default motor speed (RPM): 6             ← 默认速度
Motor acceleration (steps/s²): 150       ← 加速度
```

#### 2. GPIO引脚配置

```
GPIO Pin Configuration
  └─→ X Axis (STEP/DIR)
       ├─ Motor X STEP pin: 12
       ├─ Motor X DIR pin: 13
       └─ Motor X ENABLE pin: 14

  └─→ Y Axis (STEP/DIR)
       ├─ Motor Y STEP pin: 18
       ├─ Motor Y DIR pin: 19
       └─ Motor Y ENABLE pin: 21

  └─→ Z Axis (STEP/DIR)
       ├─ Motor Z STEP pin: 26
       ├─ Motor Z DIR pin: 27
       └─ Motor Z ENABLE pin: 32
```

#### 3. 机器参数
```
Machine Parameters
  ├─ Steps per mm for X axis: 80         ← 根据机械结构调整
  ├─ Steps per mm for Y axis: 80
  ├─ Steps per mm for Z axis: 400
  ├─ Max feedrate X (mm/min): 1000       ← 改装28BYJ-48推荐1000
  ├─ Max feedrate Y (mm/min): 1000
  └─ Max feedrate Z (mm/min): 500
```

### 推荐配置（改装28BYJ-48 + A4988）

| 参数 | 推荐值 | 说明 |
|------|--------|------|
| Max speed | 10 RPM | 改装后扭矩下降，不宜过快 |
| Default speed | 6 RPM | 稳定的工作速度 |
| Acceleration | 150 steps/s² | 平滑加速 |
| Max feedrate X/Y | 1000 mm/min | 轻负载应用 |
| Max feedrate Z | 500 mm/min | Z轴通常更慢 |

---

## 🚧 4相GPIO模式配置（开发中）

### 选择此模式后的配置：

#### GPIO引脚配置（4相）

```
GPIO Pin Configuration
  └─→ X Axis (4-Phase)
       ├─ Motor X IN1 pin (Phase A): 12
       ├─ Motor X IN2 pin (Phase B): 13
       ├─ Motor X IN3 pin (Phase C): 14
       └─ Motor X IN4 pin (Phase D): 15

  └─→ Y Axis (4-Phase)
       ├─ Motor Y IN1 pin (Phase A): 18
       ├─ Motor Y IN2 pin (Phase B): 19
       ├─ Motor Y IN3 pin (Phase C): 21
       └─ Motor Y IN4 pin (Phase D): 22

  └─→ Z Axis (4-Phase)
       ├─ Motor Z IN1 pin (Phase A): 26
       ├─ Motor Z IN2 pin (Phase B): 27
       ├─ Motor Z IN3 pin (Phase C): 32
       └─ Motor Z IN4 pin (Phase D): 33
```

#### 基本参数（自动调整）
```
Maximum motor speed (RPM): 15            ← 标准28BYJ-48可以更快
Default motor speed (RPM): 10
Motor acceleration (steps/s²): 200       ← 扭矩更大，可以更快加速
Max feedrate X/Y (mm/min): 3000          ← 更高的速度
```

### ⚠️ 重要说明

**当前4相GPIO模式未完全实现！**

选择此模式后编译会看到警告：
```
bujindianji.h:201: warning: "4-Phase GPIO mode selected but not fully implemented."
```

**完整实现需要：**
1. 新的数据结构（存储4个GPIO引脚）
2. 相位表驱动逻辑（8步序列或4步序列）
3. 步进序列生成函数
4. 定时器或延时控制

**如需使用标准28BYJ-48**，建议：
- 方案A：改装成2相4线，使用STEP/DIR模式
- 方案B：等待4相GPIO模式完整实现

---

## 💡 配置示例

### 场景1：使用改装28BYJ-48 + A4988（推荐）

```bash
idf.py menuconfig

# 选择：
Motor Driver Type: STEP/DIR Driver (A4988/DRV8825/TMC2208)
Maximum motor speed: 10 RPM
Default motor speed: 6 RPM
Motor acceleration: 150 steps/s²
Max feedrate X: 1000 mm/min
Max feedrate Y: 1000 mm/min
Max feedrate Z: 500 mm/min

# GPIO配置（根据你的接线）
Motor X STEP pin: 12
Motor X DIR pin: 13
Motor X ENABLE pin: 14
...
```

### 场景2：使用NEMA17 + A4988

```bash
idf.py menuconfig

# 选择：
Motor Driver Type: STEP/DIR Driver (A4988/DRV8825/TMC2208)
Maximum motor speed: 20 RPM           ← NEMA17可以更快
Default motor speed: 15 RPM
Motor acceleration: 500 steps/s²      ← 扭矩大，加速快
Max feedrate X: 3000 mm/min
Max feedrate Y: 3000 mm/min
Max feedrate Z: 1500 mm/min

# 注意：NEMA17步数不同
# 需要在main.c中调整machine_params_t
```

### 场景3：标准28BYJ-48 + ULN2003（未来）

```bash
# 当4相GPIO模式实现后：
Motor Driver Type: 4-Phase GPIO Direct Control (ULN2003)
Maximum motor speed: 15 RPM
...
GPIO: IN1/IN2/IN3/IN4 引脚配置
```

---

## 📝 配置后的编译

配置完成后：

```bash
# 保存并退出menuconfig
按 'S' 键保存
按 'Q' 键退出

# 编译项目
idf.py build

# 烧录
idf.py -p /dev/ttyUSB0 flash

# 监控
idf.py -p /dev/ttyUSB0 monitor
```

---

## 🔍 配置文件位置

配置保存在：
```
project_root/
  ├─ sdkconfig            ← 你的配置保存在这里
  └─ sdkconfig.defaults   ← 默认配置模板
```

查看当前配置：
```bash
grep "CONFIG_DRIVER" sdkconfig
# 输出：
# CONFIG_DRIVER_STEP_DIR=y
# # CONFIG_DRIVER_4PHASE_GPIO is not set
```

---

## 🐛 常见问题

### Q1: 切换模式后编译报错？

**解决**：
```bash
# 清理构建
idf.py fullclean

# 重新配置
idf.py menuconfig

# 重新编译
idf.py build
```

### Q2: 配置没有生效？

**检查**：
1. 确认已保存menuconfig配置（按'S'）
2. 查看`sdkconfig`文件中的`CONFIG_DRIVER_*`设置
3. 重新编译整个项目

### Q3: 4相GPIO模式报警告？

**这是正常的**，表示此模式尚未完全实现。当前只能使用STEP/DIR模式。

### Q4: 如何恢复默认配置？

```bash
# 删除配置文件
rm sdkconfig

# 重新配置
idf.py menuconfig
# 会加载默认配置（STEP/DIR模式）
```

---

## 📊 模式对比

| 特性 | STEP/DIR模式 | 4相GPIO模式 |
|------|--------------|-------------|
| **实现状态** | ✅ 完整实现 | ⚠️ 开发中 |
| **适用电机** | 改装28BYJ-48、NEMA17 | 标准28BYJ-48 |
| **驱动芯片** | A4988/DRV8825/TMC2208 | ULN2003 |
| **GPIO数量** | 3个/电机 | 4个/电机 |
| **微步支持** | ✅ 支持 | ❌ 不支持 |
| **速度控制** | ✅ 精确 | ✅ 精确 |
| **扭矩** | 改装后降低30% | 标准扭矩 |
| **成本** | ¥13（¥5电机+¥8驱动） | ¥8（¥5电机+¥3驱动） |
| **推荐** | ✅ 推荐使用 | 等待实现 |

---

## 📚 相关文档

- [28BYJ48_A4988_配置指南.md](28BYJ48_A4988_配置指南.md) - 改装和接线详细说明
- [README.md](README.md) - 项目总体说明
- [IMPROVEMENTS.md](IMPROVEMENTS.md) - 改进历史

---

## ✅ 快速开始

**如果你是第一次使用：**

```bash
# 1. 打开配置
idf.py menuconfig

# 2. 进入菜单
Component config → Stepper Motor 3D Motion Control

# 3. 确认选择
Motor Driver Type: [*] STEP/DIR Driver  ← 保持默认

# 4. 调整速度（如果用改装28BYJ-48）
Maximum motor speed: 10
Default motor speed: 6

# 5. 保存并编译
S → Q → idf.py build → idf.py flash
```

---

**祝你使用顺利！如有问题请查阅配置指南或提交Issue。** 🎉

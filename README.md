# Unit4: DM4310 左右腿关节同步

> 每次改动内容请写入 CHANGELOG 到 `./docs/changelog/` 目录下，按日期命名。注意 git 管理。并且每次都要推送到远程仓库。

## 定位

**左腿跟随右腿运动 — 手动拖动右腿，左腿自动镜像同步。**

上电 bringup 四台 DM4310 → 捕获零点 → 右腿自由 (零力矩，可手拖) → 左腿高刚度跟随右腿镜像位置。

与 Unit3 的区别：
| | Unit3 | Unit4 |
|------|-------|-------|
| 关节电机控制 | 仅读取角度 | 左腿主动位置跟随 |
| 右腿 | 仅读取 | 零力矩，手动拖动 |
| 左腿 | 仅读取 | 高刚度镜像跟随 |
| 目标 | 角度读取 + 零点标定 | 左右腿同步 Demo |

## 硬件平台
- **MCU**: STM32F407IG (DJI RoboMaster Type-C 板)
- **关节电机**: DM-J4310-2EC × 4 (CAN1: 左腿1,2 / CAN2: 右腿3,4)
- **调试器**: CMSIS-DAP (OpenOCD)

## 电机映射
| 电机编号 | CAN 总线 | 功能 | 控制模式 |
|---------|---------|------|----------|
| 1 | CAN1 | 左关节1 | 位置跟随 (KP=90, KD=1.8) |
| 2 | CAN1 | 左关节2 | 位置跟随 (KP=90, KD=1.8) |
| 3 | CAN2 | 右关节1 | 自由 (KP=0, KD=0) |
| 4 | CAN2 | 右关节2 | 自由 (KP=0, KD=0) |

## 同步逻辑
1. 上电 → DM4310 四关节 bringup (MIT 模式)
2. 自动捕获零点 (当前位置归零)
3. 右腿电机设为 KP=0, KD=0 (零力矩，可手动拖动)
4. 左腿电机设为 KP=90, KD=1.8 (高刚度位置跟踪)
5. 每 10ms: 读取右腿角度 → 计算镜像目标 → 左腿跟随

### 镜像公式
```
left_target[0] = zero[0] + MIRROR_SIGN * (right_pos[2] - zero[2])
left_target[1] = zero[1] + MIRROR_SIGN * (right_pos[3] - zero[3])
```
- `MIRROR_SIGN = -1.0` (左右镜像，转动方向相反)

## 串口输出
UART6 (USART6, 115200 baud) 每 100ms 输出:
```
L1:绝对角度(相对角度) L2:绝对角度(相对角度) R1:绝对角度(相对角度) R2:绝对角度(相对角度)
```
- L1/L2: 左腿关节1/2
- R1/R2: 右腿关节1/2
- 串口输入 'z': 重新捕获零点

## 构建 & 烧录
```bash
export ZEPHYR_BASE=/home/huiming/zephyrproject/zephyr
cmake -B build -DBOARD=robomaster_c -DBOARD_ROOT=.
cmake --build build

openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program build/zephyr/zephyr.elf verify reset exit"
```

## 项目结构
```
Unit4/
  boards/dji/robomaster_c/   # 板级定义 (DTS, Kconfig)
  src/
    main.c                   # 主入口 (左右同步 Demo)
    dm4310_motor.c/h         # DM4310 MIT 驱动
  CMakeLists.txt
  prj.conf
  docs/
```

## 调参指南
| 参数 | 默认值 | 说明 |
|------|--------|------|
| LEFT_HOLD_KP | 90.0 | 左腿跟随刚度 (越大越硬) |
| LEFT_HOLD_KD | 1.8 | 左腿跟随阻尼 (抑制振荡) |
| RIGHT_FREE_KP | 0.0 | 右腿刚度 (0=自由) |
| RIGHT_FREE_KD | 0.0 | 右腿阻尼 (0=无阻力) |
| MIRROR_SIGN | -1.0 | 镜像方向 (1.0 同向, -1.0 反向) |

可通过 OpenOCD 在线修改 `g_dm4310.hold_kp[]` / `g_dm4310.hold_kd[]` 进行实时调参。

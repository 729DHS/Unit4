# Unit4 TODO

## 项目目标

**DM4310 左右腿关节同步 Demo + 运动学**

左腿跟随右腿运动: 右腿零力矩可手拖, 左腿高刚度镜像跟随。同时输出正运动学末端位置。目标是验证关节级同步和运动学计算的正确性。

## 当前状态

- [x] DM4310 MIT 驱动 (bringup + 角度反馈 + MIT 位置控制)
- [x] 零点捕获 (按 'z' 标定)
- [x] 右腿自由 (KP=0, KD=0) / 左腿跟随 (KP=90, KD=1.8)
- [x] 关节级镜像同步
- [x] 正运动学解析解
- [x] 串口输出 (运动学角 / 末端坐标)
- [ ] CAD 标定数据填入
- [ ] 任务级同步 (末端位置同步, 非关节角镜像)
- [ ] 跟随刚度调参

## 待办

### 1. CAD 标定 (必须)

同 Unit3，修改 `src/main.c` 的 `cad_angle_at_zero[]`。

### 2. 关节级同步验证

烧录后:
1. 机子推限位姿势 → 按 'z'
2. 拖动右腿，观察左腿是否镜像跟随
3. 如果方向反了，改 `MIRROR_SIGN` 为 `1.0f`

### 3. 任务级同步 (进阶)

当前同步方式是关节角镜像 (joint space)。更好的方式是末端位置同步 (task space):

```
读取右腿末端 P7_R → 镜像得目标 P7_L = (-P7_R.x, P7_R.y)
→ lk_inverse(P7_L) → 左腿关节角目标 → MIT 位置控制
```

实现步骤:
1. 在 `sync_left_to_right()` 中用 `lk_forward()` 算右腿末端
2. 镜像得到左腿末端目标
3. 用 `lk_inverse()` 反算左腿关节角
4. 将反算结果写入 `target[0]`, `target[1]`

这会比关节角镜像更精确 (因为能补偿机构不对称性)。

### 4. 跟随刚度调参

| 参数 | 默认值 | 过大 | 过小 |
|------|--------|------|------|
| LEFT_HOLD_KP | 90.0 | 振荡/啸叫 | 跟随滞后/无力 |
| LEFT_HOLD_KD | 1.8 | 阻尼过大/响应慢 | 振荡 |
| RIGHT_FREE_KP | 0.0 | 右腿有阻力 | — |
| RIGHT_FREE_KD | 0.0 | 右腿有阻尼 | 太松/惯性漂 |

可通过 OpenOCD 在线修改 `g_dm4310.hold_kp[]` / `g_dm4310.hold_kd[]`。

## 使用流程

```
1. 填入 CAD 标定角度 → 编译烧录
2. 机子推限位姿势 → 按 'z'
3. 右腿设为自由 (KP=0)，用手拖动右腿
4. 串口输出: L:θa,θb→P7(x,y)  R:θa,θb→P7(x,y)
5. 观察左腿是否跟随，末端位置是否合理
```

## 构建

```bash
export ZEPHYR_BASE=/home/huiming/zephyrproject/zephyr
cmake -B build -DBOARD=robomaster_c -DBOARD_ROOT=.
cmake --build build
```

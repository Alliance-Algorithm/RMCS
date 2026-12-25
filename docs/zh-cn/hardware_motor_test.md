# 硬件电机测试（hardware）运行手册

测试入口：`rmcs_bringup/config/hardware.yaml`。

## 1. CAN 口映射

`can_ports` 按口配置，条目格式 `"can_index:MODEL[:motor_id]"`：

```yaml
can_ports:
  - "0:DM8009"
  - "1:LK5010i36"      # LK 型号可为 LK4010i10 / LK5010i10 / LK5010i36 / LK6012i8 / LK4005i10 / LKMHF7015
  - "2:GM6020:2"       # 省略 motor_id 时用全局 motor_id，也可按口单独指定
  - "3:M3508"
```

- `MODEL` 大小写、`-`/`_` 分隔符不敏感，也接受 `4010i10`、`5010i36`、`MG5010Ei36` 等写法
- `can_index: 0/1/2/3` 对应板子 CAN0~CAN3

## 2. 启动

```bash
source /workspaces/RMCS/rmcs_ws/install/setup.bash
ros2 launch rmcs_bringup rmcs.launch.py robot:=hardware
```

## 3. 关键参数

- `can_index`：选择 CAN 口和电机类型
- `motor_id`：电机 ID
- `feedback_id`：DM8009 反馈 ID
- `encoder_zero_point`：LK / DJI 零点
- `angle_bias`：DM8009 角度偏置
- `motor_reversed`：方向反接
- `multi_turn_angle`：LK / DJI 多圈角度

## 4. 遥控行为

- 双下：失能
- 其余：使能
- 双上：定速模式（仅 M3508 以 `fixed_velocity` 闭环旋转，其余通道保持零扭矩）
- 中中：位置模式（左摇杆 X 给角度，左摇杆 Y 给速度上限，上限为 0 时不会动）
- 左上右中：速度模式（右摇杆 Y 给速度）
- 左中右上：扭矩模式（右摇杆 Y 给扭矩）
- LK 4010i10 使能后先自动清错（0x9B）并启动（0x88），确认进入运行态后才发送模式控制帧；
  日志 `extra` 中的 `phase`/`err` 可查看当前驱动状态与锁存错误码。

DM8009 / GM6020 / M3508 使用扭矩测试模式。

## 5. 状态服务

```bash
ros2 service call /rmcs/service/hardware_motor_test_status std_srvs/srv/Trigger "{}"
```

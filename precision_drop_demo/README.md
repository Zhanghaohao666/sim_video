# Precision Drop Demo

这是一个参照 `sim_video/dynamic_landing_demo` 新建的 Gazebo Classic 独立 demo，用来演示无人机挂载电磁吸附荷载，在飞行过程中按计算好的释放点执行精准投掷。

## 场景能力

- 无人机从发射架起飞，悬停后转场进入投掷航线
- 机腹下方带末端电磁铁，荷载在释放前始终跟随机体运动
- 释放点按照重力 + 二次阻力抛体模型预先计算
- 荷载脱离后进入真实物理仿真，自由下落并受到空气阻力影响
- 目标区域为可见的圆形投掷毯，插件会自动输出首落点是否命中

## 目录结构

- `worlds/precision_drop.world`: 投掷训练场景
- `models/precision_drop_drone`: 带电磁末端的无人机模型
- `models/payload_package`: 被投掷的荷载
- `models/target_pad`: 圆形目标毯
- `src/precision_drop_drone_plugin.cc`: 无人机路径规划、释放时机与挂载控制
- `src/payload_ballistics_plugin.cc`: 释放后阻力仿真与首落点判定

## 运行

```bash
cd /mnt/A/hust_myc/sim_video/precision_drop_demo
./run_demo.sh
```

如果只想无界面验证，也可以直接：

```bash
cd /mnt/A/hust_myc/sim_video/precision_drop_demo
./build.sh
export GAZEBO_PLUGIN_PATH="$(pwd)/build:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$(pwd)/models:${GAZEBO_MODEL_PATH:-}"
gzserver worlds/precision_drop.world --verbose
```

## 可调参数

- 目标圆毯半径：改 `models/target_pad/model.sdf` 里的圆柱半径
- 飞行高度、攻击速度、释放前后余量：改 `models/precision_drop_drone/model.sdf` 里的插件参数
- 转场弯曲程度、进入攻击段时的衔接速度、攻击段横向弧线：改 `translate_curve_distance`、`translate_exit_speed_ratio`、`attack_curve_distance`
- 攻击段加速感：改 `attack_acceleration`
- 阻力强度：同步修改无人机插件和荷载插件中的 `drag_factor`

运行时终端会输出类似下面的日志：

- 规划得到的释放距离、预计飞行时间
- 实际释放时刻和释放点
- 荷载首落点坐标、半径误差，以及 `HIT` / `MISS`

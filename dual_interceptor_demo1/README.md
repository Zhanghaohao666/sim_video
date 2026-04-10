# Dual Interceptor Demo

这是一个参考 `sim_video/drone_intercept_demo` 新建的 Gazebo Classic 独立项目，用来演示：

- 一架较快的来袭无人机沿既定航线高速突进
- 目标被发现后，两架较慢的拦截无人机分批起飞实施围追堵截
- 主拦截机在末段撞上来袭机，两机缠斗后继续前冲并最终失控落地
- 另一架侧向堵截无人机脱离战斗，返航回到原地并降落

## 目录结构

- `worlds/dual_interceptor.world`: 三机协同拦截演示场景
- `models/fast_attacker_drone`: 快速来袭无人机
- `models/striker_interceptor_drone`: 执行撞击拦截的主拦截机
- `models/wing_interceptor_drone`: 负责侧向堵截并返航降落的副拦截机
- `src/dual_interceptor_plugin.cc`: 三机飞行、撞击缠斗和返航控制插件

## 运行

```bash
cd /mnt/A/hust_myc/sim_video/dual_interceptor_demo
./run_demo.sh
```

如果只想无界面验证，也可以：

```bash
cd /mnt/A/hust_myc/sim_video/dual_interceptor_demo
./build.sh
export GAZEBO_PLUGIN_PATH="$(pwd)/build:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$(pwd)/models:${GAZEBO_MODEL_PATH:-}"
gzserver worlds/dual_interceptor.world --verbose
```

## 可调参数

- 快速来袭机航线与目标点：改 `models/striker_interceptor_drone/model.sdf` 中的 `attacker_*`、`attack_target_*`
- 两架拦截机出动时机与围堵姿态：改同文件中的 `striker_*`、`wing_*`
- 撞击后缠斗前冲和落地效果：改 `impact_distance`、`entangled_*`

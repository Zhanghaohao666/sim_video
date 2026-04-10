# Drone Intercept Demo

这是一个参照 `sim_video/dynamic_landing_demo` 新建的 Gazebo Classic 独立项目，用来演示：

- 一架来袭无人机沿既定航线向目标区域突进
- 另一架拦截无人机从侧后方起飞，速度略快于来袭机
- 拦截机先走一段指定路线，再切入末段追击并实施撞击拦截
- 撞击后两架无人机保持纠缠状态，一起坠落到地面

## 目录结构

- `worlds/drone_intercept.world`: 拦截演示场景
- `models/attacker_drone`: 来袭无人机
- `models/interceptor_drone`: 拦截无人机
- `src/drone_intercept_plugin.cc`: 双机飞行、碰撞和共同坠落控制插件

## 运行

```bash
cd /mnt/A/hust_myc/sim_video/drone_intercept_demo
./run_demo.sh
```

如果只想无界面验证，也可以：

```bash
cd /mnt/A/hust_myc/sim_video/drone_intercept_demo
./build.sh
export GAZEBO_PLUGIN_PATH="$(pwd)/build:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$(pwd)/models:${GAZEBO_MODEL_PATH:-}"
gzserver worlds/drone_intercept.world --verbose
```

## 可调参数

- 来袭航线和攻击目标：改 `models/interceptor_drone/model.sdf` 里的 `attacker_ingress_*`、`attack_target_*`
- 拦截机起飞延迟、速度和路线点：改同文件中的 `interceptor_*`
- 撞击判定和坠落手感：改 `impact_distance`、`crash_gravity`、`crash_drag`

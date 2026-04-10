# Triple Interceptor Demo

这是一个参考 `sim_video/dual_interceptor_demo1` 新建的 Gazebo Classic 独立项目，用来演示：

- 一架高速来袭攻击无人机沿既定航线突防
- 三架较慢的防御无人机分工协同起飞，对攻击机实施夹逼围堵
- 主拦截机在两翼配合压缩机动空间后完成末段撞击，与攻击机一起失控坠落
- 另外两架支援拦截机脱离接触，飞回各自起飞点并完成降落

## 目录结构

- `worlds/triple_interceptor.world`: 四机协同拦截演示场景
- `models/fast_attacker_drone`: 高速来袭攻击无人机
- `models/striker_interceptor_drone`: 执行最终撞击的主拦截机
- `models/wing_interceptor_drone`: 可复用的慢速支援拦截机模型，场景中实例化为两架
- `src/triple_interceptor_plugin.cc`: 三机围堵、撞击缠斗和返航降落控制插件

## 运行

```bash
cd /mnt/A/hust_myc/sim_video/triple_interceptor_demo1
./run_demo.sh
```

如果只想无界面验证，也可以：

```bash
cd /mnt/A/hust_myc/sim_video/triple_interceptor_demo1
./build.sh
export GAZEBO_PLUGIN_PATH="$(pwd)/build:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$(pwd)/models:${GAZEBO_MODEL_PATH:-}"
gzserver worlds/triple_interceptor.world --verbose
```

## 可调参数

- 攻击机航线与速度：改 `models/striker_interceptor_drone/model.sdf` 中的 `attacker_*`、`attack_target_*`
- 主拦截机撞击节奏：改 `striker_*`、`impact_distance`、`force_impact_time`
- 两翼围堵与返航：改 `escort_*`、`pincer_*`
- 撞击后缠斗和坠落效果：改 `entangled_*`

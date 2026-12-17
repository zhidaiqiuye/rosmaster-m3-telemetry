# ROSMASTER-M3 开发参考

后续开发优先查阅[亚博智能 ROSMASTER-M3 官方教程](https://www.yahboom.com/study/ROSMASTER-M3)，结合项目代码和实车配置核对接口。以下为 2026-12-17 查阅的重点章节。

- [底盘控制](https://www.yahboom.com/build?id=15968&cid=722)与[状态估计](https://www.yahboom.com/build?id=15971&cid=722)中，底盘接收 `/cmd_vel`（Twist），`/battery` 返回电压（V）。融合节点使用轮式里程计 `/odom_raw` 和惯性数据 `/imu/data_raw` 生成 `/odom`。
- [远程可视化](https://www.yahboom.com/build?id=15972&cid=722)使用 Foxglove Bridge。项目另有 rosbridge 和 UDP 接入，具体配置见 README.md。
- [线速度标定](https://www.yahboom.com/build?id=15973&cid=722)和[角速度标定](https://www.yahboom.com/build?id=15974&cid=722)分别用于排查直线行驶和转向误差。
- [雷达融合与过滤](https://www.yahboom.com/build?id=15979&cid=722)区分单、双雷达原始话题，融合后为 `/scan_multi`，过滤后为 `/scan`。
- [多车控制](https://www.yahboom.com/build?id=16070&cid=722)示例在同一 ROS 域中给各车设置不同命名空间，但共用全局 `/cmd_vel`。单车遥控时核对实际订阅关系和各车隔离方式，避免其他车辆响应。另见[多车导航](https://www.yahboom.com/build?id=16071&cid=722)和[多车编队](https://www.yahboom.com/build?id=16072&cid=722)。

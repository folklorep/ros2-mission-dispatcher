# 导航超时后，什么时候可以重发目标？

调度器向 Nav2 提交了目标，却迟迟没收到结果。直接再发一次有可能让同一个任务执行两次。这个实验把“收到取消回执”和“收到旧目标的最终结果”拆开控制，观察重试次数以及持久化记录。

[查看自动化运行记录](https://github.com/folklorep/ros2-mission-dispatcher/actions/workflows/recovery.yml) · [调度逻辑](mission_dispatcher/node.py) · [重启恢复](RECOVERY.md)

## ROS 2 Jazzy 通信实验

在独立的 ROS 2 节点中启动一个可控的 `NavigateToPose` 服务端，使用实际的 rclpy Action 通信和临时 SQLite 数据库。服务端控制结果和返回时机。每个用例核对服务端收到的目标 UUID 数量、取消对象，以及最后一条 `/mission/status` 消息与数据库的状态、尝试次数和错误码。

| 场景 | 服务端动作 | 预期目标数 | 任务结果 |
|---|---|---:|---|
| 正常到达 | 首次成功 | 1 | DONE |
| 瞬时中止 | 首次 ABORTED，下一次成功 | 2 | DONE |
| 超时且确认取消 | 接受取消，旧目标返回 CANCELED，下一次成功 | 2 | DONE |
| 取消回执已到，终态迟到 | 接受取消，直到调度器完成决策才放行结果 | 1 | FAILED / UNCONFIRMED |

最后两个场景只改变旧目标的结果何时可见。调度器超时后最多等 1 秒接收取消回执，再等最多 1 秒核实结果。收到迟到的成功会按成功处理。用户主动取消、节点关闭均不会触发自动重试。

在安装好 Jazzy、`nav2_msgs` 和 PyYAML 的隔离 Linux 环境中，从仓库根目录运行下列命令。测试会生成独立话题名，不需要 Gazebo。

```bash
source /opt/ros/jazzy/setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=78 \
  PYTHONPATH="$PWD:$PYTHONPATH" python3 -u test/ros_jazzy_lab.py
```

## Gazebo 返程取消

[仿真脚本](test/gazebo_cancel_lab.py) 在 GitHub 托管的 Linux 容器内运行，用私有 Gazebo 分区启动 TurtleBot3。使用 [原有三步任务](missions/demo_3_steps.yaml)，每步最多尝试一次，便于发现多发的目标。

1. 等待激光、AMCL 定位、仿真时钟与导航服务就绪。
2. 从出生点前往 A 点，停留两秒，启动返程。只在第二个 Nav2 目标处于执行状态时调用 `/mission/cancel`。
3. 要求 Nav2 报告已取消，任务状态为 CANCELED，步骤记录依次为 SUCCEEDED、SUCCEEDED、CANCELED。同时检查仅出现两个目标 ID，且 AMCL 的 x 坐标变化超过 1 米。

要复现，在 GitHub Actions 选择 **Recovery checks → Run workflow**，查看 `gazebo` 作业。请勿在连接实体机器人的网络运行此仿真脚本。

## 不安装 ROS 的复查办法

安装 pytest 和仓库的 `requirements-vision.txt` 后运行以下测试。离线用例用替身控制时钟、服务端和通信故障，数据库为临时 SQLite。

```bash
python -m pytest test/test_node_offline.py -q -k "timeout or inflight or transport"
python recovery_lab.py
```

## 边界

`UNCONFIRMED` 只阻止本次任务自动重发。再次启动可能创建新任务，应先确认旧目标已结束。Nav2 报告的目标终态不能证明实际底盘已停稳。实验没有验证物理制动、多机竞争或断电安全。

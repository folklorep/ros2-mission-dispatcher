# 箱子换位后，目标点也会跟着变吗？

[下载单文件离线回放](https://raw.githubusercontent.com/folklorep/ros2-mission-dispatcher/main/vision.html) · [定位与校验](mission_dispatcher/vision.py) · [测试](test/test_vision.py)

输入「去找工具箱，等2秒，返回出生点」。工具箱贴 17 号标记，资料箱贴 23 号标记。同一句话在交换两只箱子的位置后会生成不同的任务指纹。回放展示缩小后的相机帧，识别基于原始 800 × 640 合成图。将 vision.html 保存到本机再用浏览器打开。

## 离线复现

```bash
python -m pip install -r requirements-vision.txt pytest
python vision_lab.py --case normal --save plan.yaml
python vision_lab.py --case swap
python vision_lab.py --command "请找资料箱"
python vision_lab.py --benchmark
python -m pytest test -q
python render_vision.py
```

执行 `python vision_lab.py --case duplicate` 应返回 hold 和退出码 2。工具只向新文件写入成功的计划，失败不会删除之前的文件，不能把旧文件存在当作本次成功。导出的 JSON 兼容项目的 YAML 加载器。支持用 `--frames a.png b.png c.png` 输入三帧符合下列场地约定的图像。请确保按时间顺序采集，程序不验证时间戳。

## 如何判定

1. 用受限中文语法选择物品，可附加等待 1 到 30 秒及返程。此入口独立于已有的大模型调用。
2. 使用 OpenCV ArUco DICT_4X4_50 解码。标记中心取两条对角线的投影交点。四角标记 0、1、2、3 在 map 内依次为 (-3,1)、(1,1)、(1,-2)、(-3,-2)，单位为米。仅用于同平面俯视仿真。
3. 估计图像到地图的单应矩阵。独立标记 4 位于 (-1,0.5)，检查误差不能超过 4 cm。三帧中目标必须唯一，落在同一个半径 18 cm 的放置区，位置差不超过 5 cm。
4. 只有 A (0,0) 与出生点旁 (-2,0) 两个放置区。将物品关联到旁边的预设停靠点，避免直接把物品中心当作导航目标。使用调度器的 Step、计划摘要和同一个加载器做往返测试。

## 测试边界

每类场景使用 8 个随机种子改变透视、旋转、模糊与噪声。64 组三帧序列中，原位和换位共 16 组应生成计划，其余 48 组应拒绝。拒绝场景包括目标缺失、标记重号、位置漂移、放置区外、检查点偏移和锚点遮挡。基准逐组核对结果，输出合成数据的最大定位误差。

标记编号代表物品身份，无法识别未贴标物品。这里没有实测相机标定、实时避障或实机导航。程序不会调用 ROS、发出运动指令或启动 Gazebo。已有的 [导航录像](docs/demo.mp4) 演示原来的固定路线。

# UR10e Lite · 轻量研究框架

[English](README.md) · [39 条实验经验](experience/README.md) · [控制器接入示例](docs/controller.md) · [Apache-2.0](LICENSE)

第一次用这套框架，可以先在没有机械臂的电脑上跑一圈八字，看看路径如何变成关节速度请求，再用记录的数据逐拍复算。
如果只想查实验中遇到的问题，直接下载 [离线经验库](experience/index.html)，用浏览器打开，输入“断帧”“零漂”或“程序缓存”即可。

## 1. 在 Ubuntu 22.04 上构建

在仓库根目录运行。默认示例不依赖 ROS、机械臂或力传感器。

```sh
sudo apt-get update
sudo apt-get install -y build-essential cmake libeigen3-dev libjsoncpp-dev libyaml-cpp-dev libfcl-dev libboost-dev python3-numpy
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
```

## 2. 跑一圈自由空间八字

```sh
out="$(mktemp -d)/eight"
./build/ur run --scenario examples/eight.json --out "$out"
./build/ur replay "$out"
python3 tools/tlog.py "$out/kwr.tlog"
```

示例有 2,000 拍轨迹和 100 拍收尾，回放应显示 `"ticks":2100` 和 `"match":true`。
打开 `samples.jsonl`，逐拍看参考关节角 `reference_q_rad`、请求速度 `request_qd_rad_s` 和当前关节角 `actual_q_rad`。
这里的实际关节角来自离线模型，`kwr.tlog` 写入的是演示格式用的零样本，不能用来判断接触力或实机精度。

## 3. 从自己关心的问题开始

| 想做什么 | 入口 |
|---|---|
| 换成自己的控制算法 | [控制器接口](src/control/controller.hpp) 和 [输入输出说明](docs/controller.md) |
| 计算正逆运动学、规划轨迹、核对 Home 六轴和自碰撞 | [运动库](docs/motion.md) |
| 看主机怎么发送、示教器怎么接收、机器人状态怎么读回 | [通信说明](docs/communication.md) 和 [本机回环](tests/wire_loopback.cpp) |
| 记录自己机械臂的关节角和 TCP 位姿 | [RTDE 只读采集](docs/capture.md) |
| 接入昆维 KWR75，做去皮、重力变化补偿和力矩移点 | [传感器](docs/sensor.md) |
| 保存原始帧、检查丢帧、读取中断文件 | [TLOG 记录](docs/recording.md) |
| 学习怎么做单项对照、定位重构引起的退步 | [实验设计与重构三问](codex-app-ur10e-lite/references/experiments.md) |

### 目录结构

`src/` 是 C++20 代码，`examples/` 是示例任务，`config/` 是空地址配置模板，`tests/` 有假设备和功能测试。
`tp/` 放示教器脚本模板，`tools/` 放读数工具，`experience/` 放经验库页面。
技能和网页共用一份[案例表](codex-app-ur10e-lite/references/experience/lessons.tsv)。

## 4. Codex App

从仓库根目录复制完整技能目录。已有同名安装时下面的命令会保留原文件。

```sh
dest="$HOME/.agents/skills"
mkdir -p "$dest"
test ! -e "$dest/codex-app-ur10e-lite" && cp -R codex-app-ur10e-lite "$dest/"
```

新开会话后可以直接问“`$codex-app-ur10e-lite` 帮我看一下这段 RTDE 记录，怎么区分真的缺帧和程序读得晚？”
技能单独安装后也能检索案例，编译示例需要另有源码。

## 5. Claude CLI

把 [Claude Code 指引](claude-code-cli/CLAUDE.ur10e-lite.md) 合并到项目的 `CLAUDE.md`，保留项目根目录下的 `codex-app-ur10e-lite/references/`。
例如可以问“示教器显示程序在运行，为什么主机还在等回连？先查历史案例，再看我的日志。”

## 隐私和实机范围

`run`、`goto`、`home` 仅离线运行，`mark` 从已有快照保存点位，`replay` 复算离线请求。
只有 `record` 和 `teach` 在明确传入 `--io` 配置时订阅 RTDE 输出，两者都不发运动请求，也不切换 Freedrive。
KWR75 采集和反向通信由 C++ 库提供，示教器模板含真实运动指令，示例不会加载或执行。
接入自己的设备时需要独立确认控制器版本、工具、标定、限值与现场风险。
公开版仅做离线和本机回环验证，未包含私人台架配置、自动恢复服务及未发表的接触控制算法。
请将实际采集文件和站点配置保存在版本库外。

[依赖说明](DEPENDENCIES.md) · [版本记录](CHANGELOG.md)

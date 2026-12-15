# UR10e 实验经验库

下载 [index.html](index.html)，用浏览器直接打开即可搜索，无需联网或启动服务。
GitHub 文件页默认显示源代码，点击下载原始文件后再打开。
例如输入 `RTDE 断帧` 可查启动积压与运行中断帧的不同排查方法，输入 `P2` 可查示教器程序缓存问题。
展开一条经验后点击“定位到本条”，即可用 `index.html#P2` 这样的页内地址再次定位。

## 从命令行查询

在仓库根目录运行下列命令，仅需 Python 3 标准库。

```sh
notes=codex-app-ur10e-lite/references/experience/build.py
python3 "$notes" --find "RTDE 断帧"
python3 "$notes" --id P1
python3 "$notes" --stage "规划与回程" --json
```

关键词以空格分隔，全部匹配才返回，英文忽略大小写。
编号查询请保留前导零，例如 `--id 01`。
JSON 模式在无结果时返回空数组。

## 使用边界

这 39 条经验来自不同时间和软件版本的实验记录，保留历史编号方便引用。
每条以现象为题，列出原因或待核实的线索、处理方法和核对步骤。
引用时请说明当前任务是否有同类证据，不能据此认定公开版已复现或修复某一故障。
检查建议优先使用已有记录和离线测试，经验库不会连接控制柜，也不授予设备操作权限。

## 更新与复核

只在 [lessons.tsv](../codex-app-ur10e-lite/references/experience/lessons.tsv) 维护条目内容，技能包与命令行直接读取这份表。
修改条目或 [页面模板](../codex-app-ur10e-lite/references/experience/page.html) 后，重新生成离线页并运行测试。

```sh
python3 codex-app-ur10e-lite/references/experience/build.py --html experience/index.html
python3 experience/test_notes.py
```

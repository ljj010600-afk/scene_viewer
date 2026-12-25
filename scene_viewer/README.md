# nuPlan Mini 场景回放

项目位于 `/home/lenovo/Research/nuplan-devkit/scene_viewer/`。可在 Windows 资源管理器地址栏粘贴以下路径，或在 VS Code 的 WSL 窗口直接打开项目。

```text
\\wsl.localhost\Ubuntu-22.04\home\lenovo\Research\nuplan-devkit\scene_viewer
```

## 最快的播放方法

1. 用 Edge 或 Chrome 打开单文件 **nuPlan_Mini_场景分类清单.html**。清单无需联网。默认按官方标签分组显示代表片段。可以按中文大类、官方类型、城市、日志与 token 搜索。
2. 点击 **复制命令**，在 Ubuntu-22.04 的终端粘贴并按回车。脚本会激活已有的 nuplan 环境，加载地图和轨迹，随后自动播放。需要 WSLg 图形界面。
3. 若要自己在代码里换场景，请点 **复制选择码**，只替换 play.py 顶部 SCENE 的引号内内容。保存后在 Ubuntu 中执行以下命令。

```bash
cd /home/lenovo/Research/nuplan-devkit/scene_viewer
bash play.sh
```

也可以用下面的完整示例，命令行参数优先于文件中的默认值。

```bash
source /home/lenovo/Research/activate.sh
cd /home/lenovo/Research/nuplan-devkit/scene_viewer
python play.py 0a477cf2ac6955e8:starting_left_turn
python play.py 05f9092e219d59f2:changing_lane_to_right --width 80 --speed 0.5
python play.py 9e30155b8bb55fd9:changing_lane_to_left --before 5 --after 15 --mp4
```

每次关闭播放窗口后再执行下一条。单独填 16 位 lidar_pc token 也可以。同一时刻可能有多个标签，只填 token 会用第一个标签作为标题。选择码包含分类名，可以准确显示所选类别。

## 播放界面和视频

- 空格、点击画面或 Pause / Play 暂停和继续。左右键或 Prev / Next 逐帧查看。拖动进度条定位，Tag 精确跳到所选 token 对应的帧。侧栏顶部为标签帧，下方显示当前帧 token 与 lidar_pc 原始微秒时间戳。倍速菜单支持 0.25 到 2 倍，Esc 关闭。
- 点击 Save MP4 将完整片段导出到 `/home/lenovo/Research/results/scene_viewer/videos/`。命令末尾追加 `--mp4` 可直接导出，无需打开播放窗口。也可指定完整的新文件路径，如 `--mp4 /mnt/d/桌面/我的场景.mp4`。使用系统中的 FFmpeg，保留已有同名文件。导出保持原速。
- 画面采用 1920 × 1080 分辨率，北向上，自车居中。地图为无网格白底，浅灰色表示可行驶区域。黄色表示自车及其朝向，青绿色实线为已行驶轨迹，青绿色点线为后续日志轨迹。蓝色表示其他车辆，橙色表示行人，紫色表示骑行者，棕色表示静态物体。红黄绿圆点表示入口位于视野内的连接段已知信号，箭头指向连接段出口行驶方向。共用入口时沿基线错开放置，边缘空间不足时用引线标出。信号位置不代表实际灯杆位置。缺失或未知状态不画。底部黄色三角为标签时间。所有目标按日志中的长宽和航向绘制，车辆轮廓向内绘制。计数包含与地图视野有正面积交集的目标，部分进入视野也计入，不含自车。
- 地图及逐帧观测使用 NuPlanScenario 和 nuPlan 地图接口。画面是原始日志的俯视重建。未接入相机视频、DSMPlanner 的预测轨迹或闭环仿真轨迹。初试选项只复用 24 个场景的时间点和标签。
- 默认取前 3 秒与后 12 秒，日志首尾会自动平移时间窗。保留时间窗内所有原始帧（约 20 Hz）。播放进度、速度曲线和 MP4 均使用相对首帧的日志时间，最后一帧保留 50 毫秒。实时播放受渲染性能影响，逐帧检查请暂停后用方向键。WIDTH_M 越小画面越近，可设 40 到 300 米。片段总长上限 60 秒。

## 清单范围与重建

本机 v1.1 Mini 共 64 个数据库。63 个有官方标签，另 1 个可以从未标注帧访问。共 518,999 个索引帧，其中 390,186 帧有标签。一个时间点可以属于多类，共有 821,831 条去重后的时间点与标签组合。中文大类由本工具整理，英文名称来自原始 scenario_tag。按同一日志、同一标签、相邻间隔不超过 1 秒合并连续帧，得到 9,080 个代表片段。它们可能重叠。部分片段的动作可能不完整或与标签的直观含义不完全相符。该清单用于浏览，未应用官方闭环评测对导航目标及日志边界的全部过滤条件。

索引存放在 `/home/lenovo/Research/results/scene_viewer/mini.sqlite`。WSL 版 HTML 清单也在这个目录。更换数据集后可运行以下命令重新扫描、生成清单并检查读取和绘制。

```bash
source /home/lenovo/Research/activate.sh
cd /home/lenovo/Research/nuplan-devkit/scene_viewer
python build_catalog.py
python verify.py
```

原始数据库只读打开。脚本不改动官方规划器、DSMPlanner 工程或已有实验记录。若从压缩包恢复到同一环境，没有索引时首次播放会自动建立索引。此版本使用本机 Windows 的微软雅黑和 Segoe UI 字体。

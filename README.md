# NRPathfinding2D

面向 2D 地图的网格化自动寻路：将原图离散为红白可通行格子，并支持四方向、八方向与六边形寻路。

## 环境

- Unity **2021.3.45f1c1**
- Universal Render Pipeline **12.1.15**（见 `Packages/manifest.json`）

用这个版本打开仓库根目录。Unity 会在本机生成 `Library`、`Logs`、`Temp`、`obj`、`UserSettings` 以及 `.csproj`、`.sln`。这些目录已写入 `.gitignore`，不要提交。

## 目录

| 路径 | 内容 |
| --- | --- |
| `Assets/NRPathfinding` | 寻路运行时与编辑器 |
| `Assets/Scenes/SampleScene.unity` | 海滩地图演示 |
| `Assets/1_1.png` | 海滩原图 |
| `Assets/GameMaps/Beach_01` | 已导出的导航数据与红白遮罩 |
| `ProjectSettings`、`Packages` | 打开工程所需的版本与配置 |

## 运行演示

1. 用 Unity 2021.3.45f1c1 打开本目录。
2. 打开 `Assets/Scenes/SampleScene.unity`。
3. 进入播放。

播放后会在地图上生成 100 个单位并各自寻路。画面上原有的三个色块仍可操作：

- 左键：让当前选中的角色走向点击位置
- `1` `2` `3`：切换角色
- `M`：让这三个角色走向随机终点
- `F9`：清掉上一批，再生成 100 个

不想每次播放都生成 100 个时，取消 `NRNavigationAgent2D` 上「进入播放就跑」的勾选。

## 制作导航图

菜单：**NRPathfinding → Navigation Map Editor 2D**。

- 红色：不可通行
- 白色：可通行
- 邻接：四方向、八方向、六边形

导出 `.bytes` 后，挂到场景里的 `NRNavigationManager2D`。地图若画在 Canvas 上，把整张地图 Image 的 RectTransform 拖到 `mapRect`。

编辑器里的「优化连续路径」只影响窗口里的绿线。角色实际走路时，以场景里 `NRNavigation2D` 上的同名开关为准。漏斗目前只处理四方向。

## 寻路

一张导航图在 `Initialize` 时建好，多个角色共用。单次寻路当场算完；大量角色走分帧队列，同一个终点人数够多时共用一次距离场。搜索默认是 A*。四方向或八方向、且斜向代价为欧氏距离时，可以改用 JPS。

---
title: 'BCD 再记'
excerpt: '最近调试商用扫地机的时候在BCD的区域分割中又出现了一些与当前圆弧+直线分段路径下发架构的冲突，每当看起这部分的代码就一个感觉原理理解简单代码又"臭"又长。'
publishDate: '2026-12-14'
tags:
  - Robotics
  - Path Planning
  - Algorithms
  - BoustrophedonBezier
---

## 1. 背景与目标

覆盖式清扫通常先将自由空间分解为若干 Cell，再选择入口、生成往复式清扫线以及直线和圆弧连接。本文记录 Q5 中基于轮廓事件的 BCD（Boustrophedon Cellular Decomposition）实现，并针对实测调试图中 Ceiling/Floor 剧烈变化导致的长斜跨问题，设计覆盖规划入口处的边界裁剪方案。

核心区别：**拓扑合法的 Cell 不一定具有适合弓字形清扫的几何形状。** BCD 负责连通性，边界预处理负责改善几何条件，最终路径仍需进行可达性、碰撞及覆盖率验证。

## 2. 区域分割总体架构

```mermaid
flowchart TD
    A[原始地图与轮廓] --> B[构建黑白地图]
    B --> C[GenerateWallEventList / GenerateObstacleEventList]
    C --> D[SliceListGenerator]
    D --> E[ExecuteCellDecomposition]
    E --> F[AlignCellCorner]
    F --> G[FilterCells]
    G --> H[renumberCellIndex]
    H --> I[原始 Cell Graph]
    I --> J[入口选择与覆盖规划]
```

`ConstructCellGraph()` 是流程调度入口。根据 `original_map.size()` 创建全黑三通道地图，将墙体轮廓内部填白、障碍物填黑；注意它并非直接对原地图阈值化。随后提取事件并按 X 坐标组织切片。

```cpp
cv::Mat3b map(original_map.size());
map.setTo(cv::Scalar(0, 0, 0));
cv::fillPoly(map, wall_contours, cv::Scalar(255, 255, 255));
cv::fillPoly(map, obstacle_contours, cv::Scalar(0, 0, 0));

auto wall_event_list = points_classifier_ptr->GenerateWallEventList(map, wall);
auto obstacle_event_list = points_classifier_ptr->GenerateObstacleEventList(map, obstacles);
auto slice_list = points_classifier_ptr->SliceListGenerator(wall_event_list, obstacle_event_list);

std::vector<CellNode> cell_graph;
std::vector<int> cell_index_slice;
std::vector<int> original_cell_index_slice;

// 建议补充返回值检查，避免继续使用部分分割结果
if (!ExecuteCellDecomposition(cell_graph, cell_index_slice, original_cell_index_slice, slice_list))
{
    std::cerr << "ExecuteCellDecomposition failed." << std::endl;
    return {};
}

AlignCellCorner(cell_graph);
std::vector<CellNode> pass_cell_graph;
FilterCells(cell_graph, pass_cell_graph);
renumberCellIndex(pass_cell_graph);
return pass_cell_graph;
```

以上为主流程摘录及建议修改，不是原函数的完整替换。原实现还输出 `floor_and_ceiling.txt`、`cell_graph_raw_debug.jpg`（已进行角点修正）、`cell_graph_pass_before_renumber_debug.jpg`、`cell_graph_pass_debug.jpg`。建议先创建输出目录，并检查文件是否打开成功。`FilterCells()` 的具体规则、重新编号是否同步更新邻接关系，需要检查各自实现。

## 3. ExecuteCellDecomposition 核心机制

源码见 [ExecuteCellDecomposition.cpp](ExecuteCellDecomposition.cpp)。每个切片经过 `FilterSlice()` 后保存活动 Cell 快照，再依次遍历墙体事件、障碍物事件、上下边界事件。这个顺序不能在重构时随意改变。

| 状态变量 | 含义 |
|---|---|
| `cell_graph` | 全局 Cell 集合，结束活动状态不等于删除节点 |
| `cell_index_slice` | 当前活动 Cell 索引，按图像 Y 方向排列 |
| `original_cell_index_slice` | 处理当前切片之前的活动索引快照 |
| `rewrite` | 目标索引是否不在当前切片的初始快照中 |
| `isUsed` | 事件是否已被使用；末尾边界更新时据此跳过 |

### 3.1 五类拓扑操作

| 操作 | 墙体事件 | 障碍物事件 | 底层函数 | 局部活动数量变化 |
|---|---|---|---|---|
| 创建 | IN_EX / IN_BOTTOM_EX | INNER_IN / INNER_IN_BOTTOM | ExecuteInnerOpenOperation | 0→1 |
| 分裂 | INNER_IN_EX / INNER_IN_BOTTOM_EX | IN / IN_BOTTOM | ExecuteOpenOperation | 1→2 |
| 合并 | INNER_OUT_EX / INNER_OUT_BOTTOM_EX | OUT / OUT_BOTTOM | ExecuteCloseOperation | 2→1 |
| 结束 | OUT_EX / OUT_BOTTOM_EX | INNER_OUT / INNER_OUT_BOTTOM | ExecuteInnerCloseOperation | 1→0 |
| 延伸 | CEILING / FLOOR | CEILING / FLOOR | ExecuteCeilOperation / ExecuteFloorOperation | 1→1 |

这里的数量变化是预期局部活动区间变化，并不是全局 Cell 数量变化。单点事件和 BOTTOM 双点事件用于处理不同的临界轮廓形态；双点分支依赖 `j-1` 对应 TOP 事件。具体分类规则仍需查看 PointsClassifier。

### 3.2 创建、分裂与合并示例

一个矩形房间内存在矩形障碍物时，扫描线从左向右经过房间起点、障碍物起点、障碍物终点、房间终点。理想事件序列如下：

| 扫描位置 | 活动索引（处理后） | 全局索引 |
|---|---|---|
| 房间起点 | [0] | [0] |
| 障碍物起点 | [1,2] | [0,1,2] |
| 障碍物终点 | [3] | [0,1,2,3] |
| 房间终点 | [] | [0,1,2,3] |

![扫描线分解动画](../../assets/blog/bcd_sweep.gif)

![最终分割结果](../../assets/blog/bcd_final.png)

正常分裂时，先找到满足 `ceiling.back().y < event_y < floor.back().y` 的活动 Cell，再通过当前切片与旧边界 Y 坐标的最小距离匹配得到 `c`、`f`。调用 `ExecuteOpenOperation()` 后，将原活动索引替换为两个新索引。合并则调用 `ExecuteCloseOperation()`，把相邻的两个活动索引替换成一个新索引（非 rewrite 情况）。合并指扫描线右侧重新连通，并不是后处理阶段将历史区域合并成一个区域。

普通边界事件通过 `CountCells(curr_slice, j)` 获取活动索引位置，检查范围后更新 Ceiling/Floor。尚未提供 CountCells 或底层操作实现，因此具体计数规则、邻接关系写入及角点修正细节不作断言。

### 3.3 rewrite：同一切片内的多次拓扑变化

```cpp
rewrite = std::find(original_cell_index_slice.begin(), original_cell_index_slice.end(),
                    cell_index_slice[k]) == original_cell_index_slice.end();
```

若两个障碍物在同一 X 坐标开始，第一次分裂将 `[0]` 变为 `[1,2]`，第二次分裂 Cell 2 时，它不在初始快照 `[0]` 中，故 `rewrite=true`。活动索引更新分支保留 Cell 2 的索引并插入 Cell 3，得到 `[1,2,3]`。设计意图是减少同一切片内零宽度的中间 Cell；具体几何覆盖行为需由底层操作确认。合并分支的 rewrite 判断使用上方 Cell 索引。

![rewrite 动画](../../assets/blog/bcd_rewrite.gif)

### 3.4 工程风险与调试建议

- 合并条件仅使用上 Cell 的 ceiling 和下 Cell 的 floor，未直接限制事件位于间隙内；不能贸然收紧条件，斜边会导致跨切片位置变化。
- 最近 Y 匹配没有约束事件类型或 `isUsed`，可能出现错误边界关联。
- BOTTOM 分支须检查 `j>0` 且前一事件确实为匹配 TOP 类型。
- IN_EX/IN_BOTTOM_EX 的多个插入条件不是互斥的，应验证同一事件是否可能重复创建。
- `.back()` 依赖边界非空，`CountCells` 应验证上下界；结束后还可检查活动索引是否为空及事件是否正确消费。
- 上层必须检查分解返回值；过滤和重新编号应验证邻接引用有效性。

建议记录 `slice_x`、`event_type`、`rewrite`、活动索引前后快照、Cell 边界与邻接信息，实现真实执行回放；逐切片调试文件仅在调试模式打开，避免实机磁盘 I/O 开销。

## 4. Python 3 扫描线可视化仿真

本节代码为前面生成的教学仿真源码，使用预设几何和事件序列，不是 762 行 C++ 算法的 Python 等价移植，也不能证明真实地图分割正确。完整脚本另存为 [bcd_visualizer.py](../../assets/blog/bcd_visualizer.py)。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install 'numpy<2' matplotlib==3.8.4 pillow
.venv/bin/python bcd_visualizer.py --output ./debug
```

Ubuntu 22.04 上若出现系统 Matplotlib 3.5.1 与用户级 3.8.4 混用（`cannot import name 'docstring'`），也可先使用 `python3 -s bcd_visualizer.py --output ./debug`，前提是系统依赖完整。`-s` 禁用用户级包路径，版本检查本身不会切换版本。`--show` 需要可用的图形后端。默认保存 GIF 和 PNG。

### 4.1 完整 Python 源码

```python
#!/usr/bin/env python3
"""Teaching visualization of ExecuteCellDecomposition, not a C++ port.
Run: python3 bcd_visualizer.py [--show] [--output DIR]
Dependencies: matplotlib, pillow. Coordinates are illustrative pixels.
"""
import argparse
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.animation import FuncAnimation, PillowWriter

# (x, y, width, height); image coordinates, y increases downward.
CELLS = [(0, 0, 4, 10), (4, 0, 5, 3), (4, 7, 5, 3), (9, 0, 5, 10)]
FRAMES = [(-1, [], [], [], 'Before scan', 'No active cells'),
          (0, [0], [], [0], 'IN_BOTTOM_EX | CREATE 0 -> 1', 'ExecuteInnerOpenOperation'),
          (2, [0], [0], [0], 'CEILING / FLOOR | EXTEND 1 -> 1', 'ExecuteCeilOperation / ExecuteFloorOperation'),
          (4, [1, 2], [0], [0, 1, 2], 'IN_BOTTOM | SPLIT 1 -> 2', 'ExecuteOpenOperation; rewrite = false'),
          (6, [1, 2], [1, 2], [0, 1, 2], 'CEILING / FLOOR | EXTEND 1 -> 1', 'Update both active cells'),
          (9, [3], [1, 2], [0, 1, 2, 3], 'OUT_BOTTOM | MERGE 2 -> 1', 'ExecuteCloseOperation; rewrite = false'),
          (12, [3], [3], [0, 1, 2, 3], 'CEILING / FLOOR | EXTEND 1 -> 1', 'Update cell 3 boundaries'),
          (14, [], [3], [0, 1, 2, 3], 'OUT_BOTTOM_EX | FINISH 1 -> 0', 'ExecuteInnerCloseOperation')]

def base(ax, obstacles):
    ax.clear(); ax.set_xlim(-1.5,15.5); ax.set_ylim(11,-1); ax.set_aspect('equal')
    ax.add_patch(Rectangle((0,0),14,10, fill=False, linewidth=2))
    for x,y,w,h in obstacles:
        ax.add_patch(Rectangle((x,y),w,h,facecolor='0.25'))
        ax.text(x+w/2,y+h/2,'Obstacle',ha='center',va='center',color='white',fontsize=9)
    ax.set_xlabel('X / sweep direction →'); ax.set_ylabel('Y (image coordinates)'); ax.set_xticks([0,4,9,14]); ax.set_yticks([0,3,7,10])

def draw(ax, i):
    x,active,old,created,event,op=FRAMES[i]; base(ax,[(4,3,5,4)])
    for j in created:
        a,b,w,h=CELLS[j]; width=max(0,min(w,x-a)); color=f'C{j}'
        if width: ax.add_patch(Rectangle((a,b),width,h,facecolor=color,alpha=.35,edgecolor=color,linewidth=1.5))
        if width>0.8: ax.text(a+width/2,b+h/2,f'Cell {j}',ha='center',va='center',weight='bold')
        if j in active:
            ax.plot([x,x],[b,b+h],color=color,linewidth=5,solid_capstyle='butt')
            ax.scatter([x,x],[b,b+h],color=color,s=32,zorder=5)
            ax.text(x+.13,b+.45,f'C{j}',color=color,fontsize=9,weight='bold')
    ax.axvline(x,linestyle='--',color='0.25',linewidth=1.2)
    ax.set_title(f'{i+1}/8  {event}\n{op}',fontsize=12,pad=12)
    ax.text(0,-.24,f'original_cell_index_slice = {old}\ncell_index_slice = {active}\ncell_graph IDs = {created}',transform=ax.transAxes,va='top',family='monospace',fontsize=10)

def rewrite_draw(ax,i):
    base(ax,[(4,2,5,2),(4,6,5,2)])
    ax.axvline(4,linestyle='--',color='0.25')
    ax.add_patch(Rectangle((0,0),4,10,facecolor='C0',alpha=.3)); ax.text(2,5,'Cell 0',ha='center')
    intervals=[[(0,10,0)],[(0,2,1),(4,10,2)],[(0,2,1),(4,6,2),(8,10,3)]][i]
    for a,b,j in intervals:
        ax.plot([4,4],[a,b],color=f'C{j}',linewidth=6,solid_capstyle='butt'); ax.text(3.8,(a+b)/2,f'C{j}',ha='right',weight='bold')
    if i==1: ax.text(10,8.9,'Second event pending',ha='center',fontsize=9)
    titles=['Before processing x = 4','First split: rewrite = false','Second split: rewrite = true']
    ax.set_title(titles[i],fontsize=13)
    ax.text(0,-.24,f'original_cell_index_slice = [0] (unchanged)\ncell_index_slice = {[[0],[1,2],[1,2,3]][i]}\ncell_graph IDs = {[[0],[0,1,2],[0,1,2,3]][i]}',transform=ax.transAxes,va='top',family='monospace',fontsize=10)

def main():
    p=argparse.ArgumentParser(); p.add_argument('--show',action='store_true'); p.add_argument('--output',type=Path,default=Path('.')); args=p.parse_args(); args.output.mkdir(parents=True,exist_ok=True)
    fig,ax=plt.subplots(figsize=(8,6)); fig.subplots_adjust(bottom=.29,top=.85)
    anim=FuncAnimation(fig,lambda i:draw(ax,i),frames=len(FRAMES),interval=1500,repeat=True)
    anim.save(args.output/'bcd_sweep.gif',writer=PillowWriter(fps=0.8),dpi=105)
    draw(ax,7); fig.savefig(args.output/'bcd_final.png',dpi=150)
    fig2,ax2=plt.subplots(figsize=(8,6)); fig2.subplots_adjust(bottom=.29,top=.85)
    anim2=FuncAnimation(fig2,lambda i:rewrite_draw(ax2,i),frames=3,interval=2200,repeat=True)
    anim2.save(args.output/'bcd_rewrite.gif',writer=PillowWriter(fps=0.5),dpi=105)
    if args.show: plt.show()
    plt.close('all')

if __name__=='__main__': main()
```

## 5. Cell 入口选择

`FindNextEntrance()` 通过 `ComputeCellCornerPoints()` 获取四个角点，必要时用 `rotate_matrix` 变换，然后比较起点到各角点的欧氏距离平方。返回最近角点坐标并通过引用写入 `corner_indicator.indicator`。

$$d_i^2=(x_s-x_i)^2+(y_s-y_i)^2$$

候选角点为 TOPLEFT、BOTTOMLEFT、TOPRIGHT、BOTTOMRIGHT。索引值以消息定义为准。旋转矩阵方向必须保证角点与起点处于同一坐标系。最近欧氏距离不等于最短可行导航路径；正式工程应检查入口可达性、footprint 与角点有效性。异常时直接返回默认点可能被误认成有效入口，建议使用显式成功状态。

## 6. 实际问题：边界突变导致过大斜跨

![原始边界](../../assets/blog/boundary_raw.png)

![标注后的边界](../../assets/blog/boundary_marked.png)

示例中左侧 Floor 急剧变化、中间上下边界较稳定、右侧 Ceiling 急剧变化。此前讨论以 `[92,95]`、`[95,125]`、`[125,129]` 为近似区间，仅作说明，不是从原始 TXT 精确计算的结果。

当扫描过程中自由空间区间数一直为 1 时，BCD 不会仅因边界斜率大而切分区域。但相邻清扫线端点高度差过大，会产生长斜向连接，影响清扫效率和运动连续性。

可选方案：二次拓扑划分（需更新邻接、编号等）、仅裁剪主体规划范围（简单但可能漏扫）、主体清扫加剩余区域补扫（推荐）。第一版先保持原始 Cell Graph 不变。

## 7. FilterCellBoundary：边界几何预处理

设相邻 X 坐标为 $x_i,x_{i+1}$，计算：

$$S_c=\frac{|y_{c,i+1}-y_{c,i}|}{x_{i+1}-x_i},\quad S_f=\frac{|y_{f,i+1}-y_{f,i}|}{x_{i+1}-x_i}$$

$$S=\max(S_c,S_f)$$

当 $S\leq 2$ 认为该区间稳定。从左右分别寻找连续三个稳定区间，以最左稳定段起点和最右稳定段终点为裁剪边界。上下边界同步裁剪；保留点坐标不改变。限制裁剪后 X 跨度不低于 `min_width_pix`，并检查 ceiling.y < floor.y。

示例斜率序列：`14,14,6,0,1,0,...,0,1,0,4,12,12,12`，预计保留 `[95,125]`。若分辨率为 0.05 m/pixel、机器人宽度 0.65 m，最小跨度可暂设 13 pixel，示例保留跨度 30 pixel（1.50 m）。这不是掉头或无碰撞的充分条件。

### 7.1 C++ 实现

以下为前面讨论的第一版规则的整理实现，保留原始 Cell 并按共同 X 坐标裁剪。刻意不插值，不处理同 X 多 Y 或不连续 X，也不删除内部异常。使用整数像素坐标的假设需符合消息定义。

头文件声明：

```cpp
bool FilterCellBoundary(const hibo_msgs::msg::Cell &original_cell,
                        hibo_msgs::msg::Cell &filtered_cell,
                        double max_boundary_slope = 2.0,
                        int min_stable_count = 3,
                        int min_width_pix = 1);
```

```cpp
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

bool BoustrophedonBezierPlanner::FilterCellBoundary(
    const hibo_msgs::msg::Cell &original_cell,
    hibo_msgs::msg::Cell &filtered_cell,
    double max_boundary_slope, int min_stable_count, int min_width_pix)
{
    filtered_cell = original_cell;
    if (original_cell.ceiling.size() < 2 || original_cell.floor.size() < 2 ||
        !std::isfinite(max_boundary_slope) || max_boundary_slope <= 0.0 ||
        min_stable_count < 1 || min_width_pix < 1)
    {
        return false;
    }

    using Point = hibo_msgs::msg::MapPoint2d;
    std::map<int, Point> ceiling_map, floor_map;
    auto index_boundary = [](const auto &boundary, auto &index)
    {
        for (const auto &p : boundary)
        {
            const int x = static_cast<int>(p.x);
            auto result = index.emplace(x, p);
            if (!result.second && result.first->second.y != p.y)
            {
                return false;
            }
        }
        return true;
    };

    if (!index_boundary(original_cell.ceiling, ceiling_map) ||
        !index_boundary(original_cell.floor, floor_map))
    {
        return false;
    }

    std::vector<int> common_x;
    for (const auto &item : ceiling_map)
    {
        if (floor_map.find(item.first) != floor_map.end())
        {
            common_x.push_back(item.first);
        }
    }
    if (common_x.size() < static_cast<size_t>(min_stable_count) + 1)
    {
        return false;
    }

    std::vector<double> slopes;
    for (size_t i = 1; i < common_x.size(); ++i)
    {
        const int x0 = common_x[i - 1];
        const int x1 = common_x[i];
        const double dx = static_cast<double>(x1) - x0;
        if (dx != 1.0)
        {
            return false;
        }
        const double dc = std::abs(static_cast<double>(ceiling_map.at(x1).y) - ceiling_map.at(x0).y);
        const double df = std::abs(static_cast<double>(floor_map.at(x1).y) - floor_map.at(x0).y);
        slopes.push_back(std::max(dc, df) / dx);
    }

    int left_idx = -1, right_idx = -1, count = 0;
    for (int i = 0; i < static_cast<int>(slopes.size()); ++i)
    {
        count = slopes[i] <= max_boundary_slope ? count + 1 : 0;
        if (count >= min_stable_count)
        {
            left_idx = i - min_stable_count + 1;
            break;
        }
    }
    count = 0;
    for (int i = static_cast<int>(slopes.size()) - 1; i >= 0; --i)
    {
        count = slopes[i] <= max_boundary_slope ? count + 1 : 0;
        if (count >= min_stable_count)
        {
            right_idx = i + min_stable_count;
            break;
        }
    }
    if (left_idx < 0 || right_idx < 0 || left_idx >= right_idx)
    {
        return false;
    }
    const int left_x = common_x[left_idx];
    const int right_x = common_x[right_idx];
    if (right_x - left_x < min_width_pix)
    {
        return false;
    }
    for (int i = left_idx; i <= right_idx; ++i)
    {
        const int x = common_x[i];
        if (ceiling_map.at(x).y >= floor_map.at(x).y)
        {
            return false;
        }
    }

    auto trim_boundary = [left_x, right_x](auto &boundary)
    {
        boundary.erase(std::remove_if(boundary.begin(), boundary.end(),
                                      [left_x, right_x](const auto &p)
                                      {
                                          const int x = static_cast<int>(p.x);
                                          return x < left_x || x > right_x;
                                      }), boundary.end());
    };
    trim_boundary(filtered_cell.ceiling);
    trim_boundary(filtered_cell.floor);

    RCLCPP_INFO(node_->get_logger(),
                "Cell boundary filter: X [%d, %d] -> [%d, %d], ceiling %zu -> %zu, floor %zu -> %zu",
                common_x.front(), common_x.back(), left_x, right_x,
                original_cell.ceiling.size(), filtered_cell.ceiling.size(),
                original_cell.floor.size(), filtered_cell.floor.size());
    return true;
}
```

该函数返回 true 也可能没有实际裁剪。返回 false 时调用方使用原始 Cell；这只是仿真阶段的兼容回退，不保证消除斜跨。若共同 X 范围比原范围小，可能同时裁掉未配对的边缘点；生产版应明确处理该情况。内部异常仍会保留，因此不能把输出称为全段稳定区域。

### 7.2 在 boustrophedonPlan 中集成

将参数 `const hibo_msgs::msg::Cell &cell` 改名为 `original_cell`，不改变 C++ 函数签名。局部 `cell` 用于原有规划逻辑，避免大量修改。

```cpp
hibo_core::TypedPath BoustrophedonBezierPlanner::boustrophedonPlan(
    const hibo_msgs::msg::CornerIndicator &cornerIndicator,
    const hibo_msgs::msg::Cell &original_cell)
{
    nav_msgs::msg::Path global_path;
    std::vector<PathPointType> point_types_;
    const double resolution = costmap_->getResolution();
    if (!std::isfinite(resolution) || resolution <= 0.0 ||
        !std::isfinite(robot_width_) || robot_width_ <= 0.0)
    {
        return {};
    }
    const int robot_width_pix = static_cast<int>(robot_width_ / resolution);
    if (robot_width_pix < 1)
    {
        RCLCPP_ERROR(node_->get_logger(), "Robot width less than one pixel!");
        return {};
    }

    hibo_msgs::msg::Cell cell;
    if (!FilterCellBoundary(original_cell, cell, 2.0, 3, robot_width_pix))
    {
        RCLCPP_WARN(node_->get_logger(), "FilterCellBoundary failed, using original cell.");
        cell = original_cell;
    }

    // 保留原有入口类型转换、调试文件、清扫线生成及路径返回逻辑。
    // 此处仅为入口集成片段，不是完整函数。
}
```

建议保留原始及过滤后的边界文件，格式继续采用 `ceiling x y` / `floor x y`。可用下列配置作为后续参数化方向（需要自行接入 ROS 参数声明与读取，当前代码尚未读取 YAML）：

```yaml
boundary_filter:
  enabled: true
  max_boundary_slope: 2.0
  min_stable_count: 3
  min_width_ratio: 1.0
```

### 7.3 Python 边界裁剪仿真

为便于验证真实边界 TXT，附加 [boundary_filter_demo.py](boundary_filter_demo.py)，支持使用教学数据或读取实际导出的 ceiling/floor 文件。运行：

```bash
python3 boundary_filter_demo.py --output boundary_filter.png
python3 boundary_filter_demo.py --input /path/to/cell.txt --slope 2 --count 3 --min-width 13 --output boundary_filter.png
```

![边界裁剪示例](../../assets/blog/boundary_filter.png)

## 8. 下一阶段：清扫线级别的斜跨检测

边界像素变化率只是代理指标，机器人真实清扫线之间的端点偏移更直接。设相邻清扫线横向间距为 $d$、连接端点纵向差为 $\Delta y$：

$$L=\sqrt{d^2+\Delta y^2},\quad R=\frac{L}{d}=\sqrt{1+(\Delta y/d)^2}$$

例如 d=0.5 m，纵向差 1 m 时 R≈2.24。可先以 R=1.5 为试验阈值，检测实际需要连接的一侧端点；不是两侧全部强制连接。该指标只是直线弦长比，实际圆弧、最小转弯半径与碰撞应单独验证。

## 9. 正式集成架构与验证计划

```mermaid
flowchart TD
    A[原始 Cell Graph] --> B[保留 original_cell]
    B --> C[FilterCellBoundary]
    C --> D[planning_cell]
    D --> E[FindNextEntrance]
    D --> F[boustrophedonPlan]
    E --> G[导航到规划入口]
    F --> H[清扫线连接质量检查]
    H --> I[直线圆弧规划与碰撞验证]
    G --> J[执行清扫]
    I --> J
    B --> K[原始区域覆盖率计算]
    J --> K
    K --> L[未覆盖区域补扫]
```

仿真阶段在 `boustrophedonPlan()` 入口过滤；正式运行必须将同一 planning_cell 提前提供给 `FindNextEntrance()`，否则原入口与新路径起点可能相差很大。若 Cell 还有预计算角点、面积、轮廓等字段，要核查是否需要重算。原始 Cell 继续用于拓扑、覆盖率和补扫，不直接删除被裁剪区域。

建议对照原始与过滤方案测试：规则矩形、两侧陡变、内部突变、窄区域、同 X 多 Y、不连续 X、旋转 Cell、不同角点入口。记录最大斜跨长度、斜跨系数、覆盖率、漏扫面积、转弯次数、任务时间、碰撞检查结果和分割耗时。

## 10. 总结

BCD 拓扑分解 → 几何边界预处理 → 入口选择 → 清扫线生成与连接质量检测 → 连续路径规划 → 覆盖率评估与补扫。各层独立维护，比在原始 762 行事件处理函数中直接混入覆盖路径规则更便于调试和演进。

本文中 C++ 优化代码为建议实现，未在 Q5 ROS 2 工程中编译或实机验证；Python 教学动画为预设事件仿真，边界过滤脚本与真实 C++ 的一致性限于本文所述的整数、连续 X 边界模型。参数均为初始实验值，不能当作量产标定结果。
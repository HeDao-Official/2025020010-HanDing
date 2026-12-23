# Week4 实验报告：由激光测距计算车体坐标

**姓名**：丁晗  
**组别**：组3  
**学号**：2025020010  
**实验环境**：Ubuntu 22.04 LTS + Python 3 + Matplotlib（ROS 2 Humble 环境）

---

## 一、实验目的

* 从自行标注的直角墙面几何模型出发，通过射线求交生成一帧二维激光扫描数据，掌握异常测距（缺测、超量程）的过滤方法并严格保留原始束号。
* 掌握极坐标到雷达直角坐标的投影换算原理，能够在等比例坐标系下绘制墙面与投影点，并通过手算核对将偏差控制在 $0.001\text{ m}$ 以内。
* 掌握二维刚体变换（先旋转后平移）与逆变换（先减平移后负角旋转）的数学原理，将雷达命中点转换至车体坐标系 `base_link` 下生成射线表，为下周的栅格地图更新提供准确输入。

## 二、实验环境

* **操作系统**：Ubuntu 22.04 LTS
* **编程语言与库**：Python 3、`json`、`csv`、`math`、`pathlib`、`matplotlib`
* **开发工具**：VS Code、Ubuntu 终端
* **工作目录**：`~/Week4/丁晗-组3-2025020010-第四周/`（下设 `code/`、`doc/`、`img/`）

> **环境与单位适配说明**：本周实验在独立 Python 3 环境中完成，按任务书要求，`scan.json` 中的角度字段采用**角度制（度）**存储以便人工核对，计算三角函数前通过 `math.radians()` 转换为弧度；而在实际 ROS / ROS 2 的 `sensor_msgs/LaserScan` 消息中，角度字段均直接使用**弧度制**。

## 三、实验内容与实现过程

### 任务 1：生成并过滤测距

#### 1. 原理与功能说明

以激光雷达为原点（$+x$ 向前、$+y$ 向左），设定直角墙面为前墙 $x = a = 2.0\text{ m}$、左墙 $y = b = 1.5\text{ m}$。扫描参数设定为：首束角 $\theta_{\min} = -30.0^\circ$、固定角间隔 $\Delta\theta = 15.0^\circ$、总束数 $N = 15$（束号 $0 \sim 14$，覆盖 $-30^\circ \sim 180^\circ$）、有效量程 $[0.2,\; 4.0]\text{ m}$。

第 $i$ 束射线角度为 $\theta_i = \theta_{\min} + i \cdot \Delta\theta$：
* 当 $\cos\theta_i > \epsilon$（取 $\epsilon = 10^{-9}$）时，前墙候选距离为 $r_{\text{front}} = \frac{a}{\cos\theta_i}$；
* 当 $\sin\theta_i > \epsilon$ 时，左墙候选距离为 $r_{\text{left}} = \frac{b}{\sin\theta_i}$；
* 射线与墙面平行时跳过该墙；取可用候选中的最小值作为测距值，无交点时记为 `null`。

过滤阶段逐束检查数值是否为有限实数且满足 $r_{\min} \le r \le r_{\max}$（两端点均有效），记录每束剔除原因，并**严格保留原始 `beam_id`，禁止重新编号**。

#### 2. 关键命令与核心源码

**运行命令**：
```bash
cd ~/Week4/丁晗-组3-2025020010-第四周/code
python3 task1_draw_layout.py
python3 task1_generate_scan.py
python3 task1_filter_scan.py
```

**射线求交与过滤核心代码（`task1_generate_scan.py` / `task1_filter_scan.py`）**：
```python
for i in range(NUM_BEAMS):
    angle_deg = ANGLE_MIN_DEG + i * ANGLE_INC_DEG
    rad = math.radians(angle_deg)
    c, s = math.cos(rad), math.sin(rad)

    candidates = []
    if c > EPS:
        candidates.append((A / c, "front_wall"))
    if s > EPS:
        candidates.append((B / s, "left_wall"))

    dist_val = round(min(candidates, key=lambda item: item[0])[0], 6) if candidates else None
    ranges_m.append(dist_val)
```

#### 3. 运行结果与现象说明

* **原始 `scan.json` 过滤结果**：共 **13** 束有效，保留原束号 **`[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]`**；剔除 2 束：
  * `beam_id = 13`（$165.0^\circ$，`raw = 5.795555`）：超出最大量程（$> 4.0\text{ m}$）。
  * `beam_id = 14`（$180.0^\circ$，`raw = null`）：与左墙平行且背对前墙，无交点（缺测）。
* **异常副本 `scan_abnormal.json` 过滤结果**：在原始数据基础上人为注入 `#1 = null`、`#4 = 0.12 m`、`#10 = 4.85 m` 以及最大量程端点 `#11 = 4.0 m`。过滤后共 **10** 束有效，保留原束号 **`[0, 2, 3, 5, 6, 7, 8, 9, 11, 12]`**（未重新编号，且端点 `#11` 有效保留）；共剔除 `#1`（缺测）、`#4`（低于最小量程）、`#10`（超量程）、`#13`（超量程）、`#14`（缺测）5 束。

#### 4. 实验截图

![直角墙面俯视尺寸图](../img/4-1-1-wall-layout.png)

---

### 任务 2：计算并核对雷达点

#### 1. 原理与功能说明

重新读取原始 `scan.json`，过滤掉无效测距后，按原始束号还原角度 $\theta_i$ 并换算为弧度，利用极坐标投影公式计算雷达坐标系下的二维点：
$$x_{\text{laser}} = r_i \cos\theta_i, \quad y_{\text{laser}} = r_i \sin\theta_i$$
将全部有效点写入 **`points_laser.csv`**（表头：`beam_id,angle_deg,range_m,x_laser_m,y_laser_m`），并在**等比例坐标轴**（`aspect="equal"`）下绘制雷达原点、理论墙线与投影点。

#### 2. 关键命令与核心源码

**运行命令**：
```bash
cd ~/Week4/丁晗-组3-2025020010-第四周/code
python3 task2_laser_points.py
```

**极坐标投影核心代码（`task2_laser_points.py`）**：
```python
angle_deg = angle_min + beam_id * angle_inc
rad = math.radians(angle_deg)
x_laser = r * math.cos(rad)
y_laser = r * math.sin(rad)
wall_err = min(abs(x_laser - A), abs(y_laser - B))
```

#### 3. 运行结果与两束手算核对

程序共输出 13 个有效雷达点，全部精准落在前墙（`#0 ~ #4`）与左墙（`#5 ~ #12`）上，最大墙线法向偏差为 $2.0 \times 10^{-7}\text{ m} \le 0.001\text{ m}$。两面墙各选 1 束手算核对如下：

* **前墙抽检 — `beam_id = 4`**：
  * 角度：$\theta_4 = -30^\circ + 4 \times 15^\circ = 30^\circ = \frac{\pi}{6}\text{ rad}$
  * 距离：$r_{\text{front}} = \frac{2.0}{\cos 30^\circ} \approx 2.309401\text{ m}$，$r_{\text{left}} = \frac{1.5}{\sin 30^\circ} = 3.000000\text{ m}$，取较小值 $r_4 = 2.309401\text{ m}$
  * 雷达坐标：$x_4 = 2.309401 \times \cos 30^\circ \approx 2.000000\text{ m}$，$y_4 = 2.309401 \times \sin 30^\circ \approx 1.154701\text{ m}$
  * 偏差核对：$|x_4 - 2.0| < 10^{-6}\text{ m} \le 0.001\text{ m}$，与 `points_laser.csv` 完全一致。
* **左墙抽检 — `beam_id = 6`**：
  * 角度：$\theta_6 = -30^\circ + 6 \times 15^\circ = 60^\circ = \frac{\pi}{3}\text{ rad}$
  * 距离：$r_{\text{front}} = \frac{2.0}{\cos 60^\circ} = 4.000000\text{ m}$，$r_{\text{left}} = \frac{1.5}{\sin 60^\circ} \approx 1.732051\text{ m}$，取较小值 $r_6 = 1.732051\text{ m}$
  * 雷达坐标：$x_6 = 1.732051 \times \cos 60^\circ \approx 0.866026\text{ m}$，$y_6 = 1.732051 \times \sin 60^\circ \approx 1.500000\text{ m}$
  * 偏差核对：$|y_6 - 1.5| < 10^{-6}\text{ m} \le 0.001\text{ m}$，与 `points_laser.csv` 完全一致。

#### 4. 实验截图

![雷达坐标系等比例墙面与投影点图](../img/4-2-1-laser-points.png)

---

### 任务 3：生成车体坐标下的射线与逆变换反算

#### 1. 原理与功能说明

在车体坐标系 `base_link` 下设定雷达安装外参（保存于 `mount_params.json`）：安装平移 $(t_x, t_y) = (0.15,\; 0.05)\text{ m}$，非零安装偏航角 $\psi = 30.0^\circ$。每束射线在车体下的起点即为雷达原点 $(t_x, t_y)$，命中点由雷达点**先旋转再平移**得到：
$$\begin{bmatrix} x_{\text{hit}} \\ y_{\text{hit}} \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} x_{\text{laser}} \\ y_{\text{laser}} \end{bmatrix} + \begin{bmatrix} t_x \\ t_y \end{bmatrix}$$
逆变换反算时顺序相反：**先减去安装平移，再按 $-\psi$ 旋转**，将结果与原始雷达点比较以验证变换正确性。

#### 2. 关键命令与核心源码

**运行命令**：
```bash
cd ~/Week4/丁晗-组3-2025020010-第四周/code
python3 task3_base_rays.py
```

**正变换与逆变换核心代码（`task3_base_rays.py`）**：
```python
def laser_to_base(x_laser: float, y_laser: float, tx: float, ty: float, yaw_deg: float):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return x_laser * c - y_laser * s + tx, x_laser * s + y_laser * c + ty

def base_to_laser(hit_x: float, hit_y: float, tx: float, ty: float, yaw_deg: float):
    dx, dy = hit_x - tx, hit_y - ty
    rad = math.radians(-yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return dx * c - dy * s, dx * s + dy * c
```

#### 3. 运行结果与逆变换反算记录

* **点表一致性检查**：`points_laser.csv` 与 `points_base.csv` 均为 **13 行**，束号列表 `[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]` 完全一致。
* **单束逆变换反算（抽检 `beam_id = 4`）**：
  1. 原始雷达点（`points_laser.csv`）：$(2.000000,\; 1.154701)\text{ m}$
  2. 车体命中点（`points_base.csv`）：$(1.304700,\; 2.050000)\text{ m}$
  3. 先减安装平移 $(0.15,\; 0.05)$：$(\Delta x,\; \Delta y) = (1.154700,\; 2.000000)\text{ m}$
  4. 再按 $-30.0^\circ$ 旋转还原：$(x_{\text{rec}},\; y_{\text{rec}}) = (2.000000,\; 1.154701)\text{ m}$
  5. 误差核对：欧氏误差 $< 10^{-6}\text{ m} \le 0.001\text{ m}$，校验 **PASS**。

#### 4. 实验截图

![车体坐标系下的激光射线与命中点图](../img/4-3-1-base-rays.png)

---

### 参数调整与复测对比

#### 1. 调整理由

在任务 3 初始参数（$\psi = 30.0^\circ$）下，最右侧射线 `beam_id = 0`（雷达系 $-30^\circ$）经 $+30^\circ$ 旋转后在车体系下刚好指向正前方（`hit_y_m = +0.050000 m`），导致车体**右前方区域（$y_{\text{base}} < 0$）无任何有效射线覆盖**，在后续栅格建图中会形成右侧盲区。为此，保持平移 $(0.15,\; 0.05)\text{ m}$ 不变，将安装偏航角调整为 **$\psi = 10.0^\circ$**，运行 `python3 task3_adjust_retest.py` 进行复测对比。

#### 2. 复测前后结果对比

| 评估指标 | 调整前（$\psi = 30.0^\circ$） | 调整后（$\psi = 10.0^\circ$） |
| :--- | :--- | :--- |
| 有效射线行数 | 13 | 13 |
| 右前方（$y_{\text{base}} < 0$）覆盖束数 | 0（`[]`） | **2（`[0, 1]`）** |
| `beam #0` 车体命中点（m） | `(2.459401, +0.050000)` | `(2.320127, -0.739862)` |
| `beam #1` 车体命中点（m） | `(2.368858, +0.585898)` | `(2.083747, -0.171076)` |
| `beam #4` 逆变换欧氏误差 | $< 10^{-6}\text{ m}$（PASS） | $< 10^{-6}\text{ m}$（PASS） |

![偏航角调整前后车体射线覆盖对比图](../img/4-3-2-yaw-adjust-compare.png)

## 四、实验遇到的问题与解决方案

1. **Matplotlib 绘图未设置等比例导致直角墙面视觉变形**
   * **原因**：Matplotlib 默认根据画布宽高比自动拉伸 $x$、$y$ 轴刻度，导致两面垂直墙在图上看起来不成直角，无法直观核对墙距。
   * **解决方法**：在所有二维平面绘图脚本中显式调用 `ax.set_aspect("equal", adjustable="box")`，确保网格为严格正方形。
2. **过滤异常测距时若使用新列表下标会导致束号错位**
   * **原因**：剔除无效测距后，如果直接按剩余列表的长度重新从 `0` 编号，会破坏“第 $i$ 束角度 $= \theta_{\min} + i \cdot \Delta\theta$”的映射关系。
   * **解决方法**：使用 `enumerate(ranges)` 遍历原始数组，将原始 `beam_id` 显式保存至记录和 CSV 表中，后续计算均按原束号还原角度。
3. **射线与墙面平行时直接求交引发除零或数值溢出**
   * **原因**：当 $\theta = 180^\circ$ 时，$\sin 180^\circ$ 在浮点运算中并非严格为 `0`（约为 $1.22 \times 10^{-16}$），直接计算 $b / \sin\theta$ 会得到极大伪距离。
   * **解决方法**：引入阈值 `EPS = 1e-9`，仅在 $\cos\theta > \epsilon$ 或 $\sin\theta > \epsilon$ 时计算对应墙面的候选距离，平行情况直接跳过。
4. **逆变换反算时若颠倒平移与旋转顺序会导致坐标还原失败**
   * **原因**：正变换公式为 $p_{\text{base}} = R(\psi) p_{\text{laser}} + t$，矩阵乘法与向量加法不满足交换律，直接先旋转再减平移会引入旋转后的平移偏差。
   * **解决方法**：严格按逆变换公式 $p_{\text{laser}} = R(-\psi)(p_{\text{base}} - t)$ 编写 `base_to_laser()`，先减去安装平移再按负偏航角旋转，反算误差降至 $10^{-6}\text{ m}$ 量级。

## 五、实验总结与心得

通过本周的三个递进式任务，我完整走通了二维激光雷达从“测距建模 → 异常过滤 → 极坐标投影 → 车体坐标变换”的数据处理链路：

* **数据严谨性**：理解了激光扫描中保留原始束号、区分角度制与弧度制、以及严格处理量程端点与平行射线边界条件的重要性。
* **几何与坐标变换直觉**：通过等比例绘图、两束手算核对与单束逆变换反算，把课堂上的二维旋转平移矩阵真正落到了可验证的数值精度（$\le 0.001\text{ m}$）上。
* **工程调参意识**：通过偏航角从 $30^\circ$ 到 $10^\circ$ 的调整与复测，直观看到了传感器安装外参对视野盲区的直接影响。

本周导出的 `points_base.csv` 已经为每条有效激光提供了车体坐标系下的精确起点与命中点，下周将直接基于这份射线表开展二维占据栅格地图的更新实验。
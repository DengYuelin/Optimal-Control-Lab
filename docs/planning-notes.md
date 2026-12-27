# RCA2 全圈地图与参考生成

[地图提取](../+lab/+racing/lap_map.m) · [符号约定](notation.md) · [MATLAB 规划器](../+lab/+racing/lap_plan.m) · [C++ 规划器](../racing/lesson29/lap_plan.hpp) · [数值核对](../racing/lesson29/check.cpp)

> 本手册对应 [2.13](lesson-2.13.md)。文件夹沿用原实验 2.9 的编号，见[新旧编号对照](experiment-index.md)。

## 只给地图，怎样确定这一圈走哪条路？

[占据图](../data/RCA2/RCA2.png)每个像素代表 5 cm，世界坐标原点偏移为 $(-24.252060,-8.117816)$ m。使用 RCA2 地图配置的首个起点及朝向选择连通区域、行驶方向和起终点截面。从这个步骤开始不再读取 2.1 的中线、预制赛线或速度文件，里程数字也就不能和 2.1 逐点对齐。

```matlab
g = lab.racing.lap_map();                 % 需要 Image Processing Toolbox
[p,xy] = lab.racing.lap_plan(g,.75);
wet = lab.racing.lap_plan(g,.50);
disp(max(abs(p(:,1)-wet(:,1))))            % 固定走线时应为 0
```

占据图中的死胡同会产生多余分支。将可通行区域细化成骨架，用无向图描述相邻像素。如果两个像素已有横竖相连的两步路径，就不加对角捷径。反复去除度数小于 2 的顶点，直到只剩一条环。这个假设适用于 RCA2，多环赛道需要额外的路线选择信息。

把闭环平滑后按约 0.10 m 等弧长采样。对每个采样点沿法线正、负方向穿越栅格，直到分别遇到第一块障碍。`g` 每行是 $[x,y,w_L,w_R]$，其中宽度从几何基线量起。首点只出现一次，最后一行与第一行相邻。R2026a 上得到 979 点，基线长约 97.85 m。局部法线可能穿过弯口，所以不能把沿单条射线量得的全部空地都当作可用道路。

## 给定边界，怎样轻量地减小急弯？

设几何基线为 $\mathbf{c}_i$，将 $\mathbf{c}_{i+1}-\mathbf{c}_{i-1}$ 归一化后左转 90° 得到 $\mathbf{n}_i$。待求的赛线为 $\mathbf{c}_i+d_i \mathbf{n}_i$，正偏移表示向左。偏移量 $d_i$ 对应 2.13 的 $e_{y,\mathrm{ref}}(s_i)$。限幅同时保留 0.35 m 的侧向余量，并把偏移幅值限制到 0.40 m，以降低开口和大偏移对局部近似的影响。两项都是教学设计值，不能替代车身碰撞检查。

沿基线弧长的小偏移使曲率近似变成 $\kappa+d''+\kappa^2 d$。令 $\Delta s_{\mathrm{grid}}$ 为平均点距，$b_i=\mathbf{n}_i^\top(\mathbf{c}_{i+1}+\mathbf{c}_{i-1}-2\mathbf{c}_i)\approx (\Delta s_{\mathrm{grid}})^2\kappa_i$。将循环差分算子写成

$$
(A\mathbf{d})_i=d_{i+1}+d_{i-1}+\left[(b_i/\Delta s_{\mathrm{grid}})^2-2\right]d_i .
$$

用 800 步加速投影梯度法近似求解 $\min_{\mathbf{d}} \frac12\|\mathbf{b}+A\mathbf{d}\|^2+\frac{0.0002}{2}\|\mathbf{d}\|^2$。偏移惩罚和固定迭代次数按 0.10 m 网格选取。最后从新走线的相邻弦段重新计算实际离散曲率。RCA2 上最大曲率绝对值从约 1.50 降到 1.14 $\mathrm{m}^{-1}$，新走线长约 99.55 m。平滑和绕远可以同时发生。该规划器没有求解全圈最短时间问题。

## 沿选好的线加速和刹车

`p` 的三列分别是左移量、目标车速和新线的曲率。设附着系数为 $\mu$，横向利用系数 $\eta$ 默认 0.76，速度上限默认 3.4 m/s。下文 $\kappa$ 是新走线的曲率，$v_x$ 是规划车速。由 $v_x^2|\kappa|\leq\eta\mu g$ 先得到局部限速。再用沿新线的距离 $\Delta s_i$ 做两个方向的扫描。

- 正向限制下一点可达到的速度，$v_{x,i+1}^2\le v_{x,i}^2+2a_{\mathrm{drive}}\Delta s_i$。
- 反向限制进入下一弯前的速度，$v_{x,i}^2\le v_{x,i+1}^2+2a_{\mathrm{brake}}\Delta s_i$。

驱动上限取 $2.5$ m/s² 与 $0.52\eta\mu g$ 中较小者，制动上限取 $3.5$ m/s² 与 $0.65\eta\mu g$ 中较小者。两者都不超过预留的纵向附着 $\mu g\sqrt{1-\eta^2}$。首尾相连，正反向各扫两遍，让终点前的限速也能影响起点后的计划。这里是稳态循环速度曲线，静止起步的瞬态由控制器处理。

## 数值核对

在仓库根目录用 MATLAB 导出无表头的数值文件。

```matlab
folder = fullfile('results','lesson-2.9');
if ~isfolder(folder), mkdir(folder); end
writematrix(g,fullfile(folder,'map.csv'))
writematrix(p,fullfile(folder,'normal.csv'))
writematrix(wet,fullfile(folder,'wet.csv'))
runtests('tests/TestLapPlan.m')
```

在仓库根目录用 WSL 运行。检查程序在 C++ 中从几何表重算全部偏移、速度和曲率，逐元素检查最大绝对差是否低于 $10^{-8}$。

```bash
cd results/lesson-2.9
g++ -std=c++17 -O2 ../../racing/lesson29/check.cpp -o check29
./check29 map.csv normal.csv .75
./check29 map.csv wet.csv .50
```

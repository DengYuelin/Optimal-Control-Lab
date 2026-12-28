# 3.14　地图修正后，车为什么突然打方向？

[课程目录](curriculum.md#s3-14) · [符号约定](notation.md) · [上一节　这里是起点，还是另一个相似的弯？](lesson-3.13.md) · [MATLAB 入口](../chapter3_14.m) · [首圈采集](racing-run.md#explore) · [下一节　地图闭合就能提速吗？](lesson-3.15.md)

**47.00 s，车还在沿着接近直线的方向开，定位模块却把后轴向右修正了三十多厘米。方向盘应该往左打吗？** 先问控制器手里的那段参考轨迹有没有跟着更新。

```matlab
[r,fig] = chapter3_14();
disp(r.evidence(end,:))
disp([r.before;r.after])
disp(r.change)
disp(r.local)
disp(r.summary)
disp(r.referenceError)
```

![同一辆车在连续坐标系和修正后地图中的参考、反馈横向误差、转向目标和实际运动对照](lesson-3.14-results.png)

[3.11](lesson-3.11.md) 的 C++ 驾驶器只看局部扫描，根本收不到全局位置的跳变。`r.local` 给出用当拍观测重算的动作，转向目标约为零。为了检查以后换回轨迹跟踪器时可能出现的问题，我们在这拍暂停记录，接上 [2.5 的反馈控制器](lesson-2.5.md)，做三次 0.60 s 的 MATLAB 运动学推演。图中后续的转向和偏离都来自这三次推演。

## 1　先把同一个后轴位置写两遍

[3.12](lesson-3.12.md) 的局部匹配结果给出连续坐标系 $O$ 中的位姿。这里用匹配过的轨迹，原始轮速与陀螺积分另存于 `a.odom`。[3.13](lesson-3.13.md) 用回环约束调整历史关键帧，得到地图坐标系 $M$ 中的估计。第 1,176 帧，同一时刻的后轴位置与航向如下。

| 这拍的估计 | $x_R$ (m) | $y_R$ (m) | $\psi$ (rad) |
|---|---:|---:|---:|
| 连续系 `r.before` | 0.1158 | 0.0952 | 6.3171 |
| 地图系 `r.after` | 0.0176 | −0.2260 | 6.2687 |
| 两行之差 `r.change` | −0.0982 | −0.3212 | −0.0484 |

这里保留了累计一圈的航向。两个估计对应同一物理时刻，不能把位置差除以 40 ms 当成车速。现在用这一对后轴位姿作为锚点，记为 $(\mathbf{p}_O,\psi_O)$ 和 $(\mathbf{p}_M,\psi_M)$。对正在执行的短参考上的任一点 $(\mathbf{p},\psi)$，先减去旧锚点，再旋转并加上新锚点。

$$
\Delta\psi=\psi_M-\psi_O,\qquad
\mathbf{p}'=\mathbf{p}_M+R(\Delta\psi)(\mathbf{p}-\mathbf{p}_O),\qquad
\psi'=\psi+\Delta\psi.
$$

$R$ 是平面逆时针旋转矩阵。直接把表中两行之差加给每个点，会漏掉绕锚点的旋转。这个[刚体变换](../+lab/+racing/frame_change.m)只用于交接时保留的短轨迹。历史地图仍按 3.13 优化后的每个关键帧重新写入，各处修正量可以不同。

## 2　让反馈看到同一个误差

没有整圈赛线，拿哪条线做对照？在 46.96 s 冻结上一拍的局部位姿、轮速折算的 2.3635 m/s 和转向目标。用 [2.1 的自行车模型](../+lab/+racing/bicycle.m)按恒定目标转角生成一小段圆弧。向前走 40 ms 才是本拍参考，之后再留 0.60 s。当前轮角则从起步开始，用 [2.3 的舵机模型](lesson-2.3.md)和已经发出的指令逐步推到交接时刻。

将控制器收到的后轴位置 $\hat{\mathbf p}_R$ 减去**同一时刻**的参考位置，再投影到参考左法向。航向差折回 $[-\pi,\pi)$。沿用 [2.5](lesson-2.5.md) 的三状态反馈，记 $\hat{\mathbf z}$ 为控制器拿到的误差向量。本次参考轮角恒定，预补偿项 $\delta_{\mathrm{ff}}=\delta_{\mathrm{ref}}$。

$$
\mathbf{n}_{\mathrm{ref}}=[-\sin\psi_{\mathrm{ref}},\ \cos\psi_{\mathrm{ref}}]^\top,\qquad
\hat e_y=\mathbf{n}_{\mathrm{ref}}^\top(\hat{\mathbf p}_R-\mathbf{p}_{\mathrm{ref}}),\qquad
\hat e_\psi=\operatorname{wrap}(\hat\psi-\psi_{\mathrm{ref}}).
$$

$$
\hat{\mathbf z}=[\hat e_y,\hat e_\psi,\hat\delta-\delta_{\mathrm{ref}}]^\top,\qquad
\delta_{\mathrm{cmd}}=\operatorname{clip}(\delta_{\mathrm{ff}}-K\hat{\mathbf z},-0.466,0.434).
$$

按冻结的速度与曲率[线性化](../+lab/+racing/path_linearization.m)，令 $Q=\operatorname{diag}(1/0.05^2,1/0.15^2,1/0.25^2)$、$R_u=1/0.30^2$。这里用 $R_u$ 表示输入权重，和上面的旋转矩阵 $R(\Delta\psi)$ 分开。离散 LQR 得到 $K\approx[3.4632,2.1400,0.8312]$。三组共用 [`track_step`](../+lab/+racing/track_step.m)、相同初值和轮角，10 ms 推进一次，每 40 ms 更新一次目标。

同时变换车和参考，位置差变成 $R(\Delta\psi)(\hat{\mathbf p}_R-\mathbf{p}_{\mathrm{ref}})$，左法向也乘了同一个矩阵。因为 $R^\top R=I$，内积不变。两个航向都增加 $\Delta\psi$，航向差也不变。轮角相对车身定义，换地图坐标系无需调整。于是三个反馈量都保持不变。

## 3　把坐标跳变和车辆运动分开读

| 送给控制器的车与参考 | 首拍 $\hat e_y$ (cm) | 首拍 $\hat e_\psi$ (°) | 首拍目标 (rad) | 0.60 s 内横向偏离峰值 (cm) |
|---|---:|---:|---:|---:|
| 都留在连续系 `continuous` | +0.225 | −0.025 | −0.00685 | 0.225 |
| 只更新车辆 `poseOnly` | −31.537 | −2.800 | +0.43400 | 40.129 |
| 一起切到地图系 `synchronized` | +0.225 | −0.025 | −0.00685 | 0.225 |

图 B 是控制器读到的偏差。图 D 将三辆推演车统一放回连续系，逐时刻对照**原来那段参考**。第二组一开始实际也只偏了 2.25 mm，控制器却以为车在参考右侧约 32 cm，连续四拍请求最大左转，随后才真的开偏。图 C 将转向目标换算成度，另外两组几乎完全重合，`r.referenceError` 给出 15 拍转向目标的最大绝对差，约为 $6\times10^{-17}$ rad。

```matlab
h = r.trial;
q = lab.racing.frame_change(h.reference,r.before,r.after);
disp(max(abs(q-h.mapReference),[],'all'))
disp(h.K)
disp(h.cmd(1:4,:))
```

**自己试一下。** 只给参考位置加上表中平移差，再比较远端位置。离锚点越远，漏掉旋转造成的差异越明显。

```matlab
shiftOnly = h.reference(:,1:2) + r.change(1:2);
disp(vecnorm(shiftOnly([1 end],:) - q([1 end],1:2),2,2))
```

## 4　回环还没确认时，交接给谁？

```matlab
early = chapter3_14(false,'',46.96);
disp([early.mode r.mode])
disp([early.verified r.verified])
disp(early.local)
```

这里会先截断原始观测，再重跑前端和回环检测。46.96 s 仍是 `explore`，保留局部估计和 3.11 的限速驾驶。47.00 s 已连续得到 14 帧一致匹配，估计后轴也已通过起点截面，状态变为 `mapAligned`。这个标志只说明可以对齐坐标系。是否有一条首尾相接、宽度足够的路，还需要[3.15](lesson-3.15.md)检查。

# 轨迹跟踪（Trajectory tracking）与路径跟随（Path following）
对于轨迹跟踪来说，输入给机器人的可以是表格，第一列为时间T，第二列之后为位置q和速度dq；对于路径跟随来说，输入给机器人的需要是已经走到的路径长度s，笛卡尔位置x，y，z

也就是轨迹跟踪规定了“第几秒应该到哪里”，路径跟随规定“沿着哪一条路径走”，并且允许控制器调整沿轨迹前进的速度。

对于轨迹跟踪来说，时间本身就是任务要求，对于MPC来说，每一次的循环只需要优化两个关节的力矩。

对于路径跟随来说，路径跟随希望机器人在遇到障碍或者接近奇异位形时，能够把参考点放慢，同时尽量沿着原来的曲线（路径）运动。因此MPC的优化就可以同时优化两个关节的力矩与路径的加速度a。

对于有避障等要求的控制器来说，路径跟随的比较多，参考文章：

[1] Oelerich T, Beck F, Hartl-Nesic C, et al. BoundMPC: Cartesian path following with error bounds based on model predictive control in the joint space[J]. The International Journal of Robotics Research, 2025, 44(8): 1287-1316.

[2] Van Duijkeren N, Verschueren R, Pipeleers G, et al. Path-following NMPC for serial-link robot manipulators using a path-parametric system reformulation[C]//2016 European Control Conference (ECC). IEEE, 2016: 477-482.

[3] Faulwasser T, Weber T, Zometa P, et al. Implementation of nonlinear model predictive path-following control for an industrial robot[J]. IEEE Transactions on Control Systems Technology, 2016, 25(4): 1505-1511.

[4] Peng Q, Xu W, Li W, et al. Active Compensation Using Physics-Informed MPC for Real-Time Path Accuracy Improvement in Robotic Milling[J]. IEEE/ASME Transactions on Mechatronics, 2026.

[5] Yoon J, Baek W J, Park J. Reactive Model Predictive Contouring Control for Robot Manipulators[C]//2025 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS). IEEE, 2025: 365-372.

在上面的文章中，路径跟随的算法并不相同，下面主要使用文章[5]进行主要的分析与代码重现，对比基于MPC的路径跟随与轨迹跟踪有什么不一样

同时，给出AI给的答案，对比二者的不同：

| | 轨迹跟踪 | 路径跟随 |
|---|---|---|
| 给机器人的任务 | 第 0 秒在 A，第 2 秒到 B，第 4 秒到 C | 从 A 沿着线经过 B，再到 C |
| 第 2 秒时，机器人还在 A 和 B 之间 | 此时的目标已经是 B，机器人落后于时间表 | 控制器可以把沿线进度安排得慢一些，晚一点到 B |
| 你的 MPC 每轮优化什么 | 两个关节的力矩 \(\tau_1,\tau_2\) | 两个关节的力矩，再加上调节沿线快慢的 \(a_s\) |

## 基本原理

基本原理可以看论文的图2和章节Ⅲ.A

![alt text](/fig/Path_following.png)

图中轮廓误差为 $e_c$ ，表示机器人末端位置 $p_{ee}$ 到参考路径上最近点 $p_r(s_{proj})$ 的直线距离，直接求解这个参数非常困难，因此引入了近似值 $\hat{s}$ 。图中的 $e_l$ 表示滞后误差

使用轨迹跟踪需要在状态 $s$ 里面加入位置与速度，因此在求解 $\dot{s}$ 的时候，就需要加入递推公式。即系统的状态为： $s = [q;dq;s;v_s]$ ，其中 $v_s$ 为虚拟的控制输入。
 
下面是递推公式

$$
\begin{aligned}
\hat{s}_{k+1} &= \hat{s}_k + v_{s,k}\Delta t + \frac12 \dot{v}_{s,k}\Delta t^2 \\
v_{s,k+1} &= v_{s,k} + \dot{v}_{s,k}\Delta t
\end{aligned}
$$

之后，文章中也定义了误差公式：

$$
e = p_r(\hat{s}) - p_{ee},\quad
\hat{e}_l = \big(t(\hat{s})^\top e\big)\, t(\hat{s}),\quad
\hat{e}_c = e - \hat{e}_l
$$

**首先结合代价函数看误差公式：**

可以通过代价函数最小化 $e_l$ 与 $e_c$ ,在公式18里面就是这样做的，这样做的意义在于：可以调整误差的权重，例如更看重机器人末端是否偏离轨迹，可以增大 $e_c$ 的权重；更看重机器人末端是不是能跟上轨迹上的期望点，可以增大 $e_l$ 的权重。

下面给出论文的公式18：

$$
L_{\mathrm{cont}}(x)= w_c \| e_c(x) \|_2^2+ w_l \| e_l(x) \|_2^2 + w_{v_s} \big(v_{\mathrm{desired}} - v_s\big)^2
$$

**根据一段轨迹来说明各个量应该如何计算：**

假设使用MATLAB的 `drawfreehand` 随意画了一个平面XY的笛卡尔轨迹，对于轨迹跟随，需要算出s，s可以看作是路径的进度，即路径走了长度的一半是百分之五十，$s = 0.5$ 。这里直接使用路径的长度来代表路径的进度，也就是k个轨迹点的累计弧长为 $s_k$ . 即：

$$
s_1=0,\qquad
s_k=\sum_{i=2}^{k}
\left\|
\begin{bmatrix}
x_i-x_{i-1}\\
y_i-y_{i-1}
\end{bmatrix}
\right\|_2
=\sum_{i=2}^{k}\sqrt{(x_i-x_{i-1})^2+(y_i-y_{i-1})^2}
$$

这样最终生成的一段轨迹的输入文件就是：第一列为s，s的第一行为0，最后一行为轨迹的长度；第二列为笛卡尔坐标系的x，第三列为笛卡尔坐标系的y


$t(\hat{s})$ 就是把每一小段的位移向量除以这一段的长度，得到沿轨迹前进的单位方向，也就是单位切向量，可以看到下面的公式：

从第 $k-1$ 个点 $(x_{k-1},y_{k-1})$ 到第 $k$ 个点 $(x_k,y_k)$，单位切向量是W

$$
\hat{\mathbf t}_{k-1}=\frac{[\,x_k-x_{k-1},\ y_k-y_{k-1}\,]}
{\sqrt{(x_k-x_{k-1})^2+(y_k-y_{k-1})^2}}
$$

## 轨迹跟随MPC代码
轨迹跟随的MPC主要包括轨迹的生成；轨迹的FK；代价函数的修改；控制循环的修改
### 轨迹生成

轨迹生成可以参考代码 `Path_Following\generate_traj.m`，该代码的主要流程就是使用 `drawfreehand` 函数手绘机器人轨迹，然后根据上面的公式计算累计弧长；最后使用**三次样条**进行插值，插值到2000个轨迹点，如果原始轨迹大于2000，则使用原始轨迹点的数量

生成的轨迹和数据如下：

![alt text](fig/Traj_out.png)

在轨迹生成之后，就可以计算公式里面的 $t(\hat{s})$ 了，该代码可以查看 `Path_Following\get_e_el_ec.m`

### 轨迹FK计算

如果使用笛卡尔输入，就需要将关节位置通过FK转换为笛卡尔末端坐标，这里FK比较简单，计算末端x和y的坐标就可以，主要代码为：

```MATLAB
px = L_1 * cos(q_1) + L_2 * cos(q_12);
py = L_1 * sin(q_1) + L_2 * sin(q_12);
```

### 代价函数计算
轨迹FK的计算主要用于代价函数，代价函数需要在一个预测区间内计算轨迹点的代价相加，代码的代价函数遵循论文公式设计

当然首先需要计算所有预测轨迹的FK，将关节位置转换为笛卡尔末端位置，主要代码为：

```MATLAB
for k = 1:N
    % 第 k 个预测时刻的路径弧长和速度
    s_hat = X(5,k);
    v_s = X(6,k);

    % fmincon 试算时可能暂时越界，查表坐标限制在表内
    s_query = min(max(s_hat, 0), s_path(end));

    % 直接取弧长最接近 s_hat 的轨迹点
    [~, idx] = min(abs(s_path - s_hat));
    p_ref = Traj(idx,:).';
    tangent = tangent_path(min(idx,end),:).';  % 终点沿用最后一段的方向

    % 3. 论文公式（2）
    e  = p_ref - P_ee(:,k);
    el = (tangent.' * e) * tangent;
    ec = e - el;

    % 4. 给参考点一个前进速度，接近终点时逐渐降到 0
    % 路径总长度减去当前弧长，剩余距离越小，参考速度越小，最大是0.05 m/s
    remaining = s_path(end) - s_query;
    v_ref = min(0.05, 2*remaining);

    J = J + 1000*(ec.'*ec) ...
            + 100*(el.'*el) ...
            + 10*(v_s - v_ref)^2;
end
```

其中，中间一段代码：

```MATLAB
% 直接取弧长最接近 s_hat 的轨迹点
[~, idx] = min(abs(s_path - s_hat));
p_ref = Traj(idx,:).';
tangent = tangent_path(min(idx,end),:).';  % 终点沿用最后一段的方向
```
主要意思是，计算的未来点位 $\hat{s}$ 可能不正好落在输入表格的点位上，因此就需要近似的去在Traj表格里面去取这个点，具体可以看表格（注意看两行一样的目标坐标）：

| 未来第 `k` 步 | 预测进度 `s_hat` | 选中 `Traj` 第几行 | 从该行读出的目标坐标 `p_ref` |
|---:|---:|---:|---|
| 1 | 0.1001 | 401 | (0.30000, 0.40000) |
| 2 | 0.1002 | 402 | (0.30025, 0.40000) |
| 3 | 0.1003 | 402 | (0.30025, 0.40000) |
| **4** | **0.1004** | **403** | **(0.30050, 0.40000)** |
| **5** | **0.1005** | **403** | **(0.30050, 0.40000)** |
| **6** | **0.1006** | **403** | **(0.30050, 0.40000)** |
| 7 | 0.1007 | 404 | (0.30075, 0.40000) |
| 8 | 0.1008 | 404 | (0.30075, 0.40000) |
| 9 | 0.1009 | 405 | (0.30100, 0.40000) |
| 10 | 0.1010 | 405 | (0.30100, 0.40000) |

### 主循环的修改
主要的控制循环代码为：

```MATLAB
% 1. 从当前机械臂状态和当前路径进度开始预测
predict = @(w) predict_states(w, x0, s_current, vs_current, dT);

objective = @(w) cost_fun( ...
    w, predict(w), s_path, Traj, tangent_path);

constraint = @(w) nonlcon( ...
    predict(w), s_path(end), vs_max);

% 2. 求解未来 N 步的两个关节力矩和路径加速度
[w_star, ~, exitflag] = fmincon( ...
    objective, w0, [], [], [], [], lb, ub, constraint, options);

tau1 = w_star(1:N);
tau2 = w_star(N+1:2*N);
a_s  = w_star(2*N+1:3*N);

% 下一轮从本轮的第 2 步开始猜,MPC最优化热启动，末尾保持力矩、路径加速度取 0
w0 = [tau1(2:end); tau1(end); tau2(2:end); tau2(end); a_s(2:end); 0];

% 3. 机械臂执行第一组关节力矩
u = [tau1(1); tau2(1)];
```

主要是未来的状态预测加入了 $s$ 和 $v_s$ 

### 代码效果
最终效果如下图：
![alt text](fig/代码效果_edited.gif)
轨迹跟随效果如下：
![alt text](fig/跟随效果.png)

## 轨迹跟踪MPC代码
轨迹跟踪代码MPC参考：https://github.com/yzjjx/2_Link_Trajectory_optimization-MPC

详细代码文件为：`Trajectory_Tracking\main.m`

改变就是加入了轨迹的生成，先求解IK生成q和dq，然后将其输入到控制器里面

修改代码：

让二连杆首先移动到初始位置

```MATLAB
x0 = [Q(1,1);0;Q(1,2);0];
```

改变循环输入：

```MATLAB
for iter = 1:num_steps
    q_ref = Q(iter,:);% 每一轮循环取iter行，所有列
    t_ref(iter) = t_current;
    q_ref_history(iter,:) = q_ref;
    x_target = [q_ref(1); 0; q_ref(2); 0];
```

最终效果如下图：
![alt text](fig/轨迹跟踪效果_edited.gif)

轨迹跟踪效果如下：
![alt text](fig/轨迹跟踪-期望值与实际值.png)

## 对比
因为控制器设计的输入不同，轨迹跟踪（Trajectory tracking）与路径跟随（Path following）应该是没有可比性的，不能因为目前的结果就能断定轨迹跟随的效果一定比轨迹跟随好
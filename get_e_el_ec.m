%% 运行该程序前，首先运行 generate_traj.m
% 生成轨迹文件Traj
keep = [true; any(diff(Traj,1,1) ~= 0, 2)];
Traj = Traj(keep,:);

if size(Traj,1) < 2
    error('请至少画出两个不同的路径点');
end
delta_traj = diff(Traj,1,1);
ds = hypot(delta_traj(:,1), delta_traj(:,2));
% 起点为0，将每一段长度累加，这样算起来样条曲线的总长为cumsum(ds)
s = [0; cumsum(ds)]; 

% 第 1 列是切向量的 x 分量，第 2 列是 y 分量
t_s_hat = [delta_traj(:,1) ./ ds, delta_traj(:,2) ./ ds];

% 生成需要的输入数据
input_data = [s,Traj];

s_path = s;
tangent_path = t_s_hat;


% % 下一步：关节位置转换为关节角，求IK（逆运动学）
% Q = IK_2link(Traj,1);
% 
% % 生成需要的输入数据
% input_data = [s,Q];
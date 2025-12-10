% %% DP_Solve_Mirai_Simple.m
% clear; clc;
% load('DP_Config_Simple.mat');   % DP, Cycle, Veh, ...
% 
% N  = Cycle.N;
% dt = Cycle.dt;
% 
% Cost_Map   = Inf(DP.N_soc, N);
% Policy_Map = zeros(DP.N_soc, N);
% 
% % Terminal cost
% for i = 1:DP.N_soc
%     soc_i = DP.SOC_grid(i);
%     Cost_Map(i,N) = DP.w_soc_final * (soc_i - DP.SOC_target)^2;
% end
% 
% fprintf('--- DP backward trên %s ---\n', cycle_name);
% 
% for k = N-1:-1:1
%     v_k     = Cycle.v(k);
%     a_k     = Cycle.a(k);
%     grade_k = Cycle.grade(k);
%     dt_k    = dt(k);
% 
%     SOC_mat = repmat(DP.SOC_grid', 1, DP.N_pfc);
%     Pfc_mat = repmat(DP.P_fc_grid, DP.N_soc, 1);
% 
%     [SOC_next, Fuel, ~, P_batt, Is_Viol] = New_Func_plant_model_DP( ...
%         SOC_mat, Pfc_mat, v_k, a_k, grade_k, Veh, dt_k);
% 
%     % Stage cost
%     Fuel_step = Fuel * dt_k;
%     Batt_cost = DP.w_batt_power * abs(P_batt);
%     Cost_inst = Fuel_step + Batt_cost;
% 
%     % Chặn SOC ra ngoài range
%     idx_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
%     Is_Viol = Is_Viol | idx_out;
% 
%     % Nếu vi phạm -> cost rất lớn (nhưng không Inf để tránh hàng toàn Inf)
%     penalty = 1e6;
%     Cost_inst(Is_Viol) = penalty;
% 
%     % Cost tương lai
%     Cost_fut = interp1(DP.SOC_grid, Cost_Map(:,k+1), SOC_next, 'linear','extrap');
% 
%     % Tổng
%     Cost_tot = Cost_inst + Cost_fut;
% 
%     % Min theo từng SOC_i
%     [min_cost, best_idx] = min(Cost_tot, [], 2);
%     Cost_Map(:,k)   = min_cost;
%     Policy_Map(:,k) = best_idx;
% 
%     if mod(k,100)==0
%         fprintf('  k=%d/%d\n',k,N-1);
%     end
% end
% 
% fprintf('--- Backward xong ---\n');
% 
% %% FORWARD CHECK
% 
% SOC_traj    = zeros(N,1);
% P_fc_traj   = zeros(N,1);
% P_batt_traj = zeros(N,1);
% Fuel_traj   = zeros(N,1);
% 
% SOC_traj(1) = DP.SOC_target;
% 
% for k = 1:N-1
%     v_k     = Cycle.v(k);
%     a_k     = Cycle.a(k);
%     grade_k = Cycle.grade(k);
%     dt_k    = dt(k);
% 
%     % chọn node SOC gần nhất
%     [~, idx_soc] = min(abs(DP.SOC_grid - SOC_traj(k)));
%     idx_pfc = Policy_Map(idx_soc, k);
%     P_fc_cmd = DP.P_fc_grid(idx_pfc);
% 
%     [soc_next, fuel, ~, P_batt, ~] = New_Func_plant_model_DP( ...
%         SOC_traj(k), P_fc_cmd, v_k, a_k, grade_k, Veh, dt_k);
% 
%     SOC_traj(k+1)  = soc_next;
%     P_fc_traj(k)   = P_fc_cmd;
%     P_batt_traj(k) = P_batt;
%     Fuel_traj(k)   = fuel * dt_k;
% end
% 
% Total_Fuel_g   = sum(Fuel_traj);
% Distance_km    = sum(Cycle.v .* dt)/1000;
% Fuel_kg_100km  = (Total_Fuel_g/1000) / (Distance_km/100);
% 
% fprintf('\n=== KẾT QUẢ DP – %s ===\n', cycle_name);
% fprintf('SOC đầu  : %.2f %%\n', SOC_traj(1)*100);
% fprintf('SOC cuối : %.2f %%\n', SOC_traj(end)*100);
% fprintf('H2 total : %.1f g (%.3f kg/100km)\n', Total_Fuel_g, Fuel_kg_100km);
% 
% save(['DP_Result_Simple_' cycle_name '.mat'], ...
%      'SOC_traj','P_fc_traj','P_batt_traj','Fuel_traj', ...
%      'DP','Cycle','Veh','Total_Fuel_g','Fuel_kg_100km');
% 
% % Plot
% t = Cycle.time;
% figure('Name',['DP Simple - ' cycle_name],'Color','w','Position',[100 100 1000 600]);
% 
% subplot(3,1,1);
% plot(t, Cycle.v*3.6,'k','LineWidth',1.5); grid on;
% ylabel('v [km/h]'); title(cycle_name);
% 
% subplot(3,1,2);
% plot(t, P_fc_traj/1000,'r', t, P_batt_traj/1000,'b'); grid on;
% ylabel('Power [kW]'); legend('P_{fc}','P_{batt}');
% 
% subplot(3,1,3);
% plot(t, SOC_traj*100,'m','LineWidth',1.5); grid on;
% yline(DP.SOC_target*100,'--k','Target');
% ylabel('SOC [%]'); xlabel('t [s]');


%% DP_Solve_Mirai_Simple_v2.m
% Chạy DP trên 1 chu trình với plant Func_plant_model_DP (đơn giản).
% Dùng để kiểm tra Backward + Forward đã ổn.

clear; clc;

%% 1. Load cấu hình
load('Map_FC.mat');      % FC_Map_DP
load('Map_Batt.mat');    % Batt_Map_DP
load('Veh.mat');         % Veh_DP

Veh = Veh_DP;

% --- Chọn chu trình ---
load("DC_UDDS.mat");
load("DC_HWFET.mat");
load("DC_US06.mat");

cycle_name = 'US06';     % đổi: 'HWFET' hoặc 'US06' để test

switch cycle_name
    case 'UDDS',  raw = DC_UDDS;
    case 'HWFET', raw = DC_HWFET;
    case 'US06',  raw = DC_US06;
    otherwise, error('cycle_name không hợp lệ');
end

%% 2. Xử lý chu trình
Cycle.time  = raw(:,1);
Cycle.v     = raw(:,2);
Cycle.grade = raw(:,3);

Cycle.dt = [diff(Cycle.time); Cycle.time(end) - Cycle.time(end-1)];
Cycle.dt(Cycle.dt <= 0) = 1;

a_raw      = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
Cycle.a    = smoothdata(a_raw, 'movmean', 5);
Cycle.N    = length(Cycle.time);

fprintf('Chu trình %s: T=%.0fs, S=%.2f km\n', ...
    cycle_name, Cycle.time(end)-Cycle.time(1), sum(Cycle.v .* Cycle.dt)/1000);

%% 3. Thiết lập DP grid & weight
DP.SOC_min  = 0.4;
DP.SOC_max  = 0.8;
DP.N_soc    = 81;
DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);

DP.P_fc_min = 0;
DP.P_fc_max = 113000;            % 113 kW
DP.N_pfc    = 41;
DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);

DP.SOC_target   = 0.6;

% THỬ BAN ĐẦU: bạn có thể chỉnh 2 số này để SOC_end về gần 60%
% DP.w_batt_power = 0.005;          % phạt dùng pin (tuy không quá mạnh) 1e-4
% DP.w_soc_final  = 2e5;           % nếu SOC_end > 60% → tăng lên        5e4

% === CHỈNH Ở ĐÂY ===
DP.w_soc_final  = 2e5;      % phạt SOC cuối (alpha)
DP.w_soc_run    = 3e3;      % phạt SOC lệch mỗi bước
DP.w_batt_power = 1e-3;     % giảm nhẹ phạt |P_batt|


N  = Cycle.N;
dt = Cycle.dt;

%% 4. Backward DP
Cost_Map   = Inf(DP.N_soc, N);
Policy_Map = zeros(DP.N_soc, N);

% Terminal cost
for i = 1:DP.N_soc
    s = DP.SOC_grid(i);
    Cost_Map(i,N) = DP.w_soc_final * (s - DP.SOC_target)^2;
end

fprintf('--- Bắt đầu Backward DP trên %s ---\n', cycle_name);

for k = N-1:-1:1
    v_k  = Cycle.v(k);
    a_k  = Cycle.a(k);
    g_k  = Cycle.grade(k);
    dt_k = dt(k);

    SOC_mat = repmat(DP.SOC_grid', 1, DP.N_pfc);
    Pfc_mat = repmat(DP.P_fc_grid, DP.N_soc, 1);

    [SOC_next, Fuel, ~, P_batt] = New_Func_plant_model_DP( ...
        SOC_mat, Pfc_mat, v_k, a_k, g_k, Veh, dt_k);

    % Stage cost: nhiên liệu + phạt mềm dùng pin
    % Fuel_step = Fuel * dt_k;
    % Batt_cost = DP.w_batt_power * abs(P_batt);
    % Cost_inst = Fuel_step + Batt_cost;

    % 1) Cost nhiên liệu
    Fuel_step = Fuel * dt_k;
    
    % 2) Cost dùng pin
    Batt_cost = DP.w_batt_power * abs(P_batt);
    
    % 3) Cost lệch SOC tại bước k (running penalty)
    SOC_dev   = SOC_mat - DP.SOC_target;
    SOC_run_cost = DP.w_soc_run * (SOC_dev.^2);
    
    % Tổng stage cost
    Cost_inst = Fuel_step + Batt_cost + SOC_run_cost;

    % Không phạt cứng SOC tại đây, vì SOC_next đã clamp [0,1].
    % Nếu muốn, có thể thêm running penalty khi ra khỏi [SOC_min, SOC_max]:
    % soc_viol = max(0, DP.SOC_min - SOC_next) + max(0, SOC_next - DP.SOC_max);
    % Cost_inst = Cost_inst + w_run * soc_viol.^2;   % w_run nhỏ

    % Cost tương lai
    Cost_fut = interp1(DP.SOC_grid, Cost_Map(:,k+1), SOC_next, 'linear','extrap');

    Cost_tot = Cost_inst + Cost_fut;

    [min_cost, best_idx] = min(Cost_tot, [], 2);
    Cost_Map(:,k)   = min_cost;
    Policy_Map(:,k) = best_idx;

    if mod(k, 500) == 0
        fprintf('  Backward step k=%d/%d\n', k, N-1);
    end
end

fprintf('--- Backward xong ---\n');

%% 5. Forward simulation (apply optimal policy)
SOC_traj    = zeros(N,1);
P_fc_traj   = zeros(N,1);
P_batt_traj = zeros(N,1);
Fuel_traj   = zeros(N,1);

SOC_traj(1) = DP.SOC_target;

for k = 1:N-1
    v_k  = Cycle.v(k);
    a_k  = Cycle.a(k);
    g_k  = Cycle.grade(k);
    dt_k = dt(k);

    % Lookup SOC_index gần nhất
    [~, idx_soc] = min(abs(DP.SOC_grid - SOC_traj(k)));
    idx_pfc   = Policy_Map(idx_soc, k);
    P_fc_cmd  = DP.P_fc_grid(idx_pfc);

    [soc_next, fuel, ~, P_batt] = New_Func_plant_model_DP( ...
        SOC_traj(k), P_fc_cmd, v_k, a_k, g_k, Veh, dt_k);

    SOC_traj(k+1)  = soc_next;
    P_fc_traj(k)   = P_fc_cmd;
    P_batt_traj(k) = P_batt;
    Fuel_traj(k)   = fuel * dt_k;
end

Total_Fuel_g  = sum(Fuel_traj);
Dist_km       = sum(Cycle.v .* dt)/1000;
Fuel_kg100    = (Total_Fuel_g/1000) / (Dist_km / 100);

fprintf('\n=== KẾT QUẢ DP v2 – %s ===\n', cycle_name);
fprintf('SOC đầu  : %.2f %%\n', SOC_traj(1)*100);
fprintf('SOC cuối : %.2f %%\n', SOC_traj(end)*100);
fprintf('H2 total : %.1f g (%.3f kg/100km)\n', Total_Fuel_g, Fuel_kg100);

save(['DP_Result_v2_' cycle_name '.mat'], ...
     'SOC_traj','P_fc_traj','P_batt_traj','Fuel_traj', ...
     'DP','Cycle','Veh','Total_Fuel_g','Fuel_kg100');

%% 6. Plot
t = Cycle.time;
figure('Name',['DP v2 - ' cycle_name],'Color','w','Position',[100 100 1000 600]);

subplot(3,1,1);
plot(t, Cycle.v*3.6,'k','LineWidth',1.5); grid on;
ylabel('v [km/h]'); title(cycle_name);

subplot(3,1,2);
plot(t, P_fc_traj/1000,'r', t, P_batt_traj/1000,'b'); grid on;
ylabel('Power [kW]'); legend('P_{fc}','P_{batt}','Location','best');

subplot(3,1,3);
plot(t, SOC_traj*100,'m','LineWidth',1.5); grid on;
yline(DP.SOC_target*100,'--k','Target');
ylabel('SOC [%]'); xlabel('t [s]');
title(sprintf('SOC trajectory (Final = %.2f %%)', SOC_traj(end)*100));

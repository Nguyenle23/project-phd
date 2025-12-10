%% DP_Setup_Mirai_Simple.m
clear; clc;

load('Map_FC.mat');      % FC_Map_DP
load('Map_Batt.mat');    % Batt_Map_DP
load('Veh.mat');         % Veh_DP

Veh = Veh_DP;

% ----- Chọn chu trình -----
load("DC_UDDS.mat");
load("DC_HWFET.mat");
load("DC_US06.mat");

cycle_name = 'UDDS';      % đổi 'HWFET' hoặc 'US06' để test

switch cycle_name
    case 'UDDS',  raw = DC_UDDS;
    case 'HWFET', raw = DC_HWFET;
    case 'US06',  raw = DC_US06;
    otherwise, error('Tên cycle không đúng');
end

% ----- Xử lý chu trình -----
Cycle.time  = raw(:,1);
Cycle.v     = raw(:,2);
Cycle.grade = raw(:,3);

Cycle.dt = [diff(Cycle.time); Cycle.time(end)-Cycle.time(end-1)];
Cycle.dt(Cycle.dt <= 0) = 1;

a_raw  = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
Cycle.a = smoothdata(a_raw, 'movmean', 5);
Cycle.N = length(Cycle.time);

fprintf('Chu trình: %s | T=%.0fs | S=%.2f km\n', ...
    cycle_name, Cycle.time(end)-Cycle.time(1), sum(Cycle.v.*Cycle.dt)/1000);

% ----- Thiết lập DP -----
DP = struct();

DP.SOC_min  = 0.4;
DP.SOC_max  = 0.8;
DP.N_soc    = 81;
DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);

DP.P_fc_min = 0;
DP.P_fc_max = 113000;           % dùng full 113kW
DP.N_pfc    = 41;
DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);

DP.SOC_target  = 0.6;

% Weight (chuẩn bị tuning sau này)
DP.w_soc_final   = 2.0e4;       % penalty SOC cuối
DP.w_batt_power  = 5e-5;        % gamma: phạt |P_batt| (có thể chỉnh)
DP.w_soc_step    = 0;           % tạm thời bỏ
DP.w_smooth      = 0;           % chưa dùng

save('DP_Config_Simple.mat','DP','Cycle','Veh','Batt_Map_DP','FC_Map_DP','cycle_name');

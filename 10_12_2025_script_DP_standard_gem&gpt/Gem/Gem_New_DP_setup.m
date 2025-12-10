% %% === DP_SETUP.m : Cấu hình Dữ liệu và Lưới cho DP ===
% 
% % 1. LOAD CẤU HÌNH XE (Nếu chưa có trong Workspace)
% clearvars -except Batt_Map_DP FC_Map_DP Veh_DP Veh DC_ArtUrban DC_FTP75 DC_NEDC DC_UDDS DC_US06 DC_HWFET
% 
% % 1. Load cấu hình xe và Map (Đã làm ở Giai đoạn 1)
% load('Map_FC.mat');     
% load('Map_Batt.mat');   
% load('Veh.mat');   
% load("DC_ArtUrban.mat");
% load("DC_FTP75.mat");
% load("DC_NEDC.mat");
% load("DC_UDDS.mat");
% load("DC_US06.mat");
% load("DC_HWFET.mat");
% 
% % 2. CHỌN CHU TRÌNH LÁI (DRIVING CYCLE SELECTION)
% % Hãy đổi tên biến dưới đây thành tên chu trình bạn muốn chạy:
% % Lựa chọn: 'UDDS', 'NEDC', 'FTP75', 'ArtUrban' 'US06'
% cycle_name = 'UDDS'; 
% 
% % Load file dữ liệu chứa các biến DC_... (Nếu file tên là 'DriveCycles.mat')
% % load('DriveCycles.mat'); % <--- Bỏ comment dòng này nếu bạn lưu biến trong file .mat
% 
% % Lấy dữ liệu dựa trên lựa chọn
% switch cycle_name
%     case 'UDDS'
%         raw_data = DC_UDDS;
%     case 'NEDC'
%         raw_data = DC_NEDC;
%     case 'FTP75'
%         raw_data = DC_FTP75;
%     case 'ArtUrban'
%         raw_data = DC_ArtUrban;
%     case 'US06'
%         raw_data = DC_US06;
%     case 'HWFET'
%         raw_data = DC_HWFET;
%     otherwise
%         error('Tên chu trình không hợp lệ! Hãy kiểm tra lại biến cycle_name.');
% end
% 
% % 3. XỬ LÝ DỮ LIỆU CHU TRÌNH
% % Input Format: [Time (s), Velocity (m/s), Grade (rad)]
% Cycle.time  = raw_data(:, 1);
% Cycle.v     = raw_data(:, 2);
% Cycle.grade = raw_data(:, 3); % Lấy cột 3 (Dù bằng 0 vẫn cứ lấy cho chuẩn form)
% 
% % Tính bước thời gian dt
% Cycle.dt = [diff(Cycle.time); 1]; % Giả sử bước cuối cùng giống bước trước
% 
% % Tính gia tốc (a = dv/dt)
% % Lưu ý: diff làm giảm 1 phần tử, cần thêm 0 vào cuối để đủ kích thước
% Cycle.a = [diff(Cycle.v) ./ Cycle.dt(1:end-1); 0]; 
% 
% Cycle.N = length(Cycle.time); % Tổng số bước
% 
% fprintf('--- Đã load chu trình: %s ---\n', cycle_name);
% fprintf('Thời gian: %.0f s | Quãng đường: %.2f km\n', ...
%     Cycle.time(end), sum(Cycle.v .* Cycle.dt)/1000);
% 
% % 4. THIẾT LẬP KHÔNG GIAN TRẠNG THÁI (STATE SPACE - SOC)
% % Grid SOC: Chia nhỏ vùng pin cho phép hoạt động
% DP.SOC_min = 0.4;  % 40% (Giới hạn dưới an toàn)
% DP.SOC_max = 0.8;  % 80% (Giới hạn trên an toàn)
% DP.N_soc   = 101;  % Số điểm chia (Càng lớn càng mịn nhưng chạy chậm)
% DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);
% 
% % 5. THIẾT LẬP KHÔNG GIAN ĐIỀU KHIỂN (CONTROL SPACE - P_FC)
% % Grid P_fc: Các mức công suất Fuel Cell có thể chọn
% DP.P_fc_min = 0;
% DP.P_fc_max = Veh_DP.P_em_max_kW * 1000; % Max theo Motor (113kW)
% if DP.P_fc_max > 113000; DP.P_fc_max = 113000; end % Kẹp trần theo FC Stack
% 
% DP.N_pfc    = 61; % Số điểm chia công suất
% DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);
% 
% % 6. TRỌNG SỐ HÀM MỤC TIÊU (COST FUNCTION WEIGHTS)
% % Công thức J = Fuel + Alpha*(SOC - Target)^2 + Beta*Smoothness
% 
% DP.SOC_target = 0.6;   % Mức SOC mong muốn quay về (60%)
% 
% % Alpha: Phạt việc lệch SOC cuối chu trình (RẤT QUAN TRỌNG)
% % Nếu chạy xong mà SOC bị lệch nhiều -> Tăng số này lên
% DP.Alpha = 25000;      
% 
% % Beta: Phạt dao động công suất FC (Giúp bảo vệ tuổi thọ FC)
% % J_smooth = Beta * (P_fc_k - P_fc_k-1)^2
% DP.Beta  = 1e-5;       % Để nhỏ thôi để ưu tiên tiết kiệm nhiên liệu
% 
% % Penalty: Phạt vi phạm ràng buộc (Vô cùng)
% DP.Penalty = Inf;      
% 
% fprintf('\n--- Cấu hình DP hoàn tất ---\n');
% fprintf('Lưới SOC: %d điểm | Lưới Control: %d điểm\n', DP.N_soc, DP.N_pfc);
% fprintf('Target SOC: %.1f | Alpha: %.0f\n', DP.SOC_target, DP.Alpha);
% 
% % Lưu dữ liệu sẵn sàng cho Solver
% save('dp_data_ready.mat', 'DP', 'Cycle', 'Veh_DP');

%% === DP_Setup_Mirai.m ===
clear; clc;

% 1. LOAD MAP & VEH
load('Map_FC.mat');      % FC_Map_DP hoặc FC_Map
load('Map_Batt.mat');    % Batt_Map_DP
load('Veh.mat');         % Veh_DP

Veh = Veh_DP;            % đặt tên ngắn gọn

% 2. LOAD DRIVE CYCLES
load("DC_UDDS.mat");
load("DC_HWFET.mat");
load("DC_US06.mat");

% 3. CHỌN CHU TRÌNH
cycle_name = 'UDDS';   % <-- đổi ở đây: 'UDDS', 'HWFET', 'US06'

switch cycle_name
    case 'UDDS'
        raw = DC_UDDS;
    case 'HWFET'
        raw = DC_HWFET;
    case 'US06'
        raw = DC_US06;
    otherwise
        error('Chu trình không hợp lệ.');
end

% 4. XỬ LÝ CHU TRÌNH
Cycle.time  = raw(:,1);
Cycle.v     = raw(:,2);        % [m/s]
Cycle.grade = raw(:,3);        % [rad] (0 nếu bằng phẳng)

Cycle.dt = [diff(Cycle.time);  Cycle.time(end)-Cycle.time(end-1)];
Cycle.dt(Cycle.dt <= 0) = 1;   % tránh lỗi

a_raw = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
Cycle.a = smoothdata(a_raw, 'movmean', 5);   % làm mượt nhẹ
Cycle.N = length(Cycle.time);

fprintf('--- Chu trình: %s ---\n', cycle_name);
fprintf('Thời gian: %.0f s | Quãng đường: %.2f km\n', ...
    Cycle.time(end)-Cycle.time(1), sum(Cycle.v.*Cycle.dt)/1000);

% 5. THIẾT LẬP DP GRID
DP = struct();

% State: SOC
DP.SOC_min  = 0.4;
DP.SOC_max  = 0.8;
DP.N_soc    = 81;
DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);

% Control: P_fc [W]
DP.P_fc_min = 0;
DP.P_fc_max = 90000;   % 90kW – realistic Mirai
DP.N_pfc    = 41;
DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);

% Target SOC & Weights
DP.SOC_target    = 0.6;
DP.w_soc_step    = 0;          % phạt SOC lệch mỗi bước (có thể để 0)
DP.w_soc_final   = 2.5e4;      % phạt cuối chu trình
DP.w_batt_power  = 1e-4;       % γ: phạt công suất pin |P_batt|
DP.w_smooth      = 0;          % để 0, chưa dùng smoothness

fprintf('DP grid: %d SOC points, %d control points\n', DP.N_soc, DP.N_pfc);

save('DP_Config_Mirai.mat', 'DP', 'Cycle', 'Veh', 'Batt_Map_DP', 'FC_Map_DP', 'cycle_name');

%% ========================================================================
%  MASTER SCRIPT: TỰ ĐỘNG HÓA TÌM KIẾM THAM SỐ TỐI ƯU (GRID SEARCH)
%  Mục tiêu: Tìm bộ [Alpha, Beta, SOC_Target] cho kết quả H2 thấp nhất.
% ========================================================================
% clc; clear; close all;
%% 

% --- 1. CẤU HÌNH MÔ PHỎNG & DỮ LIỆU ---
model_name = 'DP_FC_Test'; % <--- [SỬA TÊN FILE SIMULINK Ở ĐÂY]
csvFile    = 'P_elec_kW_output.csv';      % File dữ liệu chu trình lái

% Load dữ liệu tải (Load 1 lần dùng mãi mãi)
try
    data_load = readmatrix(csvFile);
    P_load_profile = data_load(:,2); % Giả sử cột 2 là công suất kW
    time_sim = data_load(:,1);
    fprintf('>> Đã load dữ liệu tải: %d điểm.\n', length(P_load_profile));
catch
    error('Không tìm thấy file CSV dữ liệu tải.');
end

% Đảm bảo biến 'Batt' tồn tại (Nếu bạn lưu trong file mat thì load ra)
if ~exist('Batt', 'var')
    load('Battery_Data.mat'); % Bỏ comment nếu bạn có file này
    % Hoặc chạy script khởi tạo nhanh nếu chưa có
    % fprintf('Cảnh báo: Đang dùng dữ liệu Batt giả lập. Hãy load dữ liệu thật!\n');
    % Batt.soc_sorted_NCR20700B = linspace(0,100,101)';
    % Batt.voltage_sorted_NCR20700B = linspace(3.2, 4.2, 101)';
end

% --- 2. THIẾT LẬP KHÔNG GIAN TÌM KIẾM (SEARCH SPACE) ---
% Bạn có thể thêm bớt giá trị tùy thích
% alpha_list      = [1e10, 1e11, 1e12, 5e12];       % Phạt điểm cuối
% beta_list       = [1e3, 50e3, 100e3, 250e3];      % Phạt dao động SOC
% soc_target_list = [0.60, 0.65, 0.68, 0.70, 0.72]; % Mục tiêu ảo (để bù trễ Rate Limiter)

% % Cố định Alpha (vì nó ít ảnh hưởng)
% alpha_list = [1e9, 1e10];  %1e10
% 
% % Quét Beta ở vùng thấp và trung bình kỹ hơn
% beta_list  = [50e3 10e4 50e4]; % [1e3, 5e3, 1e4, 5e4];
% % [0, 200, 500, 1000, 1500, 2000];  [1000, 2500, 5000, 7500, 10000, 20000]; %[1e3, 5e3, 1e4, 5e4, 1e5]; 
% 
% % Tăng Target lên cao hơn nữa để bù sụt áp 18%
% soc_target_list = [0.68, 0.70, 0.72]; %[0.60, 0.65, 0.70]; 
% [0.70, 0.72]; [0.66, 0.68, 0.70]; %[0.72, 0.75, 0.78, 0.80]; 

alpha_list      = [1e9, 1e10, 1e11, 1e12, 5e12];   
beta_list       = [0, 500, 1e3, 5e3, 50e3 100e3 250e3];
soc_target_list = [0.59, 0.60, 0.65, 0.68, 0.70];

% Tạo danh sách tổ hợp (Combinations)
[A, B, S] = ndgrid(alpha_list, beta_list, soc_target_list);
combinations = [A(:), B(:), S(:)];
num_cases = size(combinations, 1);

fprintf('>> Tổng số trường hợp cần chạy: %d cases.\n', num_cases);
fprintf('>> Nhấn Ctrl+C để dừng sớm nếu cần.\n\n');

% Chuẩn bị bảng lưu kết quả
RESULTS = table();

% --- 3. CHUẨN BỊ SIMULINK (CHẾ ĐỘ FAST RESTART) ---
if ~bdIsLoaded(model_name)
    load_system(model_name);
end
% Bật Fast Restart để không phải biên dịch lại mô hình mỗi lần chạy (Rất nhanh)
set_param(model_name, 'FastRestart', 'off'); 

%% --- 4. VÒNG LẶP CHÍNH (MAIN LOOP) ---
t_start = tic;

for i = 1:num_cases
    % Lấy tham số cho vòng lặp này
    cur_alpha  = combinations(i, 1);
    cur_beta   = combinations(i, 2);
    cur_target = combinations(i, 3);
    
    fprintf('--- Case %d/%d | Alpha=%.0e, Beta=%.0e, Target=%.2f ---\n', ...
            i, num_cases, cur_alpha, cur_beta, cur_target);
            
    % [BƯỚC A] CHẠY DP & TẠO MAP
    try
        [P_fc_map_kW, P_load_axis_kW, SOC_axis_map, ~] = run_dp_core( ...
            P_load_profile, cur_alpha, cur_beta, cur_target, 1e3);
            
        % Đẩy biến vào Base Workspace để Simulink nhìn thấy
        assignin('base', 'P_fc_map_kW', P_fc_map_kW);
        assignin('base', 'P_load_axis_kW', P_load_axis_kW);
        assignin('base', 'SOC_axis_map', SOC_axis_map);
        
        % Cập nhật lại các biến thời gian nếu Simulink cần
        % assignin('base', 'T_final', time_sim(end)); 
        
    catch ME
        fprintf('   [LỖI DP]: %s\n', ME.message);
        continue; % Bỏ qua case này
    end
    
    % [BƯỚC B] CHẠY SIMULINK
    try
        simOut = sim(model_name);
        
        % [BƯỚC C] TÍNH TOÁN METRIC (Đánh giá nhanh)
        % Lấy dữ liệu ra (Check tên biến trong To Workspace của bạn)
        % Giả sử: I_fc_out_A, SOC_batt
        I_fc_vec = simOut.I_fc_out_A.Data;
        SOC_vec  = simOut.SOC_batt.Data; % Đơn vị % (0-100) hoặc 0-1 tuỳ model
        
        % Xử lý đơn vị SOC về %
        if max(SOC_vec) <= 1, SOC_vec = SOC_vec * 100; end
        
        % 1. Tính tổng H2 (g)
        N_cell = 370; F_const = 96485; M_H2 = 2.016;
        m_dot_H2 = (N_cell * I_fc_vec * M_H2) / (2 * F_const);
        time_vec = simOut.tout;
        H2_meas = trapz(time_vec, m_dot_H2);
        
        % 2. Tính Delta SOC (%)
        SOC_start_val = SOC_vec(1);
        SOC_end_val   = SOC_vec(end);
        dSOC = SOC_end_val - SOC_start_val; % Dương là dư, Âm là thiếu
        
        % 3. Tính H2 Quy đổi (Compensated)
        % Công thức: H2_eq = H2_meas - (dSOC * k)
        % Hệ số k: 1% SOC (16Ah pack) ~ 57600 As * 345V ~ 5.5 Wh cơ
        % Quy ra H2 (hiệu suất 50%): ~ 3.5 gram H2 cho mỗi 1% SOC
        k_factor = 3.5; 
        H2_equiv = H2_meas - (dSOC * k_factor);

        % TÍNH HIỆU SUẤT CHUẨN 
        % P_fc_calc = simOut.P_fc_out_kW.Data;
        % LHV_H2 = 120000;
        % 
        % Energy_Out_J = trapz(time_vec, P_fc_calc);       % Tổng năng lượng điện (J)
        % Energy_In_J  = H2_meas * LHV_H2;  % Tổng năng lượng hóa học (J)
        % Eta_Cycle    = Energy_Out_J / Energy_In_J;    % Hiệu suất chu trình
        % Eta_Cycle_Avg = mean(Eta_Cycle)*100;

        % Lưu vào bảng
        newRow = {i, cur_alpha, cur_beta, cur_target, H2_meas, SOC_end_val, dSOC, H2_equiv, Eta_Cycle};
        RESULTS = [RESULTS; newRow];
        
        fprintf('   => H2: %.1fg | End SOC: %.2f%% (Diff: %+.2f%%) | Eq H2: %.1fg \n', ...
                H2_meas, SOC_end_val, dSOC, H2_equiv);
                
    catch ME
        fprintf('   [LỖI SIMULINK]: %s\n', ME.message);
    end
end

%% --- 5. TỔNG HỢP & TÌM "NHÀ VÔ ĐỊCH" ---
set_param(model_name, 'FastRestart', 'off'); % Tắt chế độ nhanh
toc(t_start);

RESULTS.Properties.VariableNames = {'ID','Alpha','Beta','Target','H2_Meas','SOC_End','dSOC','H2_Eq'};

% Sắp xếp theo H2 Quy đổi thấp nhất
RESULTS_SORTED = sortrows(RESULTS, 'H2_Eq', 'ascend');

fprintf('\n=== TOP 5 BỘ THAM SỐ TỐT NHẤT ===\n');
disp(RESULTS_SORTED(1:min(5, height(RESULTS)), :));

% Lấy bộ tốt nhất
Best_Case = RESULTS_SORTED(1,:);
fprintf('\n>>> KHUYẾN NGHỊ: Hãy dùng bộ tham số ID %d\n', Best_Case.ID);
fprintf('    Alpha=%.0e, Beta=%.0e, Target=%.2f\n', ...
        Best_Case.Alpha, Best_Case.Beta, Best_Case.Target);

% Lưu kết quả
save('GridSearch_Results.mat', 'RESULTS', 'RESULTS_SORTED');
fprintf('Đã lưu kết quả vào GridSearch_Results.mat\n');
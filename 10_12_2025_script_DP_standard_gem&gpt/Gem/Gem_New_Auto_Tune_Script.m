% %% === AUTO TUNING SCRIPT FOR DP ===
% load('Map_FC.mat');     
% load('Map_Batt.mat');   
% load('Veh.mat');   
% load("DC_ArtUrban.mat");
% load("DC_FTP75.mat");
% load("DC_NEDC.mat");
% load("DC_UDDS.mat");
% load("DC_US06.mat");
% load("DC_HWFET.mat");
% clearvars -except Batt_Map_DP FC_Map_DP Veh_DP Veh DC_ArtUrban DC_FTP75 DC_NEDC DC_UDDS DC_US06 DC_HWFET;
% 
% % 1. CẤU HÌNH TUNING
% Cycles_To_Tune = {'UDDS', 'HWFET', 'US06'}; % 3 Chu trình bạn yêu cầu
% Alpha_List     = [5000, 15000, 25000, 40000, 60000]; % Dải Alpha thử nghiệm
% Beta_Fixed     = [0 1e-6 5e-6 1e-5 5e-5];            % Giữ cố định Beta cho đơn giản 1e-5
% 
% % Bảng lưu kết quả
% Results = table();
% 
% fprintf('=== BẮT ĐẦU AUTO TUNING ===\n');
% 
% for c = 1:length(Cycles_To_Tune)
%     cyc_name = Cycles_To_Tune{c};
% 
%     % Load dữ liệu chu trình vào struct Cycle
%     switch cyc_name
%         case 'UDDS',  raw = DC_UDDS;
%         case 'HWFET', raw = DC_HWFET;
%         case 'US06',  raw = DC_US06;
%     end
%     Cycle.time = raw(:,1); Cycle.v = raw(:,2); Cycle.grade = raw(:,3);
%     Cycle.dt = [diff(Cycle.time); 1];
%     % Làm mượt gia tốc để tránh lỗi ảo trên US06
%     a_raw = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
%     Cycle.a = smoothdata(a_raw, 'movmean', 5); 
%     Cycle.N = length(Cycle.time);
% 
%     fprintf('\n>>> Đang Tuning chu trình: %s (%d s) <<<\n', cyc_name, Cycle.N);
% 
%     for a = 1:length(Alpha_List)
%         alpha_val = Alpha_List(a);
% 
%         % --- A. SETUP DP ---
%         DP.SOC_min = 0.4; DP.SOC_max = 0.8; DP.N_soc = 81; % Giảm số điểm để chạy nhanh hơn (81 thay vì 101)
%         DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);
%         DP.P_fc_min = 0; DP.P_fc_max = 113000; DP.N_pfc = 41;
%         DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);
%         DP.SOC_target = 0.6;
%         DP.Alpha = alpha_val;
%         DP.Beta = Beta_Fixed;
% 
%         % --- B. RUN SOLVER (BACKWARD) ---
%         Cost_Map = Inf(DP.N_soc, Cycle.N);
%         Policy_Map = zeros(DP.N_soc, Cycle.N);
%         Cost_Map(:, Cycle.N) = DP.Alpha * (DP.SOC_grid - DP.SOC_target).^2;
% 
%         % (Logic Solver thu gọn để chạy trong script)
%         for k = (Cycle.N-1):-1:1
%              v_k = Cycle.v(k); a_k = Cycle.a(k); gr_k = Cycle.grade(k);
%              SOC_mat = repmat(DP.SOC_grid', 1, DP.N_pfc);
%              P_fc_mat = repmat(DP.P_fc_grid, DP.N_soc, 1);
% 
%              [SOC_next, Fuel, ~, Is_Violated] = Func_plant_model(SOC_mat, P_fc_mat, v_k, a_k, gr_k, Veh_DP, 1);
% 
%              Cost_inst = Fuel;
%              Cost_fut = interp1(DP.SOC_grid, Cost_Map(:, k+1), SOC_next, 'linear', 'extrap');
%              Cost_tot = Cost_inst + Cost_fut;
% 
%              % Constraints
%              idx_soc_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
%              Cost_tot(Is_Violated | idx_soc_out) = Inf;
% 
%              [min_c, best_idx] = min(Cost_tot, [], 2);
%              Cost_Map(:, k) = min_c;
%              Policy_Map(:, k) = best_idx;
%         end
% 
%         % --- C. RUN FORWARD SIMULATION ---
%         Sim_SOC = zeros(1, Cycle.N); Sim_SOC(1) = 0.6;
%         Sim_Fuel = 0;
%         Is_Feasible = true;
% 
%         for k = 1:(Cycle.N-1)
%              P_fc_opt = interp1(DP.SOC_grid, DP.P_fc_grid(Policy_Map(:,k)), Sim_SOC(k), 'linear');
%              % Kẹp P_fc
%              P_fc_opt = max(0, min(P_fc_opt, DP.P_fc_max));
%              if isnan(P_fc_opt), P_fc_opt = 0; end % Phòng lỗi
% 
%              [s_next, f, ~, is_vio] = Func_plant_model(Sim_SOC(k), P_fc_opt, Cycle.v(k), Cycle.a(k), Cycle.grade(k), Veh_DP, 1);
%              Sim_SOC(k+1) = s_next;
%              Sim_Fuel = Sim_Fuel + f;
% 
%              if is_vio || Sim_SOC(k) < 0.35 || Sim_SOC(k) > 0.85
%                  Is_Feasible = false; % Đánh dấu là fail
%              end
%         end
% 
%         % --- D. GHI NHẬN KẾT QUẢ ---
%         SOC_End = Sim_SOC(end);
%         Delta_SOC = (SOC_End - 0.6) * 100; % %
%         Fuel_kg_100km = (Sim_Fuel/1000) / (sum(Cycle.v)/1000/1000 * 100);
% 
%         fprintf('   Alpha: %5d | SOC End: %5.2f%% | Fuel: %5.2f g | Feasible: %d\n', ...
%             alpha_val, SOC_End*100, Sim_Fuel, Is_Feasible);
% 
%         new_row = {cyc_name, alpha_val, SOC_End*100, Delta_SOC, Sim_Fuel, Fuel_kg_100km, Is_Feasible};
%         Results = [Results; new_row];
%     end
% end
% 
% Results.Properties.VariableNames = {'Cycle', 'Alpha', 'SOC_End', 'Delta_SOC', 'Fuel_g', 'Kg_100km', 'Feasible'};
% disp('=== BẢNG BÁO CÁO KẾT QUẢ TUNING ===');
% disp(Results);
% 
% % Gợi ý chọn Alpha
% disp('Gợi ý: Chọn Alpha sao cho SOC_End gần 60% nhất (Delta nhỏ nhất) và Feasible = 1.');
% save('Tuning_Report.mat', 'Results');

%% === AUTO TUNING SCRIPT (PARALLEL VERSION) ===
% Yêu cầu: Parallel Computing Toolbox
% Cách chạy: Gõ 'parpool' trước khi chạy script này để khởi động worker (hoặc để Matlab tự bật)

load('Map_FC.mat');     
load('Map_Batt.mat');   
load('Veh.mat');   
load("DC_ArtUrban.mat");
load("DC_FTP75.mat");
load("DC_NEDC.mat");
load("DC_UDDS.mat");
load("DC_US06.mat");
load("DC_HWFET.mat");
clearvars -except Batt_Map_DP FC_Map_DP Veh_DP Veh DC_ArtUrban DC_FTP75 DC_NEDC DC_UDDS DC_US06 DC_HWFET;

% --- 1. CẤU HÌNH ---
Cycles_To_Tune = {'UDDS', 'HWFET', 'US06'}; 
Alpha_List     = [5000, 15000, 25000, 50000]; 
Beta_List      = [1e-6, 1e-5]; 

% Gom dữ liệu
All_Cycles_Data.UDDS  = DC_UDDS;
All_Cycles_Data.HWFET = DC_HWFET;
All_Cycles_Data.US06  = DC_US06;

% Tạo Job List
Jobs = struct();
idx = 0;
for c = 1:length(Cycles_To_Tune)
    for a = 1:length(Alpha_List)
        for b = 1:length(Beta_List)
            idx = idx + 1;
            Jobs(idx).CycleName = Cycles_To_Tune{c};
            Jobs(idx).Alpha = Alpha_List(a);
            Jobs(idx).Beta = Beta_List(b);
            Jobs(idx).ID = idx;
        end
    end
end
Total_Jobs = idx;
fprintf('=== ĐÃ LẬP %d CÔNG VIỆC ===\n', Total_Jobs);

Temp_Results = cell(Total_Jobs, 1);
Total_Tic = tic;
Q = parallel.pool.DataQueue;
afterEach(Q, @(data) fprintf('%s', data));

parfor i = 1:Total_Jobs
    ThisJob = Jobs(i);
    cyc_name = ThisJob.CycleName;
    alpha_val = ThisJob.Alpha;
    beta_val = ThisJob.Beta;
    
    send(Q, sprintf('[Worker] Job %d/%d: %s | A=%d | B=%.1e\n', i, Total_Jobs, cyc_name, alpha_val, beta_val));
    
    % --- PREPARE DATA ---
    raw = []; % Khởi tạo để tránh Warning
    switch cyc_name
        case 'UDDS',  raw = All_Cycles_Data.UDDS;
        case 'HWFET', raw = All_Cycles_Data.HWFET;
        case 'US06',  raw = All_Cycles_Data.US06;
    end
    
    Cycle = struct();
    Cycle.time = raw(:,1); Cycle.v = raw(:,2); Cycle.grade = raw(:,3);
    Cycle.dt = [diff(Cycle.time); 1];
    a_raw = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
    Cycle.a = smoothdata(a_raw, 'movmean', 5); 
    Cycle.N = length(Cycle.time);
    
    DP = struct();
    DP.SOC_min = 0.4; DP.SOC_max = 0.8; DP.N_soc = 81;
    DP.SOC_grid = linspace(DP.SOC_min, DP.SOC_max, DP.N_soc);
    DP.P_fc_min = 0; DP.P_fc_max = 113000; DP.N_pfc = 41;
    DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);
    DP.SOC_target = 0.6;
    DP.Alpha = alpha_val;
    DP.Beta = beta_val;
    
    % --- BACKWARD SOLVER ---
    Cost_Map = Inf(DP.N_soc, Cycle.N);
    Policy_Map = zeros(DP.N_soc, Cycle.N);
    Cost_Map(:, Cycle.N) = DP.Alpha * (DP.SOC_grid - DP.SOC_target).^2;
    
    % Biến tạm để tính Smoothness Cost
    P_fc_prev_grid = DP.P_fc_grid; % Giả sử bước trước đó (đơn giản hóa)
    
    for k = (Cycle.N-1):-1:1
         v_k = Cycle.v(k); a_k = Cycle.a(k); gr_k = Cycle.grade(k);
         
         SOC_mat = repmat(DP.SOC_grid', 1, DP.N_pfc);
         P_fc_mat = repmat(DP.P_fc_grid, DP.N_soc, 1);
         
         [SOC_next, Fuel, ~, Is_Violated] = Func_plant_model(SOC_mat, P_fc_mat, v_k, a_k, gr_k, Veh_DP, 1);
         
         % 1. Cost Nhiên liệu
         Cost_inst = Fuel; 
         
         % 2. Phạt Vi phạm (THỰC HIỆN TẠI ĐÂY)
         Cost_inst(Is_Violated) = 1e8; % Phạt 100 triệu (đủ lớn nhưng không phải Inf để tránh NaN)
         
         % 3. Cost SOC out of bounds
         idx_soc_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
         Cost_inst(idx_soc_out) = 1e8; 
         
         % 4. Cost Future
         Cost_fut = interp1(DP.SOC_grid, Cost_Map(:, k+1), SOC_next, 'linear', 'extrap');
         
         % Tổng
         Cost_tot = Cost_inst + Cost_fut;
         
         [min_c, best_idx] = min(Cost_tot, [], 2);
         Cost_Map(:, k) = min_c;
         Policy_Map(:, k) = best_idx;
    end
    
    % --- FORWARD SIMULATION ---
    Sim_SOC = zeros(1, Cycle.N); Sim_SOC(1) = 0.6;
    Sim_Fuel = 0;
    Is_Feasible = true;
    
    for k = 1:(Cycle.N-1)
         P_fc_opt = interp1(DP.SOC_grid, DP.P_fc_grid(Policy_Map(:,k)), Sim_SOC(k), 'linear', 'extrap');
         P_fc_opt = max(0, min(P_fc_opt, DP.P_fc_max));
         
         [s_next, f, ~, is_vio] = Func_plant_model(Sim_SOC(k), P_fc_opt, Cycle.v(k), Cycle.a(k), Cycle.grade(k), Veh_DP, 1);
         
         Sim_SOC(k+1) = s_next;
         
         % CHỈ CỘNG NHIÊN LIỆU THẬT
         if ~is_vio
            Sim_Fuel = Sim_Fuel + f;
         else
            % Nếu vi phạm ở Forward, ta vẫn cộng nhiên liệu, nhưng đánh dấu Feasible = 0
            % Không cộng 1000g phạt vào đây để số liệu dễ nhìn
            Sim_Fuel = Sim_Fuel + f; 
            Is_Feasible = false;
         end
         
         if Sim_SOC(k) < 0.35 || Sim_SOC(k) > 0.85
             Is_Feasible = false;
         end
    end
    
    % --- RESULT ---
    SOC_End = Sim_SOC(end);
    Delta_SOC = (SOC_End - 0.6) * 100;
    Fuel_kg_100km = (Sim_Fuel/1000) / (sum(Cycle.v)/1000/1000 * 100);
    
    Temp_Results{i} = {cyc_name, alpha_val, beta_val, SOC_End*100, Delta_SOC, Sim_Fuel, Fuel_kg_100km, Is_Feasible};
    
    send(Q, sprintf('   -> [DONE Job %d] %s: SOC=%.1f%% | Fuel=%.1fg | Feasible=%d\n', ...
        i, cyc_name, SOC_End*100, Sim_Fuel, Is_Feasible));
end

Results = cell2table(vertcat(Temp_Results{:}), ...
    'VariableNames', {'Cycle', 'Alpha', 'Beta', 'SOC_End', 'Delta_SOC', 'Fuel_g', 'Kg_100km', 'Feasible'});

fprintf('\n=== HOÀN THÀNH %.2fs ===\n', toc(Total_Tic));
disp(Results);
save('Tuning_Report_Final.mat', 'Results');

%% AUTO TUNING DP WEIGHTS TRÊN 6 CHU TRÌNH – FULL LOG + MAT + EXCEL
clear; clc;

%% 1. Load cấu hình dùng chung
load('Map_FC.mat');      % FC_Map_DP
load('Map_Batt.mat');    % Batt_Map_DP
load('Veh.mat');         % Veh_DP
Veh = Veh_DP;

%% 2. Load toàn bộ 6 chu trình
Cycles = struct();
Cycles.name = ["UDDS","HWFET","US06","ARTURBAN","FTP75","NEDC"];
Cycles.file = ["DC_UDDS.mat","DC_HWFET.mat","DC_US06.mat", ...
               "DC_ArtUrban.mat","DC_FTP75.mat","DC_NEDC.mat"];

N_cycle = numel(Cycles.name);

for i = 1:N_cycle
    raw = load(Cycles.file(i));
    fn = fieldnames(raw);
    data = raw.(fn{1});          % lấy ma trận bên trong file
    
    Cycles.data{i}.time  = data(:,1);
    Cycles.data{i}.v     = data(:,2);
    Cycles.data{i}.grade = data(:,3);

    dt = [diff(data(:,1)); data(end,1)-data(end-1,1)];
    dt(dt<=0) = 1;

    a_raw = [diff(data(:,2))./dt(1:end-1); 0];
    Cycles.data{i}.a = smoothdata(a_raw,'movmean',5);
    Cycles.data{i}.dt = dt;
    Cycles.data{i}.N  = length(dt);
end

%% 3. Define dải trọng số để tuning
W_batt   = [1e-4, 5e-4, 1e-3, 2e-3];
W_run    = [1e3, 2e3, 3e3, 5e3];
W_final  = [1e5, 2e5, 5e5];

ParamSet = [];
for i=1:length(W_batt)
    for j=1:length(W_run)
        for k=1:length(W_final)
            ParamSet = [ParamSet; W_batt(i), W_run(j), W_final(k)];
        end
    end
end
N_param = size(ParamSet,1);

%% 4. Biến lưu kết quả
Fuel_all  = zeros(N_param, N_cycle);
SOCend_all = zeros(N_param, N_cycle);
SOCerr_all = zeros(N_param, N_cycle);
Fuel_mean = zeros(N_param,1);
SOC_mean  = zeros(N_param,1);

%% 5. Chạy song song
parpool;  

parfor id = 1:N_param
    wb = ParamSet(id,1);
    wr = ParamSet(id,2);
    wf = ParamSet(id,3);

    fuel_cyc   = zeros(N_cycle,1);
    soc_end_cy = zeros(N_cycle,1);
    soc_err_cy = zeros(N_cycle,1);

    for c = 1:N_cycle
        cyc = Cycles.data{c};

        [fuel_g, soc_end] = Gpt_RunOneDP( ...
            cyc, Veh, wb, wr, wf);

        fuel_cyc(c)   = fuel_g;
        soc_end_cy(c) = soc_end;
        soc_err_cy(c) = abs(soc_end - 0.6);
    end

    Fuel_all(id,:)  = fuel_cyc';
    SOCend_all(id,:) = soc_end_cy';
    SOCerr_all(id,:) = soc_err_cy';

    Fuel_mean(id) = mean(fuel_cyc);
    SOC_mean(id)  = mean(soc_err_cy);

    % Log-progress
    fprintf("Case %d/%d : wb=%.2e, wr=%.2e, wf=%.2e  | H2_mean=%.3f  SOCerr=%.3f\n", ...
        id, N_param, wb, wr, wf, Fuel_mean(id), SOC_mean(id));
end

%% 6. Lưu file MAT
Results.ParamSet   = ParamSet;
Results.CycleNames = Cycles.name;
Results.Fuel_all   = Fuel_all;
Results.SOCend_all = SOCend_all;
Results.SOCerr_all = SOCerr_all;
Results.Fuel_mean  = Fuel_mean;
Results.SOC_mean   = SOC_mean;

save("DP_AutoTune_Results.mat","Results");

%% 7. Xuất EXCEL
Header = ["W_batt","W_run","W_final", ...
          "Fuel_UDDS","Fuel_HWFET","Fuel_US06","Fuel_ARTURBAN","Fuel_FTP75","Fuel_NEDC", ...
          "SOCend_UDDS","SOCend_HWFET","SOCend_US06","SOCend_ARTURBAN","SOCend_FTP75","SOCend_NEDC", ...
          "SOCerr_UDDS","SOCerr_HWFET","SOCerr_US06","SOCerr_ARTURBAN","SOCerr_FTP75","SOCerr_NEDC", ...
          "Fuel_mean","SOCerr_mean"];

TableOut = [ParamSet, Fuel_all, SOCend_all, SOCerr_all, Fuel_mean, SOC_mean];

xlswrite("DP_AutoTune_Results.xlsx", [Header; num2cell(TableOut)]);

fprintf("\nAUTO TUNING COMPLETE – results saved to MAT & Excel.\n");




% % %% ============================================================
% % %   DP_AutoTune_Simple.m
% % %   Tuning Alpha (SOC final), Gamma (|P_batt|), Penalty
% % %   trên 3 chu trình: UDDS, HWFET, US06 (chạy song song)
% % % =============================================================
% % 
% % clear; clc;
% % 
% % % ---------- 1. Load map & vehicle ----------
% % load('Map_FC.mat');      % FC_Map_DP
% % load('Map_Batt.mat');    % Batt_Map_DP
% % load('Veh.mat');         % Veh_DP
% % 
% % Veh = Veh_DP;
% % 
% % % ---------- 2. Load driving cycles ----------
% % load("DC_UDDS.mat");
% % load("DC_HWFET.mat");
% % load("DC_US06.mat");
% % 
% % CycleNames = {'UDDS','HWFET','US06'};
% % CycleData  = {DC_UDDS, DC_HWFET, DC_US06};
% % 
% % % ---------- 3. Hyperparameter grids ----------
% % Alpha_list   = [1e4 2e4 3e4 4e4 5e4];       % phạt SOC cuối
% % Gamma_list   = [1e-5 3e-5 1e-4];           % phạt |P_batt|
% % Penalty_list = [1e5 1e6];                  % cost khi vi phạm
% % 
% % % DP grid (cố định cho mọi case)
% % SOC_min  = 0.4;
% % SOC_max  = 0.8;
% % N_soc    = 81;
% % P_fc_max = 113000;                         % 113 kW
% % N_pfc    = 41;
% % SOC_target = 0.6;
% % 
% % % ---------- 4. Lập danh sách job ----------
% % Jobs = struct();
% % idx = 0;
% % for ia = 1:length(Alpha_list)
% %     for ig = 1:length(Gamma_list)
% %         for ip = 1:length(Penalty_list)
% %             idx = idx + 1;
% %             Jobs(idx).Alpha   = Alpha_list(ia);
% %             Jobs(idx).Gamma   = Gamma_list(ig);
% %             Jobs(idx).Penalty = Penalty_list(ip);
% %         end
% %     end
% % end
% % N_jobs = idx;
% % fprintf('=== Lập %d bộ tham số để tuning ===\n', N_jobs);
% % 
% % ResultsCell = cell(N_jobs,1);
% % 
% % % ---------- 5. Chạy song song ----------
% % % (Nếu chưa có pool thì MATLAB sẽ tự mở khi gặp parfor)
% % tic;
% % parfor j = 1:N_jobs
% %     Alpha   = Jobs(j).Alpha;
% %     Gamma   = Jobs(j).Gamma;
% %     Penalty = Jobs(j).Penalty;
% % 
% %     % Mảng lưu kết quả cho 3 cycle
% %     Fuel_kg100  = zeros(1,3);
% %     SOC_end     = zeros(1,3);
% %     SOC_err     = zeros(1,3);
% %     Violations  = zeros(1,3);
% % 
% %     for ic = 1:3
% %         raw = CycleData{ic};
% %         cycName = CycleNames{ic};
% % 
% %         out = run_dp_single_cycle(raw, cycName, ...
% %                     Veh, Batt_Map_DP, FC_Map_DP, ...
% %                     Alpha, Gamma, Penalty, ...
% %                     SOC_target, SOC_min, SOC_max, ...
% %                     N_soc, P_fc_max, N_pfc);
% % 
% %         Fuel_kg100(ic) = out.Fuel_kg100;
% %         SOC_end(ic)    = out.SOC_end;
% %         SOC_err(ic)    = out.SOC_err;
% %         Violations(ic) = out.Violations;
% %     end
% % 
% %     % Gộp thành 1 row
% %     ResultsCell{j} = {Alpha, Gamma, Penalty, ...
% %         Fuel_kg100(1), Fuel_kg100(2), Fuel_kg100(3), ...
% %         SOC_end(1), SOC_end(2), SOC_end(3), ...
% %         SOC_err(1), SOC_err(2), SOC_err(3), ...
% %         Violations(1), Violations(2), Violations(3)};
% % end
% % TotalTime = toc;
% % fprintf('=== Auto tuning xong trong %.1f s ===\n', TotalTime);
% % 
% % % ---------- 6. Gom kết quả thành table ----------
% % Results = cell2table(vertcat(ResultsCell{:}), ...
% %     'VariableNames', { ...
% %       'Alpha','Gamma','Penalty', ...
% %       'Fuel_UDDS','Fuel_HWFET','Fuel_US06', ...
% %       'SOCend_UDDS','SOCend_HWFET','SOCend_US06', ...
% %       'SOCerr_UDDS','SOCerr_HWFET','SOCerr_US06', ...
% %       'Viol_UDDS','Viol_HWFET','Viol_US06'});
% % 
% % % Thêm cột tổng
% % Results.MeanFuel_kg100 = mean(Results{:,{'Fuel_UDDS','Fuel_HWFET','Fuel_US06'}},2);
% % Results.MaxSOCerr_pct  = max(abs(Results{:,{'SOCerr_UDDS','SOCerr_HWFET','SOCerr_US06'}}),[],2);
% % Results.TotalViol      = Results.Viol_UDDS + Results.Viol_HWFET + Results.Viol_US06;
% % 
% % % ---------- 7. Lưu kết quả ----------
% % save('DP_Tuning_Results_Simple.mat','Results');
% % writetable(Results,'DP_Tuning_Results_Simple.xlsx');
% % 
% % fprintf('Đã lưu file DP_Tuning_Results_Simple.xlsx\n');
% % 
% % %% ============================================================
% % %  Subfunction: chạy DP cho 1 chu trình với 1 bộ tham số
% % % ============================================================
% % function out = run_dp_single_cycle(raw, cycle_name, ...
% %             Veh, Batt_Map_DP, FC_Map_DP, ...
% %             Alpha, Gamma, Penalty, ...
% %             SOC_target, SOC_min, SOC_max, ...
% %             N_soc, P_fc_max, N_pfc)
% % 
% %     % ---- Chu trình ----
% %     Cycle.time  = raw(:,1);
% %     Cycle.v     = raw(:,2);
% %     Cycle.grade = raw(:,3);
% % 
% %     Cycle.dt = [diff(Cycle.time); Cycle.time(end)-Cycle.time(end-1)];
% %     Cycle.dt(Cycle.dt <= 0) = 1;
% % 
% %     a_raw       = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
% %     Cycle.a     = smoothdata(a_raw,'movmean',5);
% %     Cycle.N     = length(Cycle.time);
% % 
% %     % ---- DP struct ----
% %     DP.SOC_min  = SOC_min;
% %     DP.SOC_max  = SOC_max;
% %     DP.N_soc    = N_soc;
% %     DP.SOC_grid = linspace(SOC_min, SOC_max, N_soc);
% % 
% %     DP.P_fc_min = 0;
% %     DP.P_fc_max = P_fc_max;
% %     DP.N_pfc    = N_pfc;
% %     DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);
% % 
% %     DP.SOC_target   = SOC_target;
% %     DP.w_soc_final  = Alpha;
% %     DP.w_batt_power = Gamma;
% % 
% %     N  = Cycle.N;
% %     dt = Cycle.dt;
% % 
% %     % ---- Backward DP ----
% %     Cost_Map   = Inf(DP.N_soc, N);
% %     Policy_Map = zeros(DP.N_soc, N);
% % 
% %     for i = 1:DP.N_soc
% %         s = DP.SOC_grid(i);
% %         Cost_Map(i,N) = DP.w_soc_final * (s - DP.SOC_target)^2;
% %     end
% % 
% %     for k = N-1:-1:1
% %         v_k  = Cycle.v(k);
% %         a_k  = Cycle.a(k);
% %         g_k  = Cycle.grade(k);
% %         dt_k = dt(k);
% % 
% %         SOC_mat = repmat(DP.SOC_grid',1,DP.N_pfc);
% %         Pfc_mat = repmat(DP.P_fc_grid,DP.N_soc,1);
% % 
% %         [SOC_next, Fuel, ~, P_batt, Is_V] = Func_plant_model_DP( ...
% %             SOC_mat, Pfc_mat, v_k, a_k, g_k, Veh, dt_k);
% % 
% %         Fuel_step = Fuel * dt_k;
% %         Batt_cost = DP.w_batt_power * abs(P_batt);
% %         Cost_inst = Fuel_step + Batt_cost;
% % 
% %         % Vi phạm SOC range
% %         idx_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
% %         Is_V = Is_V | idx_out;
% % 
% %         Cost_inst(Is_V) = Penalty;
% % 
% %         % Cost tương lai
% %         Cost_fut = interp1(DP.SOC_grid, Cost_Map(:,k+1), SOC_next, 'linear','extrap');
% % 
% %         Cost_tot = Cost_inst + Cost_fut;
% % 
% %         [min_cost, best_idx] = min(Cost_tot,[],2);
% %         Cost_Map(:,k)   = min_cost;
% %         Policy_Map(:,k) = best_idx;
% %     end
% % 
% %     % ---- Forward check ----
% %     SOC = zeros(N,1);
% %     SOC(1) = SOC_target;
% %     Fuel_traj = zeros(N,1);
% %     Viol_traj = false(N,1);
% % 
% %     for k = 1:N-1
% %         v_k  = Cycle.v(k);
% %         a_k  = Cycle.a(k);
% %         g_k  = Cycle.grade(k);
% %         dt_k = dt(k);
% % 
% %         [~, idx_soc] = min(abs(DP.SOC_grid - SOC(k)));
% %         idx_pfc = Policy_Map(idx_soc,k);
% %         P_fc_cmd = DP.P_fc_grid(idx_pfc);
% % 
% %         [soc_next, fuel, ~, ~, is_vio] = Func_plant_model_DP( ...
% %             SOC(k), P_fc_cmd, v_k, a_k, g_k, Veh, dt_k);
% % 
% %         SOC(k+1)     = soc_next;
% %         Fuel_traj(k) = fuel * dt_k;
% %         Viol_traj(k) = is_vio || (soc_next < SOC_min) || (soc_next > SOC_max);
% %     end
% % 
% %     Total_Fuel_g  = sum(Fuel_traj);
% %     Dist_km       = sum(Cycle.v .* dt)/1000;
% %     Fuel_kg100    = (Total_Fuel_g/1000) / (Dist_km/100);
% %     SOC_end       = SOC(end);
% %     SOC_err       = (SOC_end - SOC_target)*100;      % [%]
% %     Violations    = sum(Viol_traj);
% % 
% %     out.Fuel_kg100 = Fuel_kg100;
% %     out.SOC_end    = SOC_end*100;   % %
% %     out.SOC_err    = SOC_err;       % %
% %     out.Violations = Violations;
% % end
% 
% %% ============================================================
% %   DP_AutoTune_Simple.m  (WITH LOGS)
% %   Tuning Alpha, Gamma, Penalty trên UDDS + HWFET + US06
% % =============================================================
% 
% clear; clc;
% 
% fprintf('\n=== BẮT ĐẦU AUTO TUNING DP ===\n');
% 
% % ---------- 1. Load map & vehicle ----------
% load('Map_FC.mat');      
% load('Map_Batt.mat');    
% load('Veh.mat');         
% 
% Veh = Veh_DP;
% 
% % ---------- 2. Load driving cycles ----------
% load("DC_UDDS.mat");
% load("DC_HWFET.mat");
% load("DC_US06.mat");
% 
% CycleNames = {'UDDS','HWFET','US06'};
% CycleData  = {DC_UDDS, DC_HWFET, DC_US06};
% 
% % ---------- 3. Hyperparameter grids ----------
% Alpha_list   = [1e4 3e4 5e4];
% Gamma_list   = [3e-5 1e-4];
% Penalty_list = [1e6];
% 
% % DP grid
% SOC_min  = 0.4; SOC_max = 0.8; N_soc = 81;
% P_fc_max = 113000; N_pfc = 41;
% SOC_target = 0.6;
% 
% % ---------- 4. Lập danh sách job ----------
% Jobs = struct();
% idx = 0;
% for ia = 1:length(Alpha_list)
%     for ig = 1:length(Gamma_list)
%         for ip = 1:length(Penalty_list)
%             idx = idx + 1;
%             Jobs(idx).Alpha   = Alpha_list(ia);
%             Jobs(idx).Gamma   = Gamma_list(ig);
%             Jobs(idx).Penalty = Penalty_list(ip);
%         end
%     end
% end
% N_jobs = idx;
% fprintf('\n=== Lập %d bộ tham số ===\n', N_jobs);
% 
% ResultsCell = cell(N_jobs,1);
% 
% % ---------- 5. Chạy song song ----------
% tic;
% parfor j = 1:N_jobs
% 
%     Alpha   = Jobs(j).Alpha;
%     Gamma   = Jobs(j).Gamma;
%     Penalty = Jobs(j).Penalty;
% 
%     fprintf('[JOB %d/%d] Alpha=%.0f | Gamma=%.1e | Penalty=%.1e\n', ...
%             j, N_jobs, Alpha, Gamma, Penalty);
% 
%     % Lưu kết quả 3 chu trình
%     Fuel_kg100 = zeros(1,3);
%     SOC_end    = zeros(1,3);
%     SOC_err    = zeros(1,3);
%     Violations = zeros(1,3);
% 
%     % ======== chạy 3 chu trình ========
%     for ic = 1:3
%         raw = CycleData{ic};
%         cycName = CycleNames{ic};
% 
%         fprintf('\t[JOB %d] -> Bắt đầu Cycle: %s\n', j, cycName);
% 
%         out = run_dp_single_cycle(raw, cycName, ...
%                 Veh, Batt_Map_DP, FC_Map_DP, ...
%                 Alpha, Gamma, Penalty, ...
%                 SOC_target, SOC_min, SOC_max, ...
%                 N_soc, P_fc_max, N_pfc);
% 
%         fprintf('\t[JOB %d] -> Cycle %s DONE: Fuel=%.3f kg/100km | SOC_end=%.1f%% | Viol=%d\n', ...
%                 j, cycName, out.Fuel_kg100, out.SOC_end, out.Violations);
% 
%         Fuel_kg100(ic) = out.Fuel_kg100;
%         SOC_end(ic)    = out.SOC_end;
%         SOC_err(ic)    = out.SOC_err;
%         Violations(ic) = out.Violations;
%     end
% 
%     % Ghi kết quả
%     ResultsCell{j} = {Alpha, Gamma, Penalty, ...
%         Fuel_kg100(1), Fuel_kg100(2), Fuel_kg100(3), ...
%         SOC_end(1), SOC_end(2), SOC_end(3), ...
%         SOC_err(1), SOC_err(2), SOC_err(3), ...
%         Violations(1), Violations(2), Violations(3)};
% end
% 
% TotalTime = toc;
% fprintf('\n=== AUTO TUNING HOÀN TẤT (%.1f s) ===\n', TotalTime);
% 
% % ---------- 6. Gom thành bảng ----------
% Results = cell2table(vertcat(ResultsCell{:}), ...
%     'VariableNames', { ...
%       'Alpha','Gamma','Penalty', ...
%       'Fuel_UDDS','Fuel_HWFET','Fuel_US06', ...
%       'SOCend_UDDS','SOCend_HWFET','SOCend_US06', ...
%       'SOCerr_UDDS','SOCerr_HWFET','SOCerr_US06', ...
%       'Viol_UDDS','Viol_HWFET','Viol_US06' });
% 
% Results.MeanFuel_kg100 = mean(Results{:,{'Fuel_UDDS','Fuel_HWFET','Fuel_US06'}},2);
% Results.MaxSOCerr_pct  = max(abs(Results{:,{'SOCerr_UDDS','SOCerr_HWFET','SOCerr_US06'}}),[],2);
% Results.TotalViol      = Results.Viol_UDDS + Results.Viol_HWFET + Results.Viol_US06;
% 
% save('DP_Tuning_Results_Simple.mat','Results');
% writetable(Results,'DP_Tuning_Results_Simple.xlsx');
% 
% fprintf('\n=== Đã lưu file DP_Tuning_Results_Simple.xlsx ===\n');
% 
% %% ============================================================
% %  Subfunction: chạy DP cho 1 chu trình với 1 bộ tham số
% % ============================================================
% function out = run_dp_single_cycle(raw, cycle_name, ...
%             Veh, Batt_Map_DP, FC_Map_DP, ...
%             Alpha, Gamma, Penalty, ...
%             SOC_target, SOC_min, SOC_max, ...
%             N_soc, P_fc_max, N_pfc)
% 
%     fprintf('\t   [+] Chu trình %s: Xử lý dữ liệu...\n', cycle_name);
% 
%     % ---- Chu trình ----
%     Cycle.time  = raw(:,1);
%     Cycle.v     = raw(:,2);
%     Cycle.grade = raw(:,3);
% 
%     Cycle.dt = [diff(Cycle.time); Cycle.time(end)-Cycle.time(end-1)];
%     Cycle.dt(Cycle.dt <= 0) = 1;
% 
%     a_raw       = [diff(Cycle.v)./Cycle.dt(1:end-1); 0];
%     Cycle.a     = smoothdata(a_raw,'movmean',5);
%     Cycle.N     = length(Cycle.time);
% 
%     fprintf('\t   [+] Chu trình %s: N=%d bước\n', cycle_name, Cycle.N);
% 
%     % ---- DP struct ----
%     DP.SOC_min  = SOC_min;
%     DP.SOC_max  = SOC_max;
%     DP.N_soc    = N_soc;
%     DP.SOC_grid = linspace(SOC_min, SOC_max, N_soc);
% 
%     DP.P_fc_min = 0;
%     DP.P_fc_max = P_fc_max;
%     DP.N_pfc    = N_pfc;
%     DP.P_fc_grid = linspace(DP.P_fc_min, DP.P_fc_max, DP.N_pfc);
% 
%     DP.SOC_target   = SOC_target;
%     DP.w_soc_final  = Alpha;
%     DP.w_batt_power = Gamma;
% 
%     N  = Cycle.N;
%     dt = Cycle.dt;
% 
%     %% ======================
%     %     BACKWARD DP
%     % ======================
%     fprintf('\t   [+] Backward DP bắt đầu...\n');
% 
%     Cost_Map   = Inf(DP.N_soc, N);
%     Policy_Map = zeros(DP.N_soc, N);
% 
%     % terminal cost
%     for i = 1:DP.N_soc
%         s = DP.SOC_grid(i);
%         Cost_Map(i,N) = DP.w_soc_final * (s - DP.SOC_target)^2;
%     end
% 
%     for k = N-1:-1:1
% 
%         % if mod(k,500)==0
%         %     fprintf('\t     Backward step k=%d/%d (cycle %s)\n', k, N, cycle_name);
%         % end
% 
%         v_k  = Cycle.v(k);
%         a_k  = Cycle.a(k);
%         g_k  = Cycle.grade(k);
%         dt_k = dt(k);
% 
%         SOC_mat = repmat(DP.SOC_grid',1,DP.N_pfc);
%         Pfc_mat = repmat(DP.P_fc_grid,DP.N_soc,1);
% 
%         [SOC_next, Fuel, ~, P_batt, Is_V] = New_Func_plant_model_DP( ...
%             SOC_mat, Pfc_mat, v_k, a_k, g_k, Veh, dt_k);
% 
%         Fuel_step = Fuel * dt_k;
%         Batt_cost = DP.w_batt_power * abs(P_batt);
%         Cost_inst = Fuel_step + Batt_cost;
% 
%         idx_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
%         Is_V = Is_V | idx_out;
% 
%         Cost_inst(Is_V) = Penalty;
% 
%         Cost_fut = interp1(DP.SOC_grid, Cost_Map(:,k+1), SOC_next, 'linear','extrap');
% 
%         Cost_tot = Cost_inst + Cost_fut;
% 
%         [min_cost, best_idx] = min(Cost_tot,[],2);
%         Cost_Map(:,k)   = min_cost;
%         Policy_Map(:,k) = best_idx;
%     end
% 
%     fprintf('\t   [+] Backward DP xong.\n');
% 
%     %% ======================
%     %     FORWARD CHECK
%     % ======================
%     fprintf('\t   [+] Forward check...\n');
% 
%     SOC     = zeros(N,1);
%     SOC(1)  = SOC_target;
%     Fuel_traj = zeros(N,1);
%     Viol_traj = false(N,1);
% 
%     for k = 1:N-1
%         % if mod(k,800)==0
%         %     fprintf('\t     Forward step k=%d/%d (%s)\n', k, N, cycle_name);
%         % end
% 
%         v_k  = Cycle.v(k);
%         a_k  = Cycle.a(k);
%         g_k  = Cycle.grade(k);
%         dt_k = dt(k);
% 
%         [~, idx_soc] = min(abs(DP.SOC_grid - SOC(k)));
%         idx_pfc = Policy_Map(idx_soc,k);
%         P_fc_cmd = DP.P_fc_grid(idx_pfc);
% 
%         [soc_next, fuel, ~, ~, is_vio] = New_Func_plant_model_DP( ...
%             SOC(k), P_fc_cmd, v_k, a_k, g_k, Veh, dt_k);
% 
%         SOC(k+1)     = soc_next;
%         Fuel_traj(k) = fuel * dt_k;
%         Viol_traj(k) = is_vio || soc_next < SOC_min || soc_next > SOC_max;
%     end
% 
%     Total_Fuel_g  = sum(Fuel_traj);
%     Dist_km       = sum(Cycle.v .* dt)/1000;
%     Fuel_kg100    = (Total_Fuel_g/1000) / (Dist_km/100);
%     SOC_end       = SOC(end);
%     SOC_err       = (SOC_end - SOC_target)*100;
%     Violations    = sum(Viol_traj);
% 
%     fprintf('\t   [+] DONE %s | Fuel=%.3f | SOC_end=%.1f%% | Viol=%d\n', ...
%             cycle_name, Fuel_kg100, SOC_end*100, Violations);
% 
%     out.Fuel_kg100 = Fuel_kg100;
%     out.SOC_end    = SOC_end*100;
%     out.SOC_err    = SOC_err;
%     out.Violations = Violations;
% end

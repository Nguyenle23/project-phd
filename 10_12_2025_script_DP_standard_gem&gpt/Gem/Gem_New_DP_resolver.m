% %% === RUN_DP_SOLVER.m : Giải thuật Quy hoạch động ===
% % Yêu cầu: Phải chạy dp_setup.m trước!
% load('dp_data_ready.mat'); 
% 
% % 1. Khởi tạo Ma trận Cost và Ma trận Policy (Lưu kết quả)
% % Cost_Map: Lưu chi phí tối thiểu từ thời điểm t đến hết hành trình tại mỗi mức SOC
% % Policy_Map: Lưu chỉ số (index) của P_fc tối ưu tại mỗi điểm
% Cost_Map   = Inf(DP.N_soc, Cycle.N); 
% Policy_Map = zeros(DP.N_soc, Cycle.N);
% 
% % 2. Điều kiện biên tại thời điểm cuối cùng (t = N)
% % Mục tiêu: SOC cuối cùng phải quay về giá trị ban đầu (ví dụ 0.6)
% % Phạt nặng nếu SOC cuối khác 0.6
% SOC_target = 0.6;
% Cost_Map(:, Cycle.N) = DP.Alpha * (DP.SOC_grid - SOC_target).^2;
% 
% fprintf('Đang chạy DP Backward... (Đây là bước lâu nhất)\n');
% tic; % Bắt đầu đếm giờ
% 
% % 3. VÒNG LẶP NGƯỢC (BACKWARD LOOP)
% for k = (Cycle.N - 1) : -1 : 1
% 
%     % Lấy thông tin vận tốc, gia tốc tại bước k
%     v_k = Cycle.v(k);
%     a_k = Cycle.a(k);
%     gr_k = Cycle.grade(k);
%     dt   = 1; % Step time 1s
% 
%     % --- VECTORIZATION (Tính toán song song cho nhanh) ---
%     % Tạo lưới tổ hợp: Dòng là SOC_grid, Cột là P_fc_grid
%     % Repmat để tạo ma trận kích thước [N_soc x N_pfc]
%     SOC_curr_mat = repmat(DP.SOC_grid', 1, DP.N_pfc); % Trạng thái hiện tại
%     P_fc_mat     = repmat(DP.P_fc_grid, DP.N_soc, 1); % Các hành động thử
% 
%     % % Gọi hàm vật lý (f_plant_model) cho cả ma trận lớn
%     % % Kết quả trả về cũng là ma trận [N_soc x N_pfc]
%     % [SOC_next_mat, Fuel_flow_mat, I_batt_mat, ~] = Func_plant_model(...
%     %     SOC_curr_mat, P_fc_mat, v_k, a_k, gr_k, Veh_DP, dt);
%     % 
%     % % --- TÍNH CHI PHÍ (COST CALCULATION) ---
%     % % 1. Cost nhiên liệu (Instant Cost)
%     % Cost_instant = Fuel_flow_mat * dt; 
%     % 
%     % % 2. Cost tương lai (Cost-to-Go) - Nội suy từ bước k+1
%     % % SOC_next_mat chứa các giá trị SOC lẻ, cần tra xem ở bước k+1, 
%     % % các mức SOC này có cost là bao nhiêu.
%     % % Dùng interp1 cho từng cột (hơi chậm) hoặc dùng linear indexing (nhanh hơn).
%     % % Ở đây dùng interp1 tuyến tính đơn giản:
%     % Cost_future = interp1(DP.SOC_grid, Cost_Map(:, k+1), SOC_next_mat, 'linear', 'extrap');
%     % 
%     % % 3. Tổng Cost
%     % Cost_total = Cost_instant + Cost_future;
%     % 
%     % % 4. XỬ LÝ RÀNG BUỘC (Constraints)
%     % % Nếu SOC_next văng ra khỏi lưới [0.4 - 0.8] -> Phạt Vô cùng
%     % idx_out = (SOC_next_mat < DP.SOC_min) | (SOC_next_mat > DP.SOC_max);
%     % Cost_total(idx_out) = Inf;
%     % 
%     % % Nếu I_batt quá lớn (do f_plant_model trả về 10000) -> Cost đã tự lớn do Fuel ảo hoặc phải phạt thêm
%     % % (Trong f_plant_model ta chưa gán Fuel=Inf, nên ở đây cần chặn)
%     % idx_violation = I_batt_mat >= 9999; % Dấu hiệu vi phạm từ f_plant_model
%     % Cost_total(idx_violation) = Inf;
% 
%     % Gọi hàm vật lý
%     [SOC_next_mat, Fuel_flow_mat, I_batt_mat, Is_Violated_Mat] = Func_plant_model(...
%         SOC_curr_mat, P_fc_mat, v_k, a_k, gr_k, Veh_DP, dt);
% 
%     % 1. Cost nhiên liệu
%     Cost_instant = Fuel_flow_mat * dt; 
% 
%     % 2. Cost tương lai (Cost-to-Go)
%     Cost_future = interp1(DP.SOC_grid, Cost_Map(:, k+1), SOC_next_mat, 'linear', 'extrap');
% 
%     % 3. Tổng Cost
%     Cost_total = Cost_instant + Cost_future;
% 
%     % 4. XỬ LÝ RÀNG BUỘC (Constraints)
%     % SOC ra khỏi lưới cho phép
%     idx_soc_out = (SOC_next_mat < DP.SOC_min) | (SOC_next_mat > DP.SOC_max);
% 
%     % PHẠT: Nếu Vi phạm Vật lý HOẶC Vi phạm SOC -> Cost = Inf
%     idx_bad = Is_Violated_Mat | idx_soc_out;
%     Cost_total(idx_bad) = Inf;
% 
%     % --- TỐI ƯU HÓA (MINIMIZATION) ---
%     % Tìm min theo từng hàng (tức là với mỗi mức SOC, chọn P_fc tốt nhất)
%     [min_cost, best_idx] = min(Cost_total, [], 2); % 2 là theo chiều ngang
% 
%     % Lưu kết quả vào bảng
%     Cost_Map(:, k)   = min_cost;
%     Policy_Map(:, k) = best_idx; % Chỉ lưu chỉ số index của P_fc
% 
%     % Hiển thị tiến độ (cứ 100 bước báo 1 lần)
%     if mod(k, 100) == 0
%         fprintf('Đã tính xong bước %d...\n', k);
%     end
% end
% 
% RunTime = toc;
% fprintf('Hoàn thành DP sau %.2f giây.\n', RunTime);
% save('dp_result.mat', 'Cost_Map', 'Policy_Map', 'DP', 'Cycle');


%% === DP_Solve_Mirai.m ===
clear; clc;
load('DP_Config_Mirai.mat');   % DP, Cycle, Veh, Batt_Map_DP, FC_Map_DP

N  = Cycle.N;
dt = Cycle.dt;                 % vector dt

% Chuẩn bị map cost & policy
Cost_Map   = Inf(DP.N_soc, N);
Policy_Map = zeros(DP.N_soc, N);

% Terminal cost: phạt lệch SOC cuối
for i = 1:DP.N_soc
    SOC_i = DP.SOC_grid(i);
    Cost_Map(i,N) = DP.w_soc_final * (SOC_i - DP.SOC_target)^2;
end

% min(P_fc_mat(:)), max(P_fc_mat(:))
% min(Veh_DP.Map_FC.P_fc_W), max(Veh_DP.Map_FC.P_fc_W)

fprintf('--- Bắt đầu DP backward trên %s ---\n', cycle_name);

for k = N-1:-1:1
    v_k     = Cycle.v(k);
    a_k     = Cycle.a(k);
    grade_k = Cycle.grade(k);
    dt_k    = dt(k);

    % Lưới SOC x P_fc
    SOC_mat = repmat(DP.SOC_grid', 1, DP.N_pfc);    % [N_soc x N_pfc]
    P_fc_mat = repmat(DP.P_fc_grid, DP.N_soc, 1);   % [N_soc x N_pfc]

    % Vật lý
    [SOC_next, Fuel_flow, ~, P_batt, Is_Viol] = Func_plant_model( ...
        SOC_mat, P_fc_mat, v_k, a_k, grade_k, Veh, dt_k);

    % Stage cost:
    % 1) Fuel cost (g -> g per step)
    Fuel_step = Fuel_flow .* dt_k;

    % 2) Battery usage penalty
    Batt_cost = DP.w_batt_power * abs(P_batt);   % [kg-like cost]

    % 3) SOC step penalty (optional)
    if DP.w_soc_step ~= 0
        SOC_cost = DP.w_soc_step * (SOC_next - DP.SOC_target).^2;
    else
        SOC_cost = 0;
    end

    Cost_inst = Fuel_step + Batt_cost + SOC_cost;

    % Ràng buộc SOC
    idx_out = (SOC_next < DP.SOC_min) | (SOC_next > DP.SOC_max);
    Cost_inst(idx_out)   = Inf;
    Is_Viol(idx_out)     = true;

    % Ràng buộc vật lý
    Cost_inst(Is_Viol)   = Inf;

    % Cost tương lai
    Cost_fut = interp1(DP.SOC_grid, Cost_Map(:,k+1), SOC_next, 'linear','extrap');

    % Tổng cost
    Cost_tot = Cost_inst + Cost_fut;

    % Min theo từng SOC_i
    [min_cost, best_idx] = min(Cost_tot, [], 2);
    Cost_Map(:,k)   = min_cost;
    Policy_Map(:,k) = best_idx;

    if mod(k, 100) == 0
        fprintf('  Đã xử lý bước k = %d/%d\n', k, N-1);
    end
end

fprintf('--- DP backward hoàn tất ---\n');

%% FORWARD SIMULATION VỚI POLICY TỐI ƯU

SOC_traj    = zeros(N,1);
P_fc_traj   = zeros(N,1);
P_batt_traj = zeros(N,1);
Fuel_traj   = zeros(N,1);
Viol_traj   = false(N,1);

SOC_traj(1) = DP.SOC_target;

for k = 1:N-1
    v_k     = Cycle.v(k);
    a_k     = Cycle.a(k);
    grade_k = Cycle.grade(k);
    dt_k    = dt(k);

    % Chọn SOC node gần nhất
    [~, idx_soc] = min(abs(DP.SOC_grid - SOC_traj(k)));

    % Lấy index action tối ưu
    idx_pfc = Policy_Map(idx_soc, k);
    P_fc_cmd = DP.P_fc_grid(idx_pfc);

    % Vật lý
    [soc_next, fuel_flow, ~, P_batt, is_vio] = Func_plant_model( ...
        SOC_traj(k), P_fc_cmd, v_k, a_k, grade_k, Veh, dt_k);

    SOC_traj(k+1)  = soc_next;
    P_fc_traj(k)   = P_fc_cmd;
    P_batt_traj(k) = P_batt;
    Fuel_traj(k)   = fuel_flow * dt_k;
    Viol_traj(k)   = is_vio;
end

Total_Fuel_g = sum(Fuel_traj);
Dist_km      = sum(Cycle.v .* dt)/1000;
Fuel_kg_100km = (Total_Fuel_g/1000) / (Dist_km/100);

fprintf('\n=== KẾT QUẢ DP – %s ===\n', cycle_name);
fprintf('SOC đầu:  %.2f %%\n', SOC_traj(1)*100);
fprintf('SOC cuối: %.2f %%\n', SOC_traj(end)*100);
fprintf('H2 tiêu thụ: %.2f g (%.3f kg/100km)\n', Total_Fuel_g, Fuel_kg_100km);
fprintf('Số bước vi phạm: %d\n', sum(Viol_traj));

save(['DP_Result_' cycle_name '.mat'], ...
    'SOC_traj','P_fc_traj','P_batt_traj','Fuel_traj','Viol_traj', ...
    'DP','Cycle','Veh','Total_Fuel_g','Fuel_kg_100km');

%% PLOT
t = Cycle.time;

figure('Name', ['DP Result - ' cycle_name], 'Color','w','Position',[100 100 1000 600]);

subplot(3,1,1);
plot(t, Cycle.v*3.6, 'k','LineWidth',1.5); grid on;
ylabel('v [km/h]'); title(['Drive Cycle: ' cycle_name]);

subplot(3,1,2);
plot(t, P_fc_traj/1000, 'r', t, P_batt_traj/1000, 'b'); grid on;
ylabel('Power [kW]');
legend('P_{fc}','P_{batt}');

subplot(3,1,3);
plot(t, SOC_traj*100, 'm','LineWidth',1.5); grid on;
yline(DP.SOC_target*100,'--k','Target');
ylabel('SOC [%]'); xlabel('Time [s]');
title(sprintf('SOC Trajectory (End: %.1f %%)', SOC_traj(end)*100));

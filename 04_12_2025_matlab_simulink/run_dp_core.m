function [P_fc_map_kW, P_load_axis_kW, SOC_axis_map, DP_Results] = run_dp_core(P_load_input, alpha, beta, SOC_target, fc_penalty_cost)
% RUN_DP_CORE_FUNCTION - Hàm lõi chạy DP và tạo Map điều khiển
%
% INPUTS:
%   P_load_input    : Vector hoặc Timeseries công suất tải [kW]
%   alpha           : Hệ số phạt điểm cuối (Terminal Cost)
%   beta            : Hệ số phạt lệch SOC (Running Cost)
%   SOC_target      : SOC mục tiêu (0.60, 0.65, ...)
%   fc_penalty_cost : Chi phí phạt vi phạm ràng buộc FC
%
% OUTPUTS:
%   P_fc_map_kW     : Ma trận bảng tra công suất FC [kW] (cho Simulink)
%   P_load_axis_kW  : Trục hoành bảng tra (Load) [kW]
%   SOC_axis_map    : Trục tung bảng tra (SOC) [-]
%   DP_Results      : Struct chứa kết quả chi tiết (SOC_sim, P_fc_opt, H2_total...)

    %% ================== 0. CẤU HÌNH CỐ ĐỊNH (HARDWARE CONFIG) ==================
    
    % ---------- Cấu hình mô phỏng ----------
    dt_DP   = 1;          % [s]
    % T_final sẽ tự động lấy theo chiều dài dữ liệu đầu vào
    
    % ---------- Tham số Battery (96s4p - NCR20700B) ----------
    Q_cell_Ah       = 4.0;    
    n_series        = 96;
    n_parallel      = 4;
    I_max_discharge = 80;     % [A]
    I_max_charge    = -40;    % [A]
    
    % Load dữ liệu bảng tra Pin (Giả sử biến Batt đã có trong Workspace hoặc load file mat)
    % Để hàm hoạt động độc lập, tốt nhất là truyền Batt vào hoặc load file dữ liệu tại đây.
    % Ở đây tôi giả định biến toàn cục 'Batt' đã tồn tại trong base workspace.
    try
        Batt = evalin('base', 'Batt'); 
    catch
        error('Lỗi: Biến cấu trúc "Batt" không tìm thấy trong Workspace.');
    end
    
    SOC_axis = Batt.soc_sorted_NCR20700B;
    Voc_data = Batt.voltage_sorted_NCR20700B;
    Rint_data = 0.03 * ones(size(SOC_axis)); % [Ohm]
    
    battParam = struct( ...
        'SOC_axis',       SOC_axis, ...
        'Voc_data',       Voc_data, ...
        'Rint_data',      Rint_data, ...
        'Q_cell_Ah',      Q_cell_Ah, ...
        'n_series',       n_series, ...
        'n_parallel',     n_parallel, ...
        'I_max_discharge',I_max_discharge, ...
        'I_max_charge',   I_max_charge);
        
    % ---------- Tham số Fuel Cell ----------
    N_fc_cell       = 370;
    V_source        = 315;        
    R_total         = 0.11;      
    I_fc_max        = 600;        
    fuel_coeff      = (N_fc_cell * 2.016) / (2 * 96485);  
    
    fcParam = struct( ...
        'V_source',        V_source, ...
        'R_total',         R_total, ...
        'I_fc_max',        I_fc_max, ...
        'fuel_coeff',      fuel_coeff, ...
        'penalty_cost',    fc_penalty_cost); % Nhận từ input hàm
        
    % ---------- Lưới SOC & Điều khiển ----------
    SOC_min = 0.3; % 0.25 0.59 0.50 0.3 0.56
    SOC_max = 0.8; % 0.75 0.62 0.75 0.8 0.65
    Ns = 61; 
    SOC_grid = linspace(SOC_min, SOC_max, Ns);
    
    P_fc_min = 0;
    P_fc_max = 114000;      % [W]
    Nu = 51; 
    P_fc_grid = linspace(P_fc_min, P_fc_max, Nu);

    %% ================== 1. XỬ LÝ DỮ LIỆU ĐẦU VÀO ==================
    % if isa(P_load_input, 'timeseries')
    %     raw_time  = P_load_input.Time;
    %     raw_power = P_load_input.Data;
    % elseif size(P_load_input, 2) >= 2
    %     raw_time  = P_load_input(:,1);
    %     raw_power = P_load_input(:,2);
    % else
    %     % Trường hợp chỉ đưa vào vector công suất, tự tạo time
    %     raw_power = P_load_input;
    %     raw_time = 0:(length(raw_power)-1);
    % end
    % 
    % T_final_actual = floor(raw_time(end));
    % time_DP = 0:dt_DP:T_final_actual;
    % 
    % P_req_DP = zeros(1, length(time_DP));
    % for k = 1:length(time_DP)-1
    %     idx = raw_time >= time_DP(k) & raw_time < time_DP(k+1);
    %     if any(idx)
    %         P_req_DP(k) = mean(raw_power(idx));
    %     else
    %         P_req_DP(k) = 0;
    %     end
    % end
    % P_req_DP(end) = raw_power(end);
    % 
    % P_req = P_req_DP * 1000;   % kW -> W
    % N = length(P_req);
    % dt = dt_DP;

    % 1. Lấy dữ liệu thô
    if isa(P_load_input, 'timeseries')
        raw_power = P_load_input.Data;
    elseif size(P_load_input, 2) >= 2
        raw_power = P_load_input(:,2);
    else
        raw_power = P_load_input;
    end
    
    % Đảm bảo là vector cột
    raw_power = raw_power(:); 
    
    % 2. Downsample (Giảm mẫu) từ 1 triệu điểm xuống N điểm
    Total_Time = 1000; % [s] Thời gian chu trình
    dt_DP      = 1;    % [s] Bước nhảy DP
    
    N_DP = floor(Total_Time / dt_DP); 
    
    % Tính số lượng điểm dữ liệu gốc tương ứng với 1 giây
    points_per_sec = floor(length(raw_power) / N_DP);
    
    % Cắt bớt phần lẻ
    len_trim = N_DP * points_per_sec;
    raw_power_trim = raw_power(1:len_trim);
    
    % Tính trung bình siêu tốc (Vector hóa)
    P_req_DP = mean(reshape(raw_power_trim, points_per_sec, N_DP), 1);
    
    % Thêm điểm cuối cùng & Đổi đơn vị
    P_req = [P_req_DP, P_req_DP(end)]; 
    P_req = P_req * 1000; % kW -> W
    
    % Cập nhật biến đếm
    N  = length(P_req);
    dt = dt_DP;
    
    % [QUAN TRỌNG] Tái tạo lại biến time_DP để dùng cho phần sau
    time_DP = (0 : N-1) * dt; 
    
    % In ra để kiểm tra
    fprintf('   [Data Prep] Đã nén %d điểm gốc thành %d điểm DP.\n', length(raw_power), N);

    %% ================== 2. QUY HOẠCH ĐỘNG (DP) ==================
    
    % --- 2.1 Khởi tạo Ma trận Chi phí ---
    J_cost = inf(Ns, N+1);
    for i = 1:Ns
        J_cost(i, N+1) = alpha * (SOC_grid(i) - SOC_target)^2;
    end
    Opt_Control_Idx = ones(Ns, N);
    
    % --- 2.2 Backward DP ---
    % fprintf('   [DP] Đang tính ngược...\n');
    for k = N:-1:1
        % In ra tiến độ mỗi 100 bước để biết DP có đang chạy không
        if mod(k, 100) == 0, fprintf('DP Step: %d\n', k); end
        
        P_demand_k = P_req(k);
        
        % Tính P_aux ước lượng
        if P_demand_k > 0
            P_aux_val = 1500 + (0.015 * P_demand_k); 
        else
            P_aux_val = 1000; 
        end
        P_total_demand_k = P_demand_k + P_aux_val;
        
        for i = 1:Ns
            soc_now = SOC_grid(i);
            
            P_fc_candidates = P_fc_grid;
            P_batt_candidates = P_total_demand_k - P_fc_candidates;
            
            soc_next_vec = NaN(1,Nu);
            fuel_cost_vec = NaN(1,Nu);
            
            for j = 1:Nu
                [s_next, ~] = calc_battery_next(soc_now, P_batt_candidates(j), dt, battParam);
                soc_next_vec(j) = s_next;
                fuel_cost_vec(j) = calc_fc_cost(P_fc_candidates(j), fcParam);
            end
            
            valid = ~isnan(soc_next_vec) & soc_next_vec>=SOC_min & soc_next_vec<=SOC_max;
            total_cost = inf(1,Nu);
            
            if any(valid)
                cost_future = interp1(SOC_grid, J_cost(:,k+1), soc_next_vec(valid), 'linear');
                
                soc_dev = soc_next_vec(valid) - SOC_target;
                soc_penalty = beta * (soc_dev.^2);
                
                total_cost(valid) = fuel_cost_vec(valid) + cost_future + soc_penalty;
                
                [J_cost(i,k), min_idx] = min(total_cost);
                Opt_Control_Idx(i,k) = min_idx;
            else
                J_cost(i,k) = inf;
                Opt_Control_Idx(i,k) = Nu; % Default to Max Power if stuck
            end
        end
    end
    
    % --- 2.3 Forward DP ---
    % fprintf('   [DP] Đang truy vết xuôi...\n');
    SOC_sim = zeros(1, N+1);
    P_fc_opt = zeros(1, N);
    SOC_sim(1) = SOC_target; % Bắt đầu tại Target (hoặc sửa thành 0.60 nếu muốn cố định)
    
    for k = 1:N
        u_idx_raw = interp1(SOC_grid, Opt_Control_Idx(:,k), SOC_sim(k), 'nearest','extrap');
        u_idx = max(1, min(Nu, round(u_idx_raw)));
        
        if P_req(k) > 0
            P_aux_k = 1500 + (0.015 * P_req(k));
        else
            P_aux_k = 1000;
        end
        
        P_fc_opt(k) = P_fc_grid(u_idx);
        P_batt_k = (P_req(k) + P_aux_k) - P_fc_opt(k);
        
        [s_next,~] = calc_battery_next(SOC_sim(k), P_batt_k, dt, battParam);
        
        if isnan(s_next)
            s_next = SOC_sim(k);
        end
        SOC_sim(k+1) = s_next;
    end
    
    % Lưu kết quả thô vào struct để debug nếu cần
    DP_Results.time = time_DP;
    DP_Results.P_req = P_req;
    DP_Results.P_fc_opt = P_fc_opt;
    DP_Results.SOC_sim = SOC_sim;

    %% ================== 3. TẠO MAP (RULE EXTRACTION) ==================
    % fprintf('   [Map] Đang trích xuất luật điều khiển...\n');
    
    % Chuẩn bị dữ liệu training
    x_data = P_req(:);
    y_data = SOC_sim(1:end-1)';
    z_data = P_fc_opt(:);
    
    valid_idx = x_data > 1000;  %100
    x_train = x_data(valid_idx);
    y_train = y_data(valid_idx);
    z_train = z_data(valid_idx);
    
    % Tạo lưới bảng tra (Output)
    P_load_axis_W = linspace(0, 120000, 61); 
    SOC_axis_map  = linspace(0.3, 0.8, 51); 
    [P_grid, S_grid] = meshgrid(P_load_axis_W, SOC_axis_map);
    
    % Xử lý trùng lặp & Nội suy
    XY_train = [x_train, y_train];
    [XY_unique, ~, idx_map] = unique(XY_train, 'rows');
    z_unique = accumarray(idx_map, z_train, [], @mean);
    
    if isempty(XY_unique)
        % Trường hợp hiếm: Không có điểm hợp lệ nào -> Map bằng 0
        P_fc_map_W = zeros(size(P_grid));
    else
        F = scatteredInterpolant(XY_unique(:,1), XY_unique(:,2), z_unique, 'linear', 'nearest');
        P_fc_map_W = F(P_grid, S_grid);
    end
    
    % Logic an toàn (Heuristic Override)
    P_fc_map_W = max(0, min(114000, P_fc_map_W));
    
    % Low SOC -> Charge
    % soc_trigger_charge = 0.60; %0.55
    soc_trigger_charge = SOC_target + 0.02; %0.55 0.05
    low_soc_idx = S_grid < soc_trigger_charge;

    K_charge = 80e3; % (W) 100e3 150e3 200e3 80e3 250e3
    charge_power = (soc_trigger_charge - S_grid(low_soc_idx)) * K_charge; % Hệ số K kéo sạc
    P_target_low = P_grid(low_soc_idx) + charge_power;
    
    P_fc_map_W(low_soc_idx) = max(P_fc_map_W(low_soc_idx), P_target_low);
    
    % High SOC -> Discharge
    high_soc_thr   = 0.70;
    discharge_k    = 0.60;          % FC ≈ 60% tải thay vì 30% 0.3

    high_soc_idx = S_grid > high_soc_thr;

    P_target_high = P_grid(high_soc_idx) * discharge_k; 
    P_fc_map_W(high_soc_idx) = min(P_fc_map_W(high_soc_idx), P_target_high);
    
    % P_fc_map_W = max(0, min(114000, P_fc_map_W));
    % Giới hạn trần (Saturation)
    P_fc_map_W = min(114000, P_fc_map_W); 
    % Giới hạn sàn (Không âm)
    P_fc_map_W = max(0, P_fc_map_W);
    
    % Chuyển đổi sang kW cho Output
    P_load_axis_kW = P_load_axis_W / 1000;
    P_fc_map_kW    = P_fc_map_W / 1000;

    % figure;
    % subplot(3,1,1); plot(DP_Results.time, DP_Results.P_req/1000); grid on; ylabel('P_{req} (kW)');
    % subplot(3,1,2); plot(DP_Results.time, DP_Results.P_fc_opt/1000); grid on; ylabel('P_{fc,opt} (kW)');
    % subplot(3,1,3); plot(DP_Results.time, DP_Results.SOC_sim(1:end-1)); grid on; ylabel('SOC');
    % 
    % figure('Name', 'Generated Control Map', 'Color', 'w');
    % scatter3(DP_Results.P_req/1000, DP_Results.SOC_sim(1:end-1)*100, DP_Results.P_fc_opt/1000, 10, DP_Results.P_fc_opt/1000, 'filled');
    % xlabel('Load Demand (kW)');
    % ylabel('SOC');
    % zlabel('FC Command (kW)');
    % title('Optimal Control Map (DP Extracted)');
    % colorbar; 
end

%% ================== LOCAL FUNCTIONS ==================
function fuel_rate_g_s = calc_fc_cost(P_fc_Watts, fc)
    delta = fc.V_source^2 - 4*fc.R_total*P_fc_Watts;
    if delta < 0
        fuel_rate_g_s = fc.penalty_cost; return;
    end
    I_fc = (fc.V_source - sqrt(delta)) / (2*fc.R_total);
    if I_fc > fc.I_fc_max
        fuel_rate_g_s = fc.penalty_cost;
    else
        fuel_rate_g_s = fc.fuel_coeff * I_fc;
    end
end

function [soc_next, P_batt_actual] = calc_battery_next(soc_curr,P_batt_Watts,dt,b)
    Voc_cell  = interp1(b.SOC_axis,b.Voc_data, soc_curr,'linear','extrap');
    Rint_cell = interp1(b.SOC_axis,b.Rint_data,soc_curr,'linear','extrap');
    Voc = Voc_cell * b.n_series;
    Rint = (Rint_cell / b.n_parallel) * b.n_series;
    delta = Voc^2 - 4*Rint*P_batt_Watts;
    if delta < 0
        soc_next = NaN; P_batt_actual = P_batt_Watts; return;
    end
    I = (Voc - sqrt(delta)) / (2*Rint);
    if I > b.I_max_discharge || I < b.I_max_charge
        soc_next = NaN; P_batt_actual = P_batt_Watts; return;
    end
    Q_pack = b.Q_cell_Ah * b.n_parallel;
    soc_next = soc_curr - (I*dt) / (Q_pack*3600);
    P_batt_actual = P_batt_Watts;
end
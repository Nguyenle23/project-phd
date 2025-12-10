%% === RUN_DP_FORWARD.m : Trích xuất kết quả tối ưu ===
clearvars -except Batt_Map_DP FC_Map_DP Veh_DP Veh DC_ArtUrban DC_FTP75 DC_NEDC DC_UDDS DC_US06 DC_HWFET; 

% 1. Load kết quả từ bước Solver
load('dp_result.mat'); 
% Biến có sẵn: DP, Cycle, Cost_Map, Policy_Map

% 2. Khởi tạo biến lưu trữ kết quả mô phỏng xuôi
% Sim_... là biến kết quả chạy thực tế
N = Cycle.N;
Sim_SOC    = zeros(1, N);
Sim_P_fc   = zeros(1, N);
Sim_P_batt = zeros(1, N);
Sim_Fuel   = zeros(1, N);
Sim_I_batt = zeros(1, N);

% 3. Thiết lập trạng thái ban đầu
% Bắt đầu đúng bằng target (ví dụ 0.6) hoặc khác tùy bạn thử nghiệm
Sim_SOC(1) = DP.SOC_target; 

fprintf('Đang chạy Forward Simulation (Đi xuôi để lấy kết quả)...\n');

for k = 1 : (N - 1)
    % A. TRA BẢNG CHIẾN THUẬT (POLICY LOOKUP)
    % SOC hiện tại đang là con số lẻ (ví dụ 0.60012), trong khi Grid là rời rạc.
    % Ta cần nội suy để tìm ra P_fc tối ưu tại mức SOC này.
    
    % Cách 1: Nearest Neighbor (Đơn giản, an toàn) -> Dùng cách này nếu Grid mịn
    % [~, idx_soc_nearest] = min(abs(DP.SOC_grid - Sim_SOC(k)));
    % idx_pfc_opt = Policy_Map(idx_soc_nearest, k);
    % P_fc_cmd = DP.P_fc_grid(idx_pfc_opt);
    
    % Cách 2: Interpolation (Mượt hơn, chính xác hơn) -> KHUYÊN DÙNG
    % Lấy cột Policy tại thời điểm k
    Policy_col = Policy_Map(:, k); 
    
    % Policy_Map đang lưu chỉ số (Index), ta cần đổi ra giá trị P_fc thực tế trước khi nội suy
    P_fc_options = DP.P_fc_grid(Policy_col); 
    
    % Nội suy P_fc tối ưu dựa trên SOC hiện tại
    P_fc_cmd = interp1(DP.SOC_grid, P_fc_options, Sim_SOC(k), 'linear', 'extrap');
    
    % Ràng buộc cứng: P_fc không được âm hoặc vượt quá Max
    P_fc_cmd = max(0, min(P_fc_cmd, DP.P_fc_max));
    
    % B. CHẠY MÔ HÌNH VẬT LÝ (PLANT MODEL)
    % Tính trạng thái kế tiếp với P_fc vừa tìm được
    dt = 1;
    [soc_next, fuel, i_batt, p_batt] = Func_plant_model(...
        Sim_SOC(k), P_fc_cmd, Cycle.v(k), Cycle.a(k), Cycle.grade(k), Veh_DP, dt);
    
    % C. LƯU KẾT QUẢ
    Sim_SOC(k+1)    = soc_next;
    Sim_P_fc(k)     = P_fc_cmd;
    Sim_P_batt(k)   = p_batt;
    Sim_Fuel(k)     = fuel;
    Sim_I_batt(k)   = i_batt;
end

% Tổng hợp kết quả
Total_Fuel_g = sum(Sim_Fuel);
Distance_km  = sum(Cycle.v) / 1000;
Fuel_Consumption = (Total_Fuel_g / 1000) / (Distance_km / 100); % kg/100km

fprintf('\n=== KẾT QUẢ TỐI ƯU DP ===\n');
fprintf('SOC Đầu: %.2f%% -> SOC Cuối: %.2f%%\n', Sim_SOC(1)*100, Sim_SOC(end)*100);
fprintf('Tổng nhiên liệu H2: %.2f g\n', Total_Fuel_g);
fprintf('Mức tiêu thụ: %.3f kg/100km\n', Fuel_Consumption);

% Lưu kết quả cuối cùng để train AI
save('Final_Data_UDDS.mat', 'Sim_SOC', 'Sim_P_fc', 'Sim_P_batt', 'Cycle', 'Veh_DP');

%% === VẼ ĐỒ THỊ BÁO CÁO (PLOTTING) ===
figure('Name', 'DP Optimal Result', 'Color', 'w', 'Position', [100 100 1000 600]);

t = Cycle.time;

% 1. Vận tốc
subplot(3,1,1);
plot(t, Cycle.v * 3.6, 'k', 'LineWidth', 1.5); grid on;
ylabel('Velocity (km/h)'); title('Driving Cycle');
xlim([0 t(end)]);

% 2. Phân phối công suất (Power Split)
subplot(3,1,2);
area(t, Sim_P_fc/1000, 'FaceColor', 'r', 'FaceAlpha', 0.3); hold on;
plot(t, Sim_P_batt/1000, 'b', 'LineWidth', 1);
ylabel('Power (kW)'); legend('Fuel Cell', 'Battery'); grid on;
title('Power Distribution (Optimal)');
xlim([0 t(end)]);

% 3. Trạng thái Pin (SOC)
subplot(3,1,3);
plot(t, Sim_SOC * 100, 'm', 'LineWidth', 2); grid on;
yline(DP.SOC_target * 100, '--k', 'Target');
ylabel('SOC (%)'); xlabel('Time (s)');
title(['SOC Trajectory (Final: ' num2str(Sim_SOC(end)*100, '%.1f') '%)']);
xlim([0 t(end)]);
ylim([30 90]);
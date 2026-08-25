function eval_results = evaluate_pmp(r, cycle_name)
%EVALUATE_PMP  Phan tich hieu suat FCHEV tu ket qua PMP/ECMS
%
%   eval_results = EVALUATE_PMP(r, cycle_name)
%
%   Port tu DP_evaluate_DP_Sim.m, thich ung cho dau ra cua pmp_ecms_engine.
%   KHAC BIET CHINH so voi ban DP:
%     - Dau vao la struct tu eng.run (pmp_run), KHONG phai Simulink output
%     - KHONG co ton hao motor/inverter (PMP thuan dieu khien phan phoi,
%       khong mo phong he truyen dong chi tiet)
%     - FC quantities noi suy tu luoi precompute (fc_polcurve)
%     - Battery quantities tu power-driven step (2D-LUT Rint)
%
%   INPUT
%     r          struct tu eng.run (xem pmp_ecms_engine.m)
%     cycle_name ten chu trinh (char), vd 'WLTC3' (de ten file output)
%
%   OUTPUT
%     eval_results  struct cac KPI (dong thoi luu PMP_results_<cycle>.mat)
%
%   Xem them: pmp_ecms_engine.m, run_pmp_python.m, DP_evaluate_DP_Sim.m

if nargin < 2 || isempty(cycle_name), cycle_name = 'unknown_cycle'; end

%% --- BƯỚC 0: TRÍCH DỮ LIỆU TỪ KẾT QUẢ PMP ---
t               = r.t(:);                  % [s]
v               = r.v(:);                  % [m/s]
P_fc_kW         = r.Pfc_kW(:);             % [kW] gross
P_fc_net_kW     = r.P_fc_net_W(:) / 1e3;   % [kW] net (da tru BOP)
P_batt_kW       = r.P_batt_W(:) / 1e3;     % [kW]
P_dem_kW        = P_fc_net_kW + P_batt_kW;  % [kW] = P_demand (tu cycle)
soc             = r.SOC(:);                 % [0..1]
fuel_flow_gps   = r.mH2_gs(:);             % [g/s]
V_fc            = r.V_fc(:);               % [V]  stack
I_fc            = r.I_fc(:);               % [A]  stack
I_batt          = r.I_batt(:);             % [A]  pack
R_batt          = r.R_batt(:);             % [Ohm] pack
P_comp_kW       = r.P_comp_W(:) / 1e3;     % [kW]  BOP (may nen khi)
fcEff_stack     = r.eta_stack(:);           % [-]
fcEff_system    = r.eta_system(:);          % [-]

N = numel(t);
dt_mean = r.dt;

% --- LOC eta THEO KHOANG VAT LY HOP LE (0,1]  (khop DP evaluate) ---
valid_stack = fcEff_stack  > 0 & fcEff_stack  <= 1;
valid_sys   = fcEff_system > 0 & fcEff_system <= 1;

n_bad_stack = sum(fcEff_stack  ~= 0 & ~valid_stack);
n_bad_sys   = sum(fcEff_system ~= 0 & ~valid_sys);
if n_bad_stack > 0
    fprintf('[CANH BAO] Loai %d/%d mau eta_stack ngoai (0,1].\n', ...
        n_bad_stack, N);
end
if n_bad_sys > 0
    fprintf('[CANH BAO] Loai %d/%d mau eta_system ngoai (0,1].\n', ...
        n_bad_sys, N);
end

if any(valid_stack)
    eta_stack_avg_raw  = mean(fcEff_stack(valid_stack))  * 100;   % [%]
else
    eta_stack_avg_raw  = NaN;
end
if any(valid_sys)
    eta_system_avg_raw = mean(fcEff_system(valid_sys))   * 100;   % [%]
else
    eta_system_avg_raw = NaN;
end

%% --- BƯỚC 1: CẤU HÌNH HẰNG SỐ ---
LHV_H2           = 120e6;                % [J/kg]
GALLON_TO_LITER  = 3.78541;
KM_TO_MILE       = 0.621371;
KWH_PER_GGE     = 33.7;                 % [kWh / gallon gasoline equivalent]
KWH_PER_KG_H2   = 33.33;               % [kWh/kg H2] (LHV)
GGE_PER_KG_H2   = KWH_PER_KG_H2 / KWH_PER_GGE;

% Dung luong pack (doc tu batt_params.m - nguon su that duy nhat)
if isempty(which('batt_params'))
    addpath(fileparts(mfilename('fullpath')));
end
bp_batt        = batt_params('80S8P');
E_BATT_CAP_KWH = bp_batt.E_pack_Wh / 1000;

% ETA cho SOC correction (net-basis, DA LOC)
if ~isnan(eta_system_avg_raw) && eta_system_avg_raw > 0
    ETA_FC_NOMINAL = eta_system_avg_raw / 100;
else
    ETA_FC_NOMINAL = r.eta;      % fallback tu pmp_run
end

%% --- BƯỚC 2: CHUẨN HÓA SOC ---
% pmp_run luu SOC o dang 0..1
soc_norm  = soc;
soc_start = soc_norm(1);
soc_end   = soc_norm(end);
delta_soc = soc_end - soc_start;

%% --- BƯỚC 3: TÍNH TOÁN CƠ BẢN & NĂNG LƯỢNG ---
% 1. Distance
total_dist_m     = trapz(t, v);
total_dist_km    = total_dist_m / 1000;
total_dist_miles = total_dist_km * KM_TO_MILE;

% 2. DC traction / regen energy (P_dem la tong nhu cau tai DC bus)
E_dc_traction_kWh = trapz(t, max(P_dem_kW, 0)) / 3600;
E_dc_regen_kWh    = trapz(t, max(-P_dem_kW, 0)) / 3600;

% 3. FC / battery source energy
E_fc_out_kWh   = trapz(t, max(P_fc_net_kW, 0)) / 3600;
E_batt_dis_kWh = trapz(t, max(P_batt_kW, 0))   / 3600;
E_batt_chg_kWh = trapz(t, max(-P_batt_kW, 0))  / 3600;

%% --- BƯỚC 4: TÍNH TỔN HAO (LOSS ANALYSIS) ---
fuel_flow_kg_s = fuel_flow_gps / 1000;
P_chem_fc_W    = fuel_flow_kg_s * LHV_H2;       % [W] cong suat hoa hoc
P_elec_fc_W    = V_fc .* I_fc;                  % [W] = P_gross (stack)

% Ton hao dien hoa stack (chemical -> electrical)
P_loss_fc_W    = max(0, P_chem_fc_W - P_elec_fc_W);

% Ton hao noi tro pin
P_loss_batt_W  = (I_batt .^ 2) .* R_batt;

% Ton hao BOP (may nen khi)
P_loss_BOP_W   = P_comp_kW * 1000;

% Cong suat ton hao dinh
Peak_FC_Loss_kW   = max(P_loss_fc_W)   / 1000;
Peak_Batt_Loss_kW = max(P_loss_batt_W) / 1000;
Peak_BOP_Loss_kW  = max(P_loss_BOP_W)  / 1000;

% Nang luong ton hao tich phan
E_loss_fc_J   = trapz(t, P_loss_fc_W);
E_loss_batt_J = trapz(t, P_loss_batt_W);
E_loss_BOP_J  = trapz(t, P_loss_BOP_W);

E_loss_fc_kWh   = E_loss_fc_J   / 3.6e6;
E_loss_batt_kWh = E_loss_batt_J / 3.6e6;
E_loss_BOP_kWh  = E_loss_BOP_J  / 3.6e6;

E_loss_total_J   = E_loss_fc_J + E_loss_batt_J + E_loss_BOP_J;
E_loss_total_kWh = E_loss_total_J / 3.6e6;

%% --- BƯỚC 5: TÍNH TOÁN TIÊU THỤ NHIÊN LIỆU (RAW VS EQUIVALENT) ---
h2_consumed_g   = trapz(t, fuel_flow_gps);
total_h2_kg_raw = h2_consumed_g / 1000;

if total_dist_km > 0
    h2_kg_100km_raw = (total_h2_kg_raw / total_dist_km) * 100;
else
    h2_kg_100km_raw = NaN;
end

gge_raw = total_h2_kg_raw * GGE_PER_KG_H2;

if total_dist_km > 0
    L_ge_100km_raw = (gge_raw * GALLON_TO_LITER / total_dist_km) * 100;
else
    L_ge_100km_raw = NaN;
end

if gge_raw > 0
    mpge_raw = total_dist_miles / gge_raw;
else
    mpge_raw = NaN;
end

% SOC correction (khop DP_evaluate_DP_Sim.m)
delta_soc_cs       = soc_start - soc_end;     % >0 neu SOC giam
E_deficit_J        = delta_soc_cs * (E_BATT_CAP_KWH * 3.6e6);
m_h2_correction_kg = E_deficit_J / (LHV_H2 * ETA_FC_NOMINAL);

total_h2_kg_eq = total_h2_kg_raw + m_h2_correction_kg;
total_h2_kg_eq = max(total_h2_kg_eq, 0);

if total_dist_km > 0
    h2_kg_100km_eq = (total_h2_kg_eq / total_dist_km) * 100;
else
    h2_kg_100km_eq = NaN;
end

gge_eq = total_h2_kg_eq * GGE_PER_KG_H2;

if total_dist_km > 0
    L_ge_100km_eq = (gge_eq * GALLON_TO_LITER / total_dist_km) * 100;
else
    L_ge_100km_eq = NaN;
end

if gge_eq > 0
    mpge_eq = total_dist_miles / gge_eq;
else
    mpge_eq = NaN;
end

%% --- BƯỚC 6: HIỆU SUẤT TRUNG BÌNH FUEL CELL ---
E_fc_out_J = trapz(t, max(P_fc_net_kW, 0) * 1000);
E_H2_raw_J = total_h2_kg_raw * LHV_H2;
if E_H2_raw_J > 0
    eta_fc_avg = (E_fc_out_J / E_H2_raw_J) * 100;   % [%] net-basis, tich luy
else
    eta_fc_avg = NaN;
end

%% --- BƯỚC 7: HIỂN THỊ BÁO CÁO TỔNG HỢP ---
fprintf('\n============================================================\n');
fprintf('   BÁO CÁO ĐÁNH GIÁ PMP/ECMS-FCHEV  (%s)\n', cycle_name);
fprintf('============================================================\n');

fprintf('--- 0. THÔNG SỐ PMP ---\n');
fprintf('Costate s:             %.5f\n', r.s);
fprintf('SOC0:                  %.2f %%\n', r.soc0 * 100);
fprintf('Stride:                %d  (dt_eff = %.2f s)\n', ...
    round(r.dt / 0.1), r.dt);

fprintf('\n--- 1. THỐNG KÊ VẬN HÀNH ---\n');
fprintf('Thời gian:             %.2f s\n', t(end));
fprintf('Quãng đường:           %.2f km (%.2f miles)\n', ...
    total_dist_km, total_dist_miles);
fprintf('Tổng điện năng:        %.4f kWh (DC traction demand)\n', ...
    E_dc_traction_kWh);
fprintf('Điện năng tái sinh:    %.4f kWh\n', E_dc_regen_kWh);
fprintf('FC điện đầu ra (net):  %.4f kWh\n', E_fc_out_kWh);
fprintf('Battery discharge:     %.4f kWh\n', E_batt_dis_kWh);
fprintf('Battery charge:        %.4f kWh\n', E_batt_chg_kWh);
fprintf('Trạng thái SOC:        %.2f%% -> %.2f%% (Delta: %+.2f%%)\n', ...
    soc_start*100, soc_end*100, delta_soc*100);

fprintf('\nHiệu suất Fuel Cell (3 cách tính, KHÔNG kỳ vọng bằng nhau tuyệt đối):\n');
fprintf('  eta_fc_avg   (script, NET-basis,  tích lũy E_net/E_H2)  = %6.2f %%\n', ...
    eta_fc_avg);
fprintf('  eta_system   (grid,   NET-basis,  TB đơn giản tức thời) = %6.2f %%  <- cặp SO SÁNH ĐÚNG\n', ...
    eta_system_avg_raw);
fprintf('  eta_stack    (grid,   GROSS-basis, TB đơn giản tức thời) = %6.2f %%  <- KHÁC cơ sở (gross)\n', ...
    eta_stack_avg_raw);

fprintf('\n--- 2. SO SÁNH TIÊU THỤ NHIÊN LIỆU (FUEL CONSUMPTION) ---\n');
fprintf('| %-28s | %-15s | %-15s |\n', 'CHỈ SỐ', 'THỰC TẾ (RAW)', 'QUY ĐỔI (EQ)');
fprintf('|------------------------------|-----------------|------------------|\n');
fprintf('| Tổng H2 (kg)                 | %8.4f kg      | %8.4f kg       |\n', ...
    total_h2_kg_raw, total_h2_kg_eq);
fprintf('| Tiêu thụ H2 (kg/100km)       | %8.4f        | %8.4f         |\n', ...
    h2_kg_100km_raw, h2_kg_100km_eq);
fprintf('| Quy đổi Xăng (L/100km)       | %8.2f L/100km | %8.2f L/100km  |\n', ...
    L_ge_100km_raw, L_ge_100km_eq);
fprintf('| Fuel Economy (MPGe)          | %8.2f MPGe    | %8.2f MPGe     |\n', ...
    mpge_raw, mpge_eq);

fprintf('\n--- 3. BÓC TÁCH TỔN HAO NĂNG LƯỢNG ---\n');
fprintf('Tổng tổn hao:    %.4f kWh (%.2f kJ)\n', ...
    E_loss_total_kWh, E_loss_total_J/1000);
fprintf('  [LUU Y] PMP thuan dieu khien phan phoi — KHONG co ton hao Motor/Inverter.\n');
fprintf('------------------------------------------------------------\n');
fprintf('Phân bổ Tổn hao theo Linh kiện:\n');

if E_loss_total_J > 0
    fprintf('1. Fuel Cell (điện hóa): %7.4f kWh (%5.1f%%) | Đỉnh: %5.2f kW\n', ...
        E_loss_fc_kWh,   (E_loss_fc_J/E_loss_total_J)*100, Peak_FC_Loss_kW);
    fprintf('2. Battery (I²R):        %7.4f kWh (%5.1f%%) | Đỉnh: %5.2f kW\n', ...
        E_loss_batt_kWh, (E_loss_batt_J/E_loss_total_J)*100, Peak_Batt_Loss_kW);
    fprintf('3. BOP (máy nén khí):    %7.4f kWh (%5.1f%%) | Đỉnh: %5.2f kW\n', ...
        E_loss_BOP_kWh,  (E_loss_BOP_J/E_loss_total_J)*100, Peak_BOP_Loss_kW);
else
    fprintf('1. Fuel Cell (điện hóa): %7.4f kWh | Đỉnh: %5.2f kW\n', ...
        E_loss_fc_kWh,   Peak_FC_Loss_kW);
    fprintf('2. Battery (I²R):        %7.4f kWh | Đỉnh: %5.2f kW\n', ...
        E_loss_batt_kWh, Peak_Batt_Loss_kW);
    fprintf('3. BOP (máy nén khí):    %7.4f kWh | Đỉnh: %5.2f kW\n', ...
        E_loss_BOP_kWh,  Peak_BOP_Loss_kW);
end
fprintf('============================================================\n');

%% --- BƯỚC 8: VẼ ĐỒ THỊ ---
figure('Name', sprintf('PMP ECMS - %s', cycle_name), ...
       'Position', [100, 100, 1100, 800]);

% Subplot 1: Phan bo cong suat
subplot(4,1,1);
plot(t, P_dem_kW,     'r-',  'LineWidth', 1.2); hold on;
plot(t, P_fc_net_kW,  'b--', 'LineWidth', 1.2);
plot(t, P_batt_kW,    'g-.', 'LineWidth', 1.2);
ylabel('Power [kW]', 'FontWeight', 'bold');
title(sprintf('PMP/ECMS Power Distribution: %s  (s*=%.4f)', cycle_name, r.s));
legend('P_{Demand}', 'P_{FC} (net)', 'P_{Batt}', 'Location', 'best');
grid on;

% Subplot 2: Luu luong H2 va hieu suat FC
subplot(4,1,2);
yyaxis left;
plot(t, fuel_flow_gps, 'b-', 'LineWidth', 1.0);
ylabel('mH2 [g/s]', 'FontWeight', 'bold');
yyaxis right;
eta_plot = fcEff_system;
eta_plot(~valid_sys) = NaN;    % khong ve cac diem khong hop le
plot(t, eta_plot * 100, 'r-', 'LineWidth', 0.8);
ylabel('\eta_{system} [%]', 'FontWeight', 'bold');
title('H2 Flow Rate & FC Efficiency (net-basis)');
legend('mH2', '\eta_{sys}', 'Location', 'best');
grid on;

% Subplot 3: SOC
subplot(4,1,3);
plot(t, soc_norm * 100, 'b-', 'LineWidth', 1.2);
ylabel('SOC [%]', 'FontWeight', 'bold');
title(sprintf('SOC: %.2f%% \\rightarrow %.2f%%  (\\Delta=%.2f%%)', ...
    soc_start*100, soc_end*100, delta_soc*100));
grid on;

% Subplot 4: Ton hao tuc thoi
subplot(4,1,4);
plot(t, P_loss_fc_W/1000,   'm-',  'LineWidth', 1.0); hold on;
plot(t, P_loss_batt_W/1000, 'c-',  'LineWidth', 1.0);
plot(t, P_loss_BOP_W/1000,  'k--', 'LineWidth', 0.8);
ylabel('Loss [kW]', 'FontWeight', 'bold');
xlabel('Time [s]');
title('Instantaneous Losses');
legend('FC (electrochemical)', 'Battery (I^2R)', 'BOP (compressor)', ...
       'Location', 'best');
grid on;

%% --- BƯỚC 9: LƯU KẾT QUẢ RA FILE .MAT ---
eval_save_name = sprintf('PMP_results_%s.mat', cycle_name);

eval_results = struct();
eval_results.method               = 'PMP/ECMS';
eval_results.cycle_name           = cycle_name;
eval_results.costate_s            = r.s;
eval_results.t_end_s              = t(end);
eval_results.total_dist_km        = total_dist_km;
eval_results.total_dist_miles     = total_dist_miles;
eval_results.soc_start_pct        = soc_start * 100;
eval_results.soc_end_pct          = soc_end   * 100;
eval_results.delta_soc_pct        = delta_soc  * 100;

eval_results.E_dc_traction_kWh    = E_dc_traction_kWh;
eval_results.E_dc_regen_kWh       = E_dc_regen_kWh;
eval_results.E_fc_out_kWh         = E_fc_out_kWh;
eval_results.E_batt_dis_kWh       = E_batt_dis_kWh;
eval_results.E_batt_chg_kWh       = E_batt_chg_kWh;

eval_results.h2_consumed_g        = h2_consumed_g;
eval_results.total_h2_kg_raw      = total_h2_kg_raw;
eval_results.h2_kg_100km_raw      = h2_kg_100km_raw;
eval_results.L_ge_100km_raw       = L_ge_100km_raw;
eval_results.mpge_raw             = mpge_raw;

eval_results.m_h2_correction_kg   = m_h2_correction_kg;
eval_results.total_h2_kg_eq       = total_h2_kg_eq;
eval_results.h2_kg_100km_eq       = h2_kg_100km_eq;
eval_results.L_ge_100km_eq        = L_ge_100km_eq;
eval_results.mpge_eq              = mpge_eq;

eval_results.eta_fc_avg_pct       = eta_fc_avg;
eval_results.eta_system_avg_pct   = eta_system_avg_raw;
eval_results.eta_stack_avg_pct    = eta_stack_avg_raw;

eval_results.E_loss_fc_kWh        = E_loss_fc_kWh;
eval_results.E_loss_batt_kWh      = E_loss_batt_kWh;
eval_results.E_loss_BOP_kWh       = E_loss_BOP_kWh;
eval_results.E_loss_total_kWh     = E_loss_total_kWh;

eval_results.Peak_FC_Loss_kW      = Peak_FC_Loss_kW;
eval_results.Peak_Batt_Loss_kW    = Peak_Batt_Loss_kW;
eval_results.Peak_BOP_Loss_kW     = Peak_BOP_Loss_kW;

save(eval_save_name, ...
    'eval_results', ...
    't', 'v', ...
    'P_fc_kW', 'P_fc_net_kW', 'P_batt_kW', 'P_dem_kW', ...
    'soc_norm', 'fuel_flow_gps', ...
    'V_fc', 'I_fc', 'I_batt', 'R_batt', ...
    'fcEff_stack', 'fcEff_system', 'P_comp_kW', ...
    'P_loss_fc_W', 'P_loss_batt_W', 'P_loss_BOP_W', ...
    '-v7.3');

fprintf('\n  [evaluate_pmp] Saved -> %s\n', eval_save_name);
fprintf('  KPI struct: eval_results  |  Time-series: t, v, P_fc_kW, ...\n');

end

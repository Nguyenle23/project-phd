%% =========================================================================
%  EVALUATE_DP_SIM.M  -  PHAN TICH HIEU SUAT FCHEV TU KET QUA DP
%  (BAN DONG BO VOI Code_danhgia_mophong_v2_FIXED.mlx - xem BAOCAO_Validate_
%   FullFCHEV_PwrSplit.md de biet chi tiet cac loi da sua va ly do)
%
%  KHAC BIET DUY NHAT so voi ban .mlx dung cho Simulink: DP dung ten tin
%  hieu co hau to "_1ms" cho mot so bien (quy uoc rieng cua pipeline DP,
%  xem DP_new.mlx Step 6 "Package output struct"). Cong thuc/logic danh
%  gia (mH2_gs that, loc eta (0,1], BOP loss, so sanh eta dung cap...)
%  LA Y HET ban .mlx - CHI DOI TEN BIEN DOC DAU VAO.
% =========================================================================

%% --- BƯỚC 0: KIỂM TRA & LẤY DỮ LIỆU ---
if exist('out', 'var')
    % Time / speed
    t = out.Velocity_mps_1ms.Time(:);          % [s]
    v = out.Velocity_mps_1ms.Data(:);          % [m/s]

    % Source powers
    P_fc_kW   = out.P_fc_out_kW_1ms.Data(:);   % [kW] = P_net_W/1000
    P_batt_kW = out.P_batt_out_kW_1ms.Data(:); % [kW]

    % FC efficiency - tin hieu THAT, cung cong thuc voi Power_Balance trong
    % FuelCell2 (xem DP_new.mlx Step 6: eta_stack = P_gross/(mH2_gs*LHV),
    % eta_system = P_net/(mH2_gs*LHV)). Neu chay ket qua DP CU (truoc khi
    % vá plant fuel cell) chua co 2 truong nay, script se bao loi ro rang
    % thay vi am tham dung gia tri sai.
    assert(isfield(out,'eta_stack') && isfield(out,'eta_system'), ...
        ['out.eta_stack / out.eta_system khong ton tai - ban dang dung ket qua ' ...
         'DP CU (truoc khi vá plant fuel cell theo fc_params/fc_polcurve). ' ...
         'Chay lai DP_new.mlx (ban da vá) truoc khi danh gia.']);
    fcEff_stack  = out.eta_stack.Data(:);   % [Decimal] GROSS-basis
    fcEff_system = out.eta_system.Data(:);  % [Decimal] NET-basis

    % SOC & fuel (Fuel_Rate_gps = mH2_gs THAT tu Faraday, xem DP_new.mlx)
    soc = out.SOC_out_1ms.Data(:);             % [%] or [0..1]
    fuel_flow_gps = out.Fuel_Rate_gps.Data(:); % [g/s]

    % FC electrical quantities (V_stack, I_stack - GROSS-side, khop eta_stack)
    V_fc = out.V_fc_out_V.Data(:);             % [V]
    I_fc = out.I_fc_out_A.Data(:);             % [A]

    % Battery quantities
    I_batt = out.I_batt_A.Data(:);             % [A]
    R_int  = out.InRes_batt_R.Data(:);         % [ohm]

    % Drivetrain powers
    P_mech_kW    = out.P_mech_kW.Data(:);      % [kW] shaft mechanical
    P_elec_DC_kW = out.P_elec_kW.Data(:);      % [kW] DC electrical traction demand/supply

    % Detailed losses
    P_TM_loss_kW  = out.P_motor_loss_kW.Data(:); % [kW]
    P_INV_loss_kW = out.P_INV_loss_kW.Data(:);   % [kW]

    % BOP (may nen khi) - do DP_new.mlx tinh tu fc_gas_ss.m (xem Step 6).
    if isfield(out, 'P_comp_kW')
        P_comp_kW = out.P_comp_kW.Data(:);     % [kW]
        has_Pcomp = true;
    else
        P_comp_kW = zeros(size(t));
        has_Pcomp = false;
    end
else
    error('Lỗi: Biến "out" chưa có trong Workspace. Hãy chạy DP_new.mlx trước.');
end

% Kiểm tra chiều dài dữ liệu
N = numel(t);
vars_to_check = {v, P_fc_kW, P_batt_kW, soc, fuel_flow_gps, V_fc, I_fc, ...
                 I_batt, R_int, P_mech_kW, P_elec_DC_kW, P_TM_loss_kW, P_INV_loss_kW, ...
                 fcEff_stack, fcEff_system};
for i = 1:numel(vars_to_check)
    if numel(vars_to_check{i}) ~= N
        error('Lỗi: Các vector log không cùng chiều dài với t.');
    end
end
if has_Pcomp && numel(P_comp_kW) ~= N
    error('Lỗi: P_comp_kW không cùng chiều dài với t.');
end

% Sample time tham khảo
dt_mean = mean(diff(t));

% --- LOC eta_stack / eta_system THEO KHOANG VAT LY HOP LE (0,1] ---------
% Ly do chi tiet: xem Code_danhgia_mophong_v2_FIXED.mlx / BAOCAO_Validate_
% FullFCHEV_PwrSplit.md muc 3. Tom tat: eta_system = P_net/max(P_fuel,1e-6)
% co the nhay ve mot so am khong lo khi FC nghi (I=0) vi P_net van am (BOP
% khong tai) trong khi mau so bi kep gan 0 - "nonzeros()" khong loc duoc
% vi gia tri do KHAC 0. Loc theo khoang vat ly hop le 0 < eta <= 1 thay vi
% chi loai gia tri =0.
valid_stack = fcEff_stack  > 0 & fcEff_stack  <= 1;
valid_sys   = fcEff_system > 0 & fcEff_system <= 1;

n_bad_stack = sum(fcEff_stack  ~= 0 & ~valid_stack);
n_bad_sys   = sum(fcEff_system ~= 0 & ~valid_sys);
if n_bad_stack > 0
    fprintf('[CANH BAO] Loai %d/%d mau eta_stack ngoai (0,1] (bat thuong, vd FC nghi).\n', n_bad_stack, N);
end
if n_bad_sys > 0
    fprintf('[CANH BAO] Loai %d/%d mau eta_system ngoai (0,1] (bat thuong, vd FC nghi).\n', n_bad_sys, N);
end

eta_stack_avg_raw  = mean(fcEff_stack(valid_stack))   * 100;   % [%] GROSS-basis
eta_system_avg_raw = mean(fcEff_system(valid_sys))    * 100;   % [%] NET-basis - CAP DUNG so sanh voi eta_fc_avg

%% --- BƯỚC 1: CẤU HÌNH HẰNG SỐ ---
LHV_H2 = 120e6;              % [J/kg]
GALLON_TO_LITER = 3.78541;   % [L/gallon]
KM_TO_MILE = 0.621371;
KWH_PER_GGE = 33.7;          % [kWh / gallon gasoline equivalent]
KWH_PER_KG_H2 = 33.33;       % [kWh/kg H2] (LHV)
GGE_PER_KG_H2 = KWH_PER_KG_H2 / KWH_PER_GGE;

% --- Dung lượng pack: DOC TRUC TIEP tu batt_params.m (nguon su that duy
% nhat), KHONG hard-code lai N_series/V_cell/Ah o day (ban cu co 2 script
% khac nhau ghi 2 gia tri V_cell khac nhau: 3.6V vs 4V - gay lech ket qua
% khong can thiet). Can 'addpath' toi thu muc cha (chua batt_params.m)
% neu chua co san tren MATLAB path.
if isempty(which('batt_params'))
    addpath(fileparts(fileparts(mfilename('fullpath'))));
end
bp_batt        = batt_params('80S8P');   % KHOP voi Battery80S8P dang dung trong DP/Simulink
E_BATT_CAP_KWH = bp_batt.E_pack_Wh / 1000;      % [kWh] tu dung datasheet, khong doan
ETA_FC_NOMINAL = eta_system_avg_raw / 100;      % [-] dùng cho SOC correction (net-basis, ĐÃ LỌC khoảng hợp lệ)

%% --- BƯỚC 2: CHUẨN HÓA SOC ---
if max(soc) > 1.0
    soc_norm = soc / 100;    % nếu log theo %
else
    soc_norm = soc;          % nếu đã ở dạng 0..1
end

soc_start = soc_norm(1);
soc_end   = soc_norm(end);
delta_soc = soc_end - soc_start;

%% --- BƯỚC 3: TÍNH TOÁN CƠ BẢN & NĂNG LƯỢNG ---
% 1. Distance
total_dist_m = trapz(t, v);
total_dist_km = total_dist_m / 1000;
total_dist_miles = total_dist_km * KM_TO_MILE;

% 2. DC traction / regen energy
E_dc_traction_kWh = trapz(t, max(P_elec_DC_kW, 0)) / 3600;
E_dc_regen_kWh    = trapz(t, max(-P_elec_DC_kW, 0)) / 3600;

% 3. FC / battery source energy
E_fc_out_kWh   = trapz(t, max(P_fc_kW, 0)) / 3600;
E_batt_dis_kWh = trapz(t, max(P_batt_kW, 0)) / 3600;
E_batt_chg_kWh = trapz(t, max(-P_batt_kW, 0)) / 3600;

%% --- BƯỚC 4: TÍNH TỔN HAO (LOSS ANALYSIS) ---
fuel_flow_kg_s = fuel_flow_gps / 1000;      % [kg/s]
P_chem_fc_W = fuel_flow_kg_s * LHV_H2;      % [W]
P_elec_fc_W = V_fc .* I_fc;                 % [W] = P_gross (V_stack*I_stack, khop eta_stack)

P_loss_fc_W   = max(0, P_chem_fc_W - P_elec_fc_W);   % ton hao DIEN HOA (stack), chua tinh BOP
P_loss_batt_W = (I_batt .^ 2) .* R_int;
P_loss_TM_W   = P_TM_loss_kW * 1000;
P_loss_INV_W  = P_INV_loss_kW * 1000;
P_loss_BOP_W  = P_comp_kW * 1000;

% Peak loss power
Peak_FC_Loss_kW   = max(P_loss_fc_W)   / 1000;
Peak_Batt_Loss_kW = max(P_loss_batt_W) / 1000;
Peak_TM_Loss_kW   = max(P_TM_loss_kW);
Peak_INV_Loss_kW  = max(P_INV_loss_kW);
Peak_BOP_Loss_kW  = max(P_loss_BOP_W) / 1000;

% Integrated loss energies
E_loss_fc_J   = trapz(t, P_loss_fc_W);
E_loss_batt_J = trapz(t, P_loss_batt_W);
E_loss_TM_J   = trapz(t, P_loss_TM_W);
E_loss_INV_J  = trapz(t, P_loss_INV_W);
E_loss_BOP_J  = trapz(t, P_loss_BOP_W);

E_loss_fc_kWh   = E_loss_fc_J   / 3.6e6;
E_loss_batt_kWh = E_loss_batt_J / 3.6e6;
E_loss_TM_kWh   = E_loss_TM_J   / 3.6e6;
E_loss_INV_kWh  = E_loss_INV_J  / 3.6e6;
E_loss_BOP_kWh  = E_loss_BOP_J  / 3.6e6;

E_loss_total_J   = E_loss_fc_J + E_loss_batt_J + E_loss_TM_J + E_loss_INV_J + E_loss_BOP_J;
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

delta_soc_cs = soc_start - soc_end;
E_deficit_J = delta_soc_cs * (E_BATT_CAP_KWH * 3.6e6);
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
E_fc_out_J = trapz(t, max(P_fc_kW, 0) * 1000);
E_H2_raw_J = total_h2_kg_raw * LHV_H2;
eta_fc_avg = mean((E_fc_out_J / E_H2_raw_J) * 100);   % [%] net-basis, TICH LUY toan chu trinh

% eta_system_avg_raw / eta_stack_avg_raw: da tinh (co loc (0,1]) ngay sau
% BUOC 0. CAP SO SANH DUNG NGHIA voi eta_fc_avg la eta_system_avg_raw.

%% --- BƯỚC 7: HIỆU SUẤT TRUNG BÌNH CỤM TRUYỀN ĐỘNG (INV + MOTOR) ---
P_mech_Trac = max(0, P_mech_kW);
P_elec_Trac = P_elec_DC_kW;
P_elec_Trac(P_mech_kW <= 0) = 0;

E_mech_Trac_kJ = trapz(t, P_mech_Trac);
E_elec_Trac_kJ = trapz(t, P_elec_Trac);

if E_elec_Trac_kJ > 0
    Avg_Sys_Traction_Eff = (E_mech_Trac_kJ / E_elec_Trac_kJ) * 100;
else
    Avg_Sys_Traction_Eff = NaN;
end

P_mech_Regen = min(0, P_mech_kW);
P_elec_Regen = P_elec_DC_kW;
P_elec_Regen(P_mech_kW >= 0) = 0;

E_mech_Regen_kJ = abs(trapz(t, P_mech_Regen));
E_elec_Regen_kJ = abs(trapz(t, P_elec_Regen));

if E_mech_Regen_kJ > 0
    Avg_Sys_Regen_Eff = (E_elec_Regen_kJ / E_mech_Regen_kJ) * 100;
else
    Avg_Sys_Regen_Eff = NaN;
end

%% --- BƯỚC 8: HIỂN THỊ BÁO CÁO TỔNG HỢP ---
fprintf('\n============================================================\n');
fprintf('   BÁO CÁO ĐÁNH GIÁ DP-FCHEV & ĐỊNH CỠ TỔN HAO (LASF)\n');
fprintf('============================================================\n');

fprintf('--- 1. THỐNG KÊ VẬN HÀNH ---\n');
fprintf('Thời gian:             %.2f s\n', t(end));
fprintf('Quãng đường:           %.2f km (%.2f miles)\n', total_dist_km, total_dist_miles);
fprintf('Tổng điện năng:        %.4f kWh (DC traction energy)\n', E_dc_traction_kWh);
fprintf('Điện năng tái sinh:    %.4f kWh\n', E_dc_regen_kWh);
fprintf('FC điện đầu ra:        %.4f kWh\n', E_fc_out_kWh);
fprintf('Battery discharge:     %.4f kWh\n', E_batt_dis_kWh);
fprintf('Battery charge:        %.4f kWh\n', E_batt_chg_kWh);
fprintf('Trạng thái SOC:        %.2f%% -> %.2f%% (Delta: %+.2f%%)\n', ...
    soc_start*100, soc_end*100, delta_soc*100);

fprintf('\nHiệu suất Fuel Cell (3 cách tính, KHÔNG kỳ vọng bằng nhau tuyệt đối):\n');
fprintf('  eta_fc_avg   (script, NET-basis,  tích lũy E_net/E_H2)  = %6.2f %%\n', eta_fc_avg);
fprintf('  eta_system   (model,  NET-basis,  TB đơn giản tức thời) = %6.2f %%  <- cặp SO SÁNH ĐÚNG với dòng trên\n', eta_system_avg_raw);
fprintf('  eta_stack    (model,  GROSS-basis,TB đơn giản tức thời) = %6.2f %%  <- KHÁC cơ sở (gross), không phải lỗi\n', eta_stack_avg_raw);

fprintf('\n--- 2. SO SÁNH TIÊU THỤ NHIÊN LIỆU (FUEL CONSUMPTION) ---\n');
fprintf('| %-28s | %-15s | %-15s |\n', 'CHỈ SỐ', 'THỰC TẾ (RAW)', 'QUY ĐỔI (EQ)');
fprintf('|------------------------------|-----------------|-----------------|\n');
fprintf('| Tổng H2 (kg)                 | %8.4f kg      | %8.4f kg      |\n', total_h2_kg_raw, total_h2_kg_eq);
fprintf('| Tiêu thụ H2 (kg/100km)       | %8.4f        | %8.4f        |\n', h2_kg_100km_raw, h2_kg_100km_eq);
fprintf('| Quy đổi Xăng (L/100km)       | %8.2f L/100km | %8.2f L/100km |\n', L_ge_100km_raw, L_ge_100km_eq);
fprintf('| Fuel Economy (MPGe)          | %8.2f MPGe    | %8.2f MPGe    |\n', mpge_raw, mpge_eq);

fprintf('\n--- 3. BÓC TÁCH CHI TIẾT TỔN HAO NĂNG LƯỢNG (Dành cho Sizing) ---\n');
fprintf('Tổng tổn hao toàn xe:   %.4f kWh (tương đương %.2f kJ)\n', E_loss_total_kWh, E_loss_total_J/1000);
if ~has_Pcomp
    fprintf('  [CANH BAO] Chua co P_comp_kW trong "out" -> tong tren THIEU BOP.\n');
end
fprintf('------------------------------------------------------------\n');
fprintf('Phân bổ Tổn hao theo Linh kiện (Tổng Năng lượng & Đỉnh Công suất):\n');

if E_loss_total_J > 0
    fprintf('1. Fuel Cell (điện hóa): %7.4f kWh (%5.1f%%) | Đỉnh xả nhiệt: %5.2f kW\n', ...
        E_loss_fc_kWh,   (E_loss_fc_J/E_loss_total_J)*100, Peak_FC_Loss_kW);
    fprintf('2. Battery:              %7.4f kWh (%5.1f%%) | Đỉnh xả nhiệt: %5.2f kW\n', ...
        E_loss_batt_kWh, (E_loss_batt_J/E_loss_total_J)*100, Peak_Batt_Loss_kW);
    fprintf('3. Inverter:             %7.4f kWh (%5.1f%%) | Đỉnh xả nhiệt: %5.2f kW\n', ...
        E_loss_INV_kWh,  (E_loss_INV_J/E_loss_total_J)*100, Peak_INV_Loss_kW);
    fprintf('4. Motor Drive:          %7.4f kWh (%5.1f%%) | Đỉnh xả nhiệt: %5.2f kW\n', ...
        E_loss_TM_kWh,   (E_loss_TM_J/E_loss_total_J)*100, Peak_TM_Loss_kW);
    fprintf('5. BOP (máy nén khí):    %7.4f kWh (%5.1f%%) | Đỉnh xả nhiệt: %5.2f kW\n', ...
        E_loss_BOP_kWh,  (E_loss_BOP_J/E_loss_total_J)*100, Peak_BOP_Loss_kW);
else
    fprintf('1. Fuel Cell (điện hóa): %7.4f kWh | Đỉnh xả nhiệt: %5.2f kW\n', E_loss_fc_kWh,   Peak_FC_Loss_kW);
    fprintf('2. Battery:              %7.4f kWh | Đỉnh xả nhiệt: %5.2f kW\n', E_loss_batt_kWh, Peak_Batt_Loss_kW);
    fprintf('3. Inverter:             %7.4f kWh | Đỉnh xả nhiệt: %5.2f kW\n', E_loss_INV_kWh,  Peak_INV_Loss_kW);
    fprintf('4. Motor Drive:          %7.4f kWh | Đỉnh xả nhiệt: %5.2f kW\n', E_loss_TM_kWh,   Peak_TM_Loss_kW);
    fprintf('5. BOP (máy nén khí):    %7.4f kWh | Đỉnh xả nhiệt: %5.2f kW\n', E_loss_BOP_kWh,  Peak_BOP_Loss_kW);
end

fprintf('\n--- 4. HIỆU SUẤT TRUNG BÌNH CỤM TRUYỀN ĐỘNG (INV + MOTOR) ---\n');
fprintf(' - Hiệu suất Kéo (DC -> Cơ):     %.2f %%\n', Avg_Sys_Traction_Eff);
fprintf(' - Hiệu suất Phanh (Cơ -> DC):   %.2f %%\n', Avg_Sys_Regen_Eff);
fprintf('============================================================\n');

%% --- BƯỚC 9: VẼ ĐỒ THỊ ---
figure('Name', 'DP FCHEV - Power Distribution & Drivetrain Losses', 'Position', [100, 100, 1000, 700]);

subplot(3,1,1);
plot(t, P_elec_DC_kW, 'r-', 'LineWidth', 1.5); hold on;
plot(t, P_fc_kW,      'b--', 'LineWidth', 1.5);
plot(t, P_batt_kW,    'g-.', 'LineWidth', 1.5);
ylabel('Power [kW]', 'FontWeight', 'bold');
title('Phân bổ Công suất tối ưu DP: Yêu cầu DC vs Nguồn phát (FC & Batt)');
legend('P_{Demand} (DC Bus)', 'P_{FC} (Fuel Cell)', 'P_{Batt} (Battery)', 'Location', 'best');
grid on;

subplot(3,1,2);
plot(t, P_TM_loss_kW,  'm-', 'LineWidth', 1.2); hold on;
plot(t, P_INV_loss_kW, 'c-', 'LineWidth', 1.2);
ylabel('Power Loss [kW]', 'FontWeight', 'bold');
xlabel('Time [s]');
title('Tổn hao tức thời: Motor vs Inverter');
legend('Tổn hao Motor', 'Tổn hao Inverter', 'Location', 'best');
grid on;

subplot(3,1,3);
plot(t, soc_norm*100,  'b-', 'LineWidth', 1.2); hold on;
ylabel('SOC [%]', 'FontWeight', 'bold');
xlabel('Time [s]');
title('SOC');
grid on;

%% --- BƯỚC 10: LƯU KẾT QUẢ ĐÁNH GIÁ RA FILE .MAT ---
if exist('fname','var') && ischar(fname)
    [~, cycle_name, ~] = fileparts(fname);
else
    cycle_name = 'unknown_cycle';
end
eval_save_name = sprintf('DP_results_%s.mat', cycle_name);

eval_results = struct();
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
eval_results.eta_system_avg_pct   = eta_system_avg_raw;   % [MOI] cap so sanh dung voi eta_fc_avg
eval_results.eta_stack_avg_pct    = eta_stack_avg_raw;    % [MOI] gross-basis, tham khao
eval_results.Avg_Sys_Traction_Eff = Avg_Sys_Traction_Eff;
eval_results.Avg_Sys_Regen_Eff    = Avg_Sys_Regen_Eff;

eval_results.E_loss_fc_kWh        = E_loss_fc_kWh;
eval_results.E_loss_batt_kWh      = E_loss_batt_kWh;
eval_results.E_loss_INV_kWh       = E_loss_INV_kWh;
eval_results.E_loss_TM_kWh        = E_loss_TM_kWh;
eval_results.E_loss_BOP_kWh       = E_loss_BOP_kWh;       % [MOI]
eval_results.E_loss_total_kWh     = E_loss_total_kWh;

eval_results.Peak_FC_Loss_kW      = Peak_FC_Loss_kW;
eval_results.Peak_Batt_Loss_kW    = Peak_Batt_Loss_kW;
eval_results.Peak_INV_Loss_kW     = Peak_INV_Loss_kW;
eval_results.Peak_TM_Loss_kW      = Peak_TM_Loss_kW;
eval_results.Peak_BOP_Loss_kW     = Peak_BOP_Loss_kW;     % [MOI]

save(eval_save_name, ...
    'eval_results', ...
    't', 'v', ...
    'P_fc_kW', 'P_batt_kW', 'P_elec_DC_kW', 'P_mech_kW', ...
    'soc_norm', 'fuel_flow_gps', ...
    'V_fc', 'I_fc', 'I_batt', 'R_int', ...
    'fcEff_stack', 'fcEff_system', 'P_comp_kW', ...
    'P_loss_fc_W', 'P_loss_batt_W', 'P_loss_TM_W', 'P_loss_INV_W', 'P_loss_BOP_W', ...
    '-v7.3');

fprintf('\n  [evaluate_DP_Sim] Saved evaluation results -> %s\n', eval_save_name);
fprintf('  KPI struct: eval_results  |  Time-series: t, v, P_fc_kW, ...\n');

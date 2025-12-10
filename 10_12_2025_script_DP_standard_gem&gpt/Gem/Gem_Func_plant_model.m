function [SOC_next, Fuel_flow, I_batt_phys, P_batt, Is_Violated] = Func_plant_model( ...
    SOC_curr, P_fc_cmd, v, a, grade_rad, Veh, dt)
% F_PLANT_MODEL: PURE PHYSICS MODEL FOR DP
% Inputs:
%   SOC_curr  : ma trận SOC hiện tại [N_soc x N_pfc] hoặc scalar
%   P_fc_cmd  : ma trận P_fc [W], cùng kích thước với SOC_curr
%   v, a      : vận tốc, gia tốc tại bước k (scalar)
%   grade_rad : độ dốc [rad], scalar
%   Veh       : struct xe (Veh_DP)
%   dt        : bước thời gian [s]
%
% Outputs:
%   SOC_next    : SOC sau 1 bước [0..1], cùng kích thước SOC_curr
%   Fuel_flow   : mdot_H2 [g/s], cùng kích thước SOC_curr
%   I_batt_phys : dòng pin dùng để cập nhật SOC [A]
%   P_batt      : công suất pin [W]
%   Is_Violated : ma trận logical vi phạm constraint

    % Bảo đảm SOC_curr và P_fc_cmd cùng size
    if ~isequal(size(SOC_curr), size(P_fc_cmd))
        error('SOC_curr và P_fc_cmd phải cùng kích thước.');
    end
    sz = size(SOC_curr);

    %% 1. ROAD LOAD (scalar theo thời điểm)
    F_aero  = 0.5 * Veh.rho_air * Veh.Cd * Veh.Af * (v.^2);
    F_roll  = Veh.M * Veh.g * Veh.Cr * cos(grade_rad);
    F_grade = Veh.M * Veh.g * sin(grade_rad);
    F_inert = Veh.M_eq * a;

    F_trac  = F_aero + F_roll + F_grade + F_inert;   % [N], scalar

    % Mở rộng ra ma trận cùng kích thước với SOC_curr
    F_trac_mat = F_trac .* ones(sz);
    v_mat      = v      .* ones(sz);

    %% 2. POWERTRAIN & MOTOR
    % Công suất tại bánh xe
    P_wh = F_trac_mat .* v_mat;   % [W]

    % Quy đổi về trục motor (coi Eff_Trans_Total là hiệu suất từ motor->wheel)
    P_em_mech = zeros(sz);

    idx_mot = (P_wh >= 0);        % kéo
    idx_gen = (P_wh <  0);        % phát

    P_em_mech(idx_mot) = P_wh(idx_mot) ./ Veh.Eff_Trans_Total;
    P_em_mech(idx_gen) = P_wh(idx_gen) .* Veh.Eff_Trans_Total;

    % Momen tại motor (dùng cho constraint)
    T_em_req = (F_trac_mat .* Veh.Rw) ./ Veh.Gear_Ratio;   % [Nm]

    %% 3. CONSTRAINTS – MOTOR
    Is_Over_Torque = abs(T_em_req) > Veh.T_em_max_Nm;
    Is_Over_Power  = P_em_mech > (Veh.P_em_max_kW * 1000);

    %% 4. DC BUS & BATTERY POWER
    P_elec_req = zeros(sz);   % công suất điện yêu cầu từ DC bus

    P_elec_req(idx_mot) = (P_em_mech(idx_mot) ./ Veh.Eff_Mot_Avg) + Veh.P_aux;
    P_elec_req(idx_gen) = (P_em_mech(idx_gen) .* Veh.Eff_Mot_Avg) + Veh.P_aux;

    % Cân bằng DC bus: P_batt = P_elec - P_fc
    P_batt = P_elec_req - P_fc_cmd;

    %% 5. BATTERY R-INT MODEL
    voc   = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.OCV,   SOC_curr, 'linear', 'extrap');
    r_dis = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_dis, SOC_curr, 'linear', 'extrap');
    r_chg = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_chg, SOC_curr, 'linear', 'extrap');

    r_int = zeros(sz);
    r_int(P_batt >= 0) = r_dis(P_batt >= 0);
    r_int(P_batt <  0) = r_chg(P_batt < 0);

    % Phương trình bậc 2: P = V*I - R*I^2 => R*I^2 - V*I + P = 0
    delta = voc.^2 - 4 .* r_int .* P_batt;
    idx_bat_fail = (delta < 0);       % yêu cầu công suất vượt khả năng pin
    delta(idx_bat_fail) = 0;

    I_batt_raw = (voc - sqrt(delta)) ./ (2 .* r_int);   % nghiệm “nhỏ” (physical)

    % GIỚI HẠN DÒNG
    I_max_dis = Veh.Map_Batt.I_max_dis;   % [A], xả > 0
    I_max_chg = Veh.Map_Batt.I_max_chg;   % [A], sạc < 0

    Is_Over_Cur_Dis = I_batt_raw > I_max_dis;
    Is_Over_Cur_Chg = I_batt_raw < I_max_chg;

    % Dòng vật lý để cập nhật SOC (clamp lại về giới hạn)
    I_batt_phys = I_batt_raw;
    I_batt_phys(Is_Over_Cur_Dis) = I_max_dis;
    I_batt_phys(Is_Over_Cur_Chg) = I_max_chg;
    I_batt_phys(idx_bat_fail)    = I_max_dis;  % nếu giải phương trình sai, coi như xả max

    % Cập nhật SOC
    Q_pack_As = (Veh.Map_Batt.Config.Q_cell_Ah * Veh.Map_Batt.Config.N_parallel) * 3600;
    SOC_next = SOC_curr - (I_batt_phys .* dt) ./ Q_pack_As;

    SOC_next = max(0, min(1, SOC_next));   % clamp [0..1]

    %% 6. FUEL CELL MAP
    Fuel_flow = interp1(Veh.Map_FC.P_fc_W, Veh.Map_FC.mdot_g_s, P_fc_cmd, 'linear', 'extrap'); % [g/s]
    Fuel_flow(P_fc_cmd <= 0) = 0;
    Fuel_flow(isnan(Fuel_flow)) = 0;   % nếu ngoài map thì coi như 0 để không nổ, DP sẽ phạt qua constraint

    %% 7. VIOLATION FLAG
    Is_Violated = Is_Over_Torque | Is_Over_Power | idx_bat_fail | Is_Over_Cur_Dis | Is_Over_Cur_Chg;
end

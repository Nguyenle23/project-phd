% function [SOC_next, Fuel_flow, I_batt, P_batt, Is_Viol] = New_Func_plant_model_DP( ...
%     SOC_curr, P_fc_cmd, v, a, grade_rad, Veh, dt)
% % FUNC_PLANT_MODEL_DP: Mô hình vật lý đơn giản cho DP.
% % Vector hóa cho SOC_curr, P_fc_cmd (cùng size).
% 
%     % Bảo đảm cùng kích thước
%     if ~isequal(size(SOC_curr), size(P_fc_cmd))
%         error('SOC_curr và P_fc_cmd phải cùng kích thước.');
%     end
%     sz = size(SOC_curr);
% 
%     %% 1. ROAD LOAD (scalar)
%     F_aero  = 0.5 * Veh.rho_air * Veh.Cd * Veh.Af * (v.^2);
%     F_roll  = Veh.M * Veh.g * Veh.Cr * cos(grade_rad);
%     F_grade = Veh.M * Veh.g * sin(grade_rad);
%     F_inert = Veh.M_eq * a;
% 
%     F_trac  = F_aero + F_roll + F_grade + F_inert;      % [N]
%     F_trac_mat = F_trac .* ones(sz);
%     v_mat      = v      .* ones(sz);
% 
%     %% 2. POWERTRAIN
%     P_wh = F_trac_mat .* v_mat;                          % [W]
%     P_em = zeros(sz);
%     idx_mot = (P_wh >= 0);
%     idx_gen = (P_wh <  0);
% 
%     P_em(idx_mot) = P_wh(idx_mot) ./ Veh.Eff_Trans_Total;
%     P_em(idx_gen) = P_wh(idx_gen) .* Veh.Eff_Trans_Total;
% 
%     % Torque (để check, nhưng tạm thời KHÔNG dùng constraint motor)
%     T_em = (F_trac_mat .* Veh.Rw) ./ Veh.Gear_Ratio;
% 
%     %% 3. DC BUS
%     P_elec = zeros(sz);
%     P_elec(idx_mot) = (P_em(idx_mot) ./ Veh.Eff_Mot_Avg) + Veh.P_aux;
%     P_elec(idx_gen) = (P_em(idx_gen) .* Veh.Eff_Mot_Avg) + Veh.P_aux;
% 
%     P_batt = P_elec - P_fc_cmd;                          % [W]
% 
%     %% 4. BATTERY R-INT (đơn giản hoá)
%     voc   = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.OCV, SOC_curr, 'linear','extrap');
%     r_dis = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_dis, SOC_curr, 'linear','extrap');
%     r_chg = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_chg, SOC_curr, 'linear','extrap');
% 
%     % Lấy R_int trung bình để tránh quá cứng
%     r_int = 0.5*(r_dis + r_chg);
% 
%     delta = voc.^2 - 4 .* r_int .* P_batt;
%     idx_fail = (delta < 0);
%     delta(idx_fail) = 0;
% 
%     I_batt = (voc - sqrt(delta)) ./ (2 .* r_int);        % nghiệm nhỏ (physical)
% 
%     % Giới hạn dòng
%     I_max_dis = Veh.Map_Batt.I_max_dis;                  % >0
%     I_max_chg = Veh.Map_Batt.I_max_chg;                  % <0
% 
%     Is_OverDis = I_batt > I_max_dis;
%     Is_OverChg = I_batt < I_max_chg;
% 
%     % Clamp dòng về giới hạn để tính SOC
%     I_phys = I_batt;
%     I_phys(Is_OverDis) = I_max_dis;
%     I_phys(Is_OverChg) = I_max_chg;
%     I_phys(idx_fail)   = I_max_dis;
% 
%     % Cập nhật SOC
%     Q_As = Veh.Map_Batt.Config.Q_cell_Ah * Veh.Map_Batt.Config.N_parallel * 3600;
%     SOC_next = SOC_curr - (I_phys .* dt) ./ Q_As;
%     SOC_next = max(0, min(1, SOC_next));
% 
%     %% 5. FUEL CELL MAP
%     Fuel_flow = interp1(Veh.Map_FC.P_fc_W, Veh.Map_FC.mdot_g_s, P_fc_cmd, 'linear','extrap');
%     Fuel_flow(P_fc_cmd <= 0) = 0;
%     Fuel_flow(isnan(Fuel_flow)) = 0;
% 
%     %% 6. Violation flag (chỉ dùng cho thông tin)
%     Is_Viol = idx_fail | Is_OverDis | Is_OverChg;
% end


function [SOC_next, Fuel_flow, I_batt, P_batt] = Gpt_New_Func_plant_model_DP( ...
    SOC_curr, P_fc_cmd, v, a, grade_rad, Veh, dt)
% FUNC_PLANT_MODEL_DP: Mô hình vật lý đơn giản cho DP (teacher).
% - Cho phép vector hóa SOC_curr, P_fc_cmd (cùng kích thước).
% - Không phạt/đánh dấu vi phạm cứng ở đây.
% - Chỉ dùng để tính P_batt, I_batt, SOC_next, Fuel_flow.

    % Bảo đảm cùng kích thước
    if ~isequal(size(SOC_curr), size(P_fc_cmd))
        error('SOC_curr và P_fc_cmd phải cùng kích thước.');
    end
    sz = size(SOC_curr);

    %% 1. ROAD LOAD (scalar)
    F_aero  = 0.5 * Veh.rho_air * Veh.Cd * Veh.Af * (v.^2);
    F_roll  = Veh.M * Veh.g * Veh.Cr * cos(grade_rad);
    F_grade = Veh.M * Veh.g * sin(grade_rad);
    F_inert = Veh.M_eq * a;

    F_trac  = F_aero + F_roll + F_grade + F_inert;    % [N]

    F_trac_mat = F_trac .* ones(sz);
    v_mat      = v      .* ones(sz);

    %% 2. MOTOR MECHANICAL POWER
    P_wh = F_trac_mat .* v_mat;                        % [W]

    P_em = zeros(sz);
    idx_mot = (P_wh >= 0);
    idx_gen = (P_wh <  0);

    P_em(idx_mot) = P_wh(idx_mot) ./ Veh.Eff_Trans_Total;
    P_em(idx_gen) = P_wh(idx_gen) .* Veh.Eff_Trans_Total;

    %% 3. DC SIDE POWER
    P_elec = zeros(sz);
    P_elec(idx_mot) = (P_em(idx_mot) ./ Veh.Eff_Mot_Avg) + Veh.P_aux;
    P_elec(idx_gen) = (P_em(idx_gen) .* Veh.Eff_Mot_Avg) + Veh.P_aux;

    % Công suất pin = yêu cầu điện - FC
    P_batt = P_elec - P_fc_cmd;

    %% 4. BATTERY R-INT (đơn giản hóa)
    voc   = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.OCV,   SOC_curr, 'linear','extrap');
    r_dis = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_dis, SOC_curr, 'linear','extrap');
    r_chg = interp1(Veh.Map_Batt.SOC, Veh.Map_Batt.R_chg, SOC_curr, 'linear','extrap');

    % Lấy R_int trung bình (đơn giản hóa)
    r_int = 0.5 * (r_dis + r_chg);

    % Giải phương trình P = v*i - r*i^2
    delta = voc.^2 - 4 .* r_int .* P_batt;
    delta(delta < 0) = 0;                   % tránh số phức

    I_batt = (voc - sqrt(delta)) ./ (2 .* r_int);

    % Cập nhật SOC (dùng dòng tính được, không cắt cứng theo C-rate ở DP)
    Q_As = Veh.Map_Batt.Config.Q_cell_Ah * Veh.Map_Batt.Config.N_parallel * 3600;
    SOC_next = SOC_curr - (I_batt .* dt) ./ Q_As;

    % Clamp SOC về [0, 1] để tránh drift
    SOC_next = max(0, min(1, SOC_next));

    %% 5. FUEL CELL MAP
    Fuel_flow = interp1(Veh.Map_FC.P_fc_W, Veh.Map_FC.mdot_g_s, ...
                        P_fc_cmd, 'linear','extrap');
    Fuel_flow(P_fc_cmd <= 0) = 0;
    Fuel_flow(isnan(Fuel_flow)) = 0;
end

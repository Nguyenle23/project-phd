function P_fc_gross_kW = fcn_naecms_ecms(soc, Pdem_W, s_eff)
%FCN_NAECMS_ECMS  ECMS tuc thoi: cuc tieu Hamiltonian tren luoi P_fc (khoi NHANH).
%
%   Luat dieu khien real-time cua NA-ECMS. Voi costate s_eff (tu khoi costate),
%   chon P_fc lam CUC TIEU Hamiltonian tuong duong:
%        equiv(j) = mH2(j) + s_eff * P_batt_eff(j) / LHV
%        P_batt_eff = clip(P_dem - P_fc_net, -P_chg_max, P_dis_max)   [gioi han sac 16A]
%        P_fc* = argmin_j equiv(j)
%
%   ================================================================
%   Sample time cua khoi = 0.1 s (khoi nhanh). Khong trang thai (thuan ham).
%   ================================================================
%
%   INPUT : soc [-], Pdem_W [W] (cong suat yeu cau tai bus), s_eff [-]
%   OUTPUT: P_fc_gross_kW [kW] lenh cong suat GROSS stack (khop fc_model)
%
%   Kiem tra (phase_E_verify.py):
%     soc=0.60 Pdem=15kW  s=1.65 -> 11.9150 kW
%     soc=0.55 Pdem=40kW  s=1.80 -> 27.8016 kW
%     soc=0.65 Pdem=-5kW  s=1.50 ->  0.0000 kW
%
%#codegen

% --- Nap bang tra MOT LAN (dong bang -> Flash khi codegen) ---
persistent Pfc Pnet mH2 socg Vocg Ichg Idis LHV
if isempty(Pfc)
    if coder.target('MATLAB')
        d = load('ecms_tables.mat');
    else
        d = coder.load('ecms_tables.mat');
    end
    Pfc  = double(d.P_fc_grid(:)');     % [1xNg] gross kW  (don dieu tang)
    Pnet = double(d.Pnet_grid_W(:)');   % [1xNg] net W
    mH2  = double(d.mH2_grid_gps(:)');   % [1xNg] g/s
    socg = double(d.soc_grid(:)');      % [1xNs] moc SOC (tang dan)
    Vocg = double(d.Voc_grid(:)');      % [1xNs] Voc pack (V)
    Ichg = double(d.I_chg_max);          % 16 A
    Idis = double(d.I_dis_max);          % 160 A
    LHV  = double(d.LHV);                % 1.2e8 J/kg
end

% --- Gioi han cong suat sac/xa theo Voc(soc) ---
Voc  = interp1(socg, Vocg, soc, 'linear', 'extrap');
Pchg = Ichg * Voc;      % [W] cong suat SAC toi da (pin nhan)
Pdis = Idis * Voc;      % [W] cong suat XA toi da (pin cap)

% --- Hamiltonian tuong duong tren toan luoi P_fc ---
Pbatt     = Pdem_W - Pnet;                          % [1xNg] W (yeu cau tu pin)
Pbatt_eff = min(max(Pbatt, -Pchg), Pdis);           % kep gioi han sac
equiv     = mH2 * 1e-3 + s_eff * Pbatt_eff / LHV;    % [1xNg] kg/s tuong duong

[~, j] = min(equiv);
P_fc_gross_kW = Pfc(j);
end

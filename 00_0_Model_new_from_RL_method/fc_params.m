function fc = fc_params(variant)
%FC_PARAMS  Bo tham so mo hinh PEMFC Toyota Mirai (Gen1 2017 / Gen2 2021).
%
%   fc = FC_PARAMS()           -> mac dinh 'mirai2'
%   fc = FC_PARAMS('mirai1')   -> Toyota Mirai I  (2014-2020): 370 cell, 114 kW
%   fc = FC_PARAMS('mirai2')   -> Toyota Mirai II (2021-    ): 330 cell, 128 kW
%
%   ------------------------------------------------------------------
%   VI SAO CO HAI BIEN THE
%   ------------------------------------------------------------------
%   Bao cao ANL/ESD-18/12 ("Technology Assessment of a Fuel Cell Vehicle:
%   2017 Toyota Mirai") do TRUC TIEP tren xe Mirai DOI 1. Day la bo du
%   lieu cong khai duy nhat co: duong phan cuc I-V toan dai, hieu suat
%   stack xac lap tu 4 den 110 kW, va cong suat may nen khi.
%
%   Vi vay quy trinh la:
%     B1. HIEU CHINH cac he so dien hoa (xi1, xi4, ASR_contact) tren
%         MIRAI 1 bang du lieu do that cua ANL      -> fc_calibrate('mirai1')
%     B2. GIU NGUYEN cac he so dien hoa do (cung ho vat lieu xuc tac /
%         mang), chi doi HINH HOC (N_cell, A_cell, t_mem) va ASR sang
%         MIRAI 2                                    -> ngoai suy co co so
%
%   => Con so cua Mirai 1 la KIEM CHUNG (validated).
%      Con so cua Mirai 2 la DU BAO   (extrapolated) - da ghi ro ben duoi.
%
%   ------------------------------------------------------------------
%   QUY UOC DON VI TOAN MO HINH
%   ------------------------------------------------------------------
%     Nhiet do          : KELVIN [K]   (chi doi sang degC o Outport hien thi)
%     Ap suat           : atm          (1 atm = 101325 Pa)
%     Dong dien         : A            (dong toan stack)
%     Mat do dong       : A/cm^2
%     Dien ap           : V
%     Luu luong mol     : mol/s        Luu luong khoi : g/s
%     Cong suat / nhiet : W            Nhiet dung     : J/K
%     Dien tro          : Ohm          Dien tro suat  : Ohm*cm
%     ASR               : Ohm*cm^2     Do dan nhiet UA: W/K
%     The tich khi      : L            (dong bo R = 0.0820574 L*atm/(mol*K))
%
%   Xem VALIDATION_ANL_report.md de biet 8 loi da sua so voi ban cu.

if nargin < 1 || isempty(variant), variant = 'mirai2'; end
variant = lower(variant);
fc.variant = variant;

% =====================================================================
% 1. HANG SO VAT LY  --  TUYET DOI KHONG TUNE
% =====================================================================
fc.F      = 96485;          % [C/mol]         Hang so Faraday
fc.R_SI   = 8.314;          % [J/(mol*K)]     Hang so khi (he SI)
fc.R_atm  = 0.0820574;      % [L*atm/(mol*K)] Hang so khi (he L-atm)
fc.T0     = 273.15;         % [K]
fc.T_std  = 298.15;         % [K]
fc.M_H2   = 2.01588;        % [g/mol]
fc.Cp_gas = 30.0;           % [J/(mol*K)] nhiet dung mol trung binh khi thai

% ---------------------------------------------------------------------
% [SUA LOI A] CO SO NHIET DONG NHAT QUAN - NUOC SAN PHAM DANG HOI
% ---------------------------------------------------------------------
% Ban cu tron lan hai co so:
%     E0 = 1.229 V va dE/dT = -0.85e-3 V/K  -> nuoc LONG (HHV)
%     V_tn = 1.254 V                        -> nuoc HOI  (LHV)
% => can bang nang luong I*N*V_tn = P_dien + Q_gen KHONG dong.
%
% Nay dung DONG BO he HOI NUOC (khop dung dinh nghia cua ANL:
% "Based on LHV = 119.96 MJ/kg"):
%     H2 + 1/2 O2 -> H2O(hoi)
%     dG0 = -228.57 kJ/mol  -> E0   = dG0/(2F) = 1.18434 V
%     dS0 = -44.4  J/mol/K  -> dE/dT= dS0/(2F) = -2.30e-4 V/K
%     dH0 = -241.82 kJ/mol  -> V_tn = dH0/(2F) = 1.25315 V
% Kiem tra chinh ANL: 119.96 MJ/kg * 2.01588 g/mol = 241.83 kJ/mol  [KHOP]
fc.E0     = 228570/(2*fc.F);    % [V]   = 1.18434  the thuan nghich chuan (hoi)
fc.dEdT   = -2.30e-4;           % [V/K] he so entropy (hoi)
fc.V_tn   = 241820/(2*fc.F);    % [V]   = 1.25315  the nhiet trung tinh (hoi)
fc.LHV_H2 = 119.96e6;           % [J/kg] dung dung con so ANL de doi chieu

% =====================================================================
% 2. HINH HOC STACK
% =====================================================================
switch variant
case 'mirai1'
    % ---- Toyota Mirai I (2014). NGUON: Toyota FCV tech spec + ANL -----
    fc.name    = 'Toyota Mirai I (2017 test, ANL/ESD-18/12)';
    fc.N_cell  = 370;       % [-]     so cell noi tiep          [Toyota]
    fc.A_cell  = 237;       % [cm^2]  dien tich hoat dong       [van lieu]
    fc.t_mem   = 10e-4;     % [cm]    be day mang = 10 um
    fc.P_rated = 114e3;     % [W]     cong suat dinh muc        [Toyota]
    fc.I_max   = 470;       % [A]     dong tai P_max do duoc (110 kW - ANL)
    fc.m_stack = 56;        % [kg]
    fc.V_an    = 5.0;       % [L]     the tich khoang anode
    fc.V_ca    = 10.0;      % [L]     the tich khoang cathode
    fc.k_ca    = 6.8;       % [mol/(s*atm)] do mo van xa cathode
    fc.ASR_scale = 1.00;    % [-]     he so ASR (chuan = ban duoc hieu chinh)
    fc.Vmax_cell = 0.851;   % [V]     TRAN DIEN AP - xem muc 5
    fc.calibrated = true;   %         DA kiem chung bang du lieu ANL
case 'mirai2'
    % ---- Toyota Mirai II (2021). NGUON: Toyota FCB130 spec ------------
    fc.name    = 'Toyota Mirai II (FCB130) - NGOAI SUY tu Mirai I';
    fc.N_cell  = 330;       % [-]     [Toyota FCB130 spec]
    % ---------------------------------------------------------------
    % [SUA LOI C] A_cell KHONG con la con so tuy y
    % ---------------------------------------------------------------
    % Toyota KHONG cong bo dien tich hoat dong cua Mirai II. Ban cu dat
    % 291 cm^2 khong kem nguon. O day A_cell duoc XAC DINH bang mot rang
    % buoc ro rang, co the trich dan:
    %
    %   "Voi bo he so dien hoa da hieu chinh tren Mirai I (ANL), dien tich
    %    A_cell phai bang 295 cm^2 de stack 330 cell dat dung 128 kW o mat
    %    do dong 2.0 A/cm^2 - dung bang mat do dong ma ANL do duoc tai
    %    diem cong suat cuc dai cua Mirai I (470 A / 237 cm^2 = 1.98)."
    %
    % Chay fc_calibrate('mirai2') de tai lap con so nay va xem do nhay.
    fc.A_cell  = 295;       % [cm^2]  NGOAI SUY - xem lap luan tren
    fc.t_mem   = 8e-4;      % [cm]    8 um (do SEM tren MEA Mirai II)
    fc.P_rated = 128e3;     % [W]     [Toyota FCB130 spec]
    fc.I_max   = 590;       % [A]     = 2.0 A/cm^2 * 295 cm^2
    fc.m_stack = 52;        % [kg]    [Toyota FCB130 spec]
    fc.V_an    = 4.5;       % [L]
    fc.V_ca    = 9.0;       % [L]
    fc.k_ca    = 7.6;       % [mol/(s*atm)]
    fc.ASR_scale = 0.85;    % [-] flow-field the he 2 bo luoi 3D -> giam 15%
    fc.Vmax_cell = 0.850;   % [V]
    fc.calibrated = false;  %         NGOAI SUY - chua co du lieu do
otherwise
    error('fc_params: variant phai la ''mirai1'' hoac ''mirai2''.');
end

fc.J_rated = fc.I_max/fc.A_cell;              % [A/cm^2]
fc.V_cell_rated = fc.P_rated/(fc.N_cell*fc.I_max);

% =====================================================================
% 3. THAM SO DIEN HOA  (Amphlett / Mann semi-empirical)
%
%   V_cell = E_nernst - V_act - V_ohm - V_conc
%
%   xi1, xi4, ASR_C duoc HIEU CHINH BANG BINH PHUONG TOI THIEU tren
%   32 diem hieu suat xac lap do duoc cua ANL (4.4 ... 108.4 kW).
%   Ket qua (chay fc_calibrate('mirai1') de tai lap):
%       RMSE  = 14.1 mV/cell        MAPE(V) = 1.57 %
%       MAPE(hieu suat) = 1.57 %    sai lech lon nhat = 2.47 diem %
%       Do doc Tafel = 83.0 mV/decade   <-- trong dai ORR (60-120)
%       P(470 A) = 109.9 kW             <-- ANL do 110 kW
% =====================================================================
fc.xi1 = -0.941281;     % [V]      HIEU CHINH theo ANL
fc.xi3 =  7.6e-5;       % [V/K]    giu theo van lieu (Amphlett 1995)
fc.xi4 = -1.021091e-4;  % [V/K]    HIEU CHINH theo ANL
% xi2 KHONG phai hang so:
%   xi2 = 0.00286 + 0.0002*ln(A_cell) + 4.3e-5*ln(C_H2)
% (tinh truc tiep trong khoi Cell_Static)

fc.lambda_mem = 14;     % [-] do ngam nuoc mang (14 = bao hoa)
fc.ASR_C_base = 0.03957;% [Ohm*cm^2] dien tro dien tich rieng tiep xuc+GDL
                        %            HIEU CHINH theo ANL (Mirai 1)
fc.ASR_C  = fc.ASR_C_base*fc.ASR_scale;
fc.R_contact = fc.ASR_C/fc.A_cell;             % [Ohm]

% ---------------------------------------------------------------------
% [SUA LOI D] B_conc va J_max KHONG duoc "keo" de vua cong suat
% ---------------------------------------------------------------------
% Ban cu nang J_max tu 1.2 len 2.5 A/cm^2 chi de dat 128 kW, khien diem
% dinh muc nam o 82.5% mat do dong gioi han - phi vat ly.
% Nay ca hai duoc GIU THEO VAN LIEU. Du lieu ANL chi den J = 1.9 A/cm^2
% nen KHONG rang buoc duoc hai he so nay -> khong duoc phep fit chung
% (neu fit, chung se chay ve bien). Da kiem tra: dat chung tu do thi
% least-squares day J_max -> 5.0 va B -> 0.002, tuc la KHONG NHAN DANG
% DUOC. Vi vay co dinh:
fc.B_conc = 0.016;      % [V]      Amphlett/Correa
fc.J_max  = 3.0;        % [A/cm^2] mat do dong gioi han (PEMFC hien dai)
fc.J_leak = 0.002;      % [A/cm^2] dong ro / crossover -> khu ky di ln(0)

% ---------------------------------------------------------------------
% [SUA LOI G] DIEN DUNG LOP KEP - dong hoc dien
% ---------------------------------------------------------------------
% Ban cu: V_cell phan ung TUC THOI voi I. PEMFC that co lop kep dien tich
% voi hang so thoi gian tau = R_act*C_dl ~ 10-100 ms - dung dai bang thong
% cua bo dieu khien MPC/RL, khong the bo qua.
%   C_dl * dv_dl/dt = I - v_dl/R_a ,  R_a = (V_act+V_conc)/I_eff
%   V_cell = E_nernst - v_dl - I*R_ohm
% Xac lap: v_dl = V_act + V_conc  -> trung khop mo hinh tinh. [nhat quan]
fc.Cdl_sp = 0.030;      % [F/cm^2] dien dung lop kep rieng
fc.C_dl   = fc.Cdl_sp*fc.A_cell;               % [F]

% ---------------------------------------------------------------------
% TRAN DIEN AP CELL (Pt dissolution protection)
% ---------------------------------------------------------------------
% ANL do OCV stack = 315 V tren 370 cell = 0.851 V/cell. Mo hinh dien hoa
% cho OCV nhiet dong ~0.983 V/cell. Chenh lech KHONG phai loi mo hinh:
% Toyota CHU DONG gioi han dien ap cell (~0.85 V) de chong hoa tan Pt o
% dien the cao. Vi vay:
%     V_cell = min( E - v_dl - I*R_ohm , Vmax_cell )
% Voi Vmax_cell = 0.851 -> mo hinh cho dung 315 V. [KHOP ANL]
% fc.Vmax_cell da dat o muc 2.

% =====================================================================
% 4. [SUA LOI F] DUONG KHI - CATHODE CO N2, CO AP SUAT BAO HOA
%
%   Ban cu chi mo hinh p_O2 (khong co N2) va p_H2O khong bi chan boi ap
%   suat bao hoa -> o 600 A cho p_H2O = 0.63 atm trong khi p_sat(80 degC)
%   chi 0.474 atm (hoi qua bao hoa - phi vat ly). Ngoai ra p_H2O la bien
%   trang thai CHET (khong dung o dau).
%
%   Nay cathode co 3 bien trang thai p_O2, p_N2, p_H2O va:
%     - tong ap  p_ca = p_O2 + p_N2 + p_H2O
%     - dong ra qua van: n_out = k_ca*max(p_ca - p_amb, 0), chia theo
%       phan mol (dung mo hinh CSTR nhu Pukrushpan)
%     - hoi nuoc vuot p_sat(T) thi NGUNG TU va bi thao ra
% =====================================================================
fc.lambda_O2 = 2.0;     % [-] he so du oxy (cathode stoichiometry)
fc.lambda_H2 = 1.5;     % [-] he so du hydro TAI DAU VAO STACK (co tuan hoan)
fc.p_amb   = 1.0;       % [atm] ap suat hong xa
fc.RH_in   = 0.0;       % [-]   do am tuong doi khi vao (Mirai tu tao am)
fc.n_air_min = 0.05;    % [mol/s] luu luong khi toi thieu (may nen chay khong tai)
fc.k_cond  = 50.0;      % [mol/(s*atm)] toc do thao nuoc ngung tu
fc.J_ref   = 2.0;       % [A/cm^2] mat do dong tham chieu cho lich trinh ap suat

% Bo dieu ap hydro (anode). n_in = n_react/eta_fuel + K_reg*(p_ref - p_H2)
fc.K_reg     = 8.0;     % [mol/(s*atm)] he so bo dieu ap H2
fc.pH2_ref0  = 1.05;    % [atm] diem dat p_H2 khi khong tai
fc.pH2_refS  = 0.75;    % [atm] muc tang tu khong tai -> J_ref
fc.alpha_cross = 0.10;  % [-]   ty le nuoc tham qua mang ve anode
fc.k_purge   = 0.02;    % [mol/(s*atm)] xa anode khi vuot ap

% ---------------------------------------------------------------------
% [SUA LOI H] CAN BANG KHOI LUONG HYDRO
% ---------------------------------------------------------------------
% Ban cu bom vao 1.5x luong phan ung nhung chi tinh tieu thu 1.0x
% -> thieu 50%. Nay lambda_H2 = 1.5 la stoich TAI DAU VAO STACK, phan du
% duoc TUAN HOAN (Mirai co bom tuan hoan anode). Luong H2 TUOI thuc su
% tieu thu = luong phan ung / eta_fuel, trong do eta_fuel < 1 tinh den
% xa purge dinh ky va tham qua mang.
fc.eta_fuel = 0.98;     % [-] hieu suat su dung nhien lieu (purge+crossover)

% Chan an toan (chi tranh log(0), KHONG dung de che sai so)
fc.p_min = 0.02;        % [atm]
fc.p_max = 5.00;        % [atm]

% =====================================================================
% 5. MO HINH NHIET 2 NUT  (co ke nhiet mang theo khi thai)
%
%   C_st * dT_st/dt = Q_gen - Q_exh - UA_sc*(T_st - T_cl)
%   C_cl * dT_cl/dt = UA_sc*(T_st - T_cl) - UA_rad*(T_cl - T_amb)
%
%   Q_gen = I*N*(V_tn - V_cell)            [W]  (co so HOI NUOC - muc 1)
%   Q_exh = n_thai*Cp_gas*(T_st - T_amb)   [W]  <-- MOI, ban cu bo qua
%   UA_rad= UA_min + u_cool*(UA_max - UA_min)
% =====================================================================
fc.c_p_stack  = 865;    % [J/(kg*K)] nhiet dung rieng khoi stack
fc.C_stack    = fc.m_stack*fc.c_p_stack;       % [J/K]
fc.C_cool     = 35000;  % [J/K]  nhiet dung vong lam mat
fc.UA_sc      = 15000;  % [W/K]  dan nhiet stack -> coolant
fc.UA_rad_min = 40;     % [W/K]  van hang nhiet DONG, ket bi bypass hoan toan
                        %        (ban cu dat 200 -> o tai thap stack khong
                        %         the len toi 80 degC, khong khop thuc te)
fc.UA_rad_max = 5000;   % [W/K]  ket: bom + quat toi da
fc.T_amb      = 298.15; % [K]  (25 degC)
fc.T_init     = 298.15; % [K]
fc.T_target   = 353.15; % [K]  (80 degC)
fc.T_max      = 368.15; % [K]  (95 degC)

% Bo on nhiet PI (thay bo P cu - bo P co sai lech tinh ~1.2 K)
% u_cool = sat( Kp*e + xi , 0, 1 ),   dxi/dt = Ki*e ,  xi bi chan [0,1]
% >>> DAY LA CHO CAM MPC / RL VAO SAU NAY <<<
fc.Kp_cool = 0.08;      % [1/K]
fc.Ki_cool = 0.004;     % [1/(K*s)]

% =====================================================================
% 6. BOP - CONG SUAT KY SINH  (chi de XUAT RA, chua hoi tiep)
%
%   May nen khi doan nhiet:
%     P_comp = n_air*Cp*T_amb/eta_cm * ( (p_ca/p_amb)^0.286 - 1 )
%
%   eta_comp va P_pump duoc HIEU CHINH theo du lieu ANL:
%     - 15 diem cong suat may nen do duoc (trang 21) -> eta_comp = 0.376
%       (RMSE 0.52 kW tren dai 16 -> 105 kW)
%     - hieu suat he thong dinh 63.7% -> P_pump = 200 W
%   Kiem tra doc lap: eta_system @ 25% tai = 58.7% (ANL neu 58%).
% =====================================================================
fc.eta_comp  = 0.376;   % [-]   hieu suat gop may nen + dong co (theo ANL)
fc.gamma_air = 0.286;   % [-]   (k-1)/k cua khong khi
fc.P_pump    = 200;     % [W]   bom coolant + bom tuan hoan H2 (theo ANL)

% Cong thuc khop thuc nghiem cu (giu de doi chieu, P tinh bang kW)
fc.fit_a = 5e-5;        % [g/s/kW^2]
fc.fit_b = 0.0119;      % [g/s/kW]

% =====================================================================
% 7. CAU HINH MO PHONG
% =====================================================================
% Hang so thoi gian nhanh nhat: lop kep tau = R_a*C_dl.
%   Mirai1 @470 A: R_a = 0.42/470 = 8.9e-4 Ohm, C_dl = 7.11 F -> tau = 6.3 ms
% => buoc giai phai <= ~1 ms de ode4 on dinh va giai duoc dong hoc nay.
fc.Ts_solver = 1e-3;    % [s]  (ban cu 0.01 s -> KHONG giai duoc lop kep)
fc.StopTime  = 300;     % [s]
fc.Solver    = 'ode4';  % Runge-Kutta 4 buoc co dinh (tuong thich RL/HIL)

end

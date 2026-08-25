function out = batt_thermal_soh_fcn(t, I_pack, SOC, p)
%BATT_THERMAL_SOH_FCN  Mo hinh NHIET 1 nut + LAO HOA (SOH) pin - ban standalone.
%   Chay KHONG can Simulink. Tich phan Euler theo vector thoi gian dua vao.
%
%   out = batt_thermal_soh_fcn(t, I_pack, SOC)          % dung tham so mac dinh
%   out = batt_thermal_soh_fcn(t, I_pack, SOC, p)       % truyen struct tham so p
%
%   VAO:
%     t       [s]   vector thoi gian (Nx1), tang dan
%     I_pack  [A]   dong pack (Nx1), QUY UOC: >0 = XA, <0 = SAC
%     SOC     [-]   trang thai sac 0..1 (Nx1)
%     p       struct tham so (tuy chon) - xem phan MAC DINH ben duoi
%
%   RA (struct out):
%     .T_C        [degC] nhiet do pack theo thoi gian
%     .SOH_Q      [-]    SOH dung luong (1=moi, 0.8=EOL)
%     .Qloss_pct  [%]    tong % dung luong mat (cycle+calendar)
%     .R_ohm      [Ohm]  noi tro pack (tang theo lao hoa)
%     .Ah         [Ah]   throughput tich luy
%     tom tat: .T_max_C, .SOH_end, .Qloss_end_pct, .Ah_total
%
%   MO HINH:
%   (1) Nhiet 1 nut (lumped):  Cth*dT/dt = I^2*R - h*A*(T - Tamb)
%   (2) Cycle aging (Wang 2011): Qloss = B*exp(-Ea/(Rg*T))*Ah^z,
%       Ea = 31700 - 370.3*Crate [J/mol], z=0.55  (dang vi phan de tich luy online)
%   (3) Calendar aging: Qloss_cal = Bcal*exp(-Eacal/(Rg*T))*t^0.5
%   (4) R tang: R = R0*(1 + kR*Qloss/100)
%
%   LUU Y: he so goc (B,Ea,z) do tren LiFePO4 (Wang 2011). Cell cua ban la NCA
%   (NCR20700B) -> GIU nguyen cau truc, HIEU CHUAN lai B,Ea theo datasheet/bai NCA.

% ----------------------- THAM SO MAC DINH -----------------------
if nargin < 4, p = struct(); end
def = struct( ...
    'Q_pack_Ah', 32, ...        % dung luong pack [Ah] (80S8P: 4Ah*8P)
    'R0',        0.24, ...       % noi tro pack tham chieu @Tref [Ohm]
    'Ea_R',      20000, ...      % nang luong kich hoat cua R (Arrhenius) [J/mol]
    'T_ref',     298.15, ...     % nhiet do tham chieu [K]
    'Cth',       40000, ...      % tu nhiet pack = m*cp [J/K] (~40kg*1000)
    'hA',        60, ...         % he so tan nhiet h*A_surf [W/K]
    'T_amb_C',   25, ...         % nhiet do moi truong [degC]
    'T_init_C',  25, ...         % nhiet do pin ban dau [degC]
    'B_cyc',     10000, ...      % he so tien-mu cycle aging (~1500 full-cycle -> EOL; HIEU CHUAN!)
    'z',         0.55, ...       % so mu luat luy thua (Wang 2011)
    'Ea0',       31700, ...      % Ea cycle @0C-rate [J/mol] (Wang 2011)
    'kEa_C',     370.3, ...      % giam Ea theo C-rate [J/mol/C] (Wang 2011)
    'B_cal',     3000, ...       % he so tien-mu calendar (~3%/nam @25C; t tinh theo NGAY; HIEU CHUAN!)
    'Ea_cal',    24500, ...      % Ea calendar [J/mol]
    'kR',        2.0, ...        % he so R tang theo Qloss [-]
    'SOH_EOL',   0.80 );         % nguong het doi [-]
fn = fieldnames(def);
for i=1:numel(fn), if ~isfield(p,fn{i}), p.(fn{i}) = def.(fn{i}); end, end
Rg = 8.314;

% ----------------------- CHUAN BI -----------------------
t = t(:); I_pack = I_pack(:); SOC = SOC(:);
N = numel(t);
T_K   = zeros(N,1);  T_K(1) = p.T_init_C + 273.15;
Ah    = zeros(N,1);
Qcyc  = zeros(N,1);   % % mat do cycle
Qcal  = zeros(N,1);   % % mat do calendar
R_ohm = zeros(N,1);   R_ohm(1) = p.R0;
Tamb_K = p.T_amb_C + 273.15;

% ----------------------- TICH PHAN EULER -----------------------
for k = 1:N-1
    dt = t(k+1) - t(k);  if dt<=0, dt = 1e-3; end
    Tk = T_K(k);

    % --- Noi tro phu thuoc nhiet (Arrhenius) + lao hoa ---
    R_T = p.R0 * exp( (p.Ea_R/Rg) * (1/Tk - 1/p.T_ref) );      % [Ohm] theo nhiet
    Rk  = R_T * (1 + p.kR * (Qcyc(k)+Qcal(k))/100);            % + tang do lao hoa
    R_ohm(k) = Rk;

    % --- (1) NHIET 1 nut ---
    Qgen  = I_pack(k)^2 * Rk;                                  % [W] sinh nhiet Joule
    Qcool = p.hA * (Tk - Tamb_K);                             % [W] tan nhiet doi luu
    dT    = (Qgen - Qcool)/p.Cth;                             % [K/s]
    T_K(k+1) = Tk + dT*dt;

    % --- Throughput & C-rate ---
    dAh = abs(I_pack(k))*dt/3600;                            % [Ah]
    Ah(k+1) = Ah(k) + dAh;
    Crate = abs(I_pack(k))/p.Q_pack_Ah;                     % [1/h]

    % --- (2) CYCLE aging (dang vi phan cua Wang) ---
    Ea    = p.Ea0 - p.kEa_C*Crate;                          % [J/mol]
    fcyc  = p.B_cyc * exp(-Ea/(Rg*Tk));
    AhPrev= max(Ah(k), 1e-6);
    dQcyc = p.z * fcyc * AhPrev^(p.z-1) * dAh;               % [%]
    Qcyc(k+1) = Qcyc(k) + dQcyc;

    % --- (3) CALENDAR aging (theo can thoi gian, t tinh theo NGAY) ---
    tday  = max((t(k)-t(1))/86400, 1/86400);                % [ngay] thoi gian troi
    fcal  = p.B_cal * exp(-p.Ea_cal/(Rg*Tk));
    dQcal = 0.5 * fcal * tday^(-0.5) * (dt/86400);          % d/dt(t^0.5)=0.5 t^-0.5, dt->ngay
    Qcal(k+1) = Qcal(k) + dQcal;
end
R_ohm(N) = p.R0*(1 + p.kR*(Qcyc(N)+Qcal(N))/100);

% ----------------------- DAU RA -----------------------
Qtot = Qcyc + Qcal;
out.t         = t;
out.T_C       = T_K - 273.15;
out.Qloss_pct = Qtot;
out.SOH_Q     = 1 - Qtot/100;
out.R_ohm     = R_ohm;
out.Ah        = Ah;
out.Qcyc_pct  = Qcyc;
out.Qcal_pct  = Qcal;
% tom tat
out.T_max_C      = max(out.T_C);
out.SOH_end      = out.SOH_Q(end);
out.Qloss_end_pct= Qtot(end);
out.Ah_total     = Ah(end);
out.params       = p;

fprintf('[BATT] T_max=%.1f degC | Ah=%.1f | Qloss=%.4f%% (cyc %.4f + cal %.4f) | SOH=%.5f\n',...
    out.T_max_C, out.Ah_total, out.Qloss_end_pct, Qcyc(end), Qcal(end), out.SOH_end);
end

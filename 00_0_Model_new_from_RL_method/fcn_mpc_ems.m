function [P_fc_cmd_kW, P_batt_cmd_kW] = fcn_mpc_ems(P_demand_kW, SOC)
%#codegen
% ╔══════════════════════════════════════════════════════════════════╗
% ║  EMS MPC — Receding-Horizon DP  (MOT BUOC, NHAN QUA, deploy duoc) ║
% ║  Cau truc SONG SONG voi ems_rulebase_v12 / fcn_naecms_ecms:      ║
% ║  input hien tai (P_demand, SOC) + trang thai persistent -> P_fc.  ║
% ║  Moi lan goi:                                                     ║
% ║    (1) DU BAO demand tren H buoc (NHAN QUA - khong nhin tuong lai)║
% ║    (2) giai DP NGAN tren luoi SOC cuc bo (chi phi cuoi keo SOC    ║
% ║        ve ref -> charge-sustaining)                               ║
% ║    (3) tra P_fc cua buoc DAU, ap ngay -> "receding horizon".      ║
% ║  ONLINE that: giong RB/NAECMS o cho chi dung thong tin <= t.      ║
% ║  Khac RB/NAECMS o CHI PHI/buoc: giai 1 bai toan toi uu moi buoc.  ║
% ╚══════════════════════════════════════════════════════════════════╝
%
%   INPUT : P_demand_kW [kW] (cong suat yeu cau tai DC-bus, hien tai)
%           SOC         [-]  (0..1) trang thai sac hien tai (tu plant)
%   OUTPUT: P_fc_cmd_kW  [kW] lenh cong suat FC GROSS (khop fc_model/ecms_tables)
%           P_batt_cmd_kW[kW] = P_demand - P_fc  (Simulink tu tinh cung duoc)
%
%   LUU Y: day la mo hinh du bao NOI BO (OCV-approx, persistence). Plant thuc
%   (2-D LUT) van chinh xac hon; sai lech mo hinh la BINH THUONG voi MPC vi
%   chan troi truot tu hieu chinh moi buoc. Do do so voi DP/PMP se hoi kem
%   hon MPC-oracle (biet truoc that) - dung y nghia "MPC thuc te online".

%% ================================================================
%  BLOCK 1 — THAM SO
% ================================================================
DT       = 0.1;        % [s]  chu ky goi khoi (sample time). Chan troi tinh theo buoc nay.
H        = 30;         % [-]  so buoc chan troi (= 3.0 s). Tang H -> gan DP hon, dat hon.
NSL      = 21;         % [-]  so nut luoi SOC CUC BO trong chan troi
W_TERM   = 1.0e5;      % [g/(dSOC)^2] phat SOC cuoi chan troi -> charge-sustaining
SOC_REF  = 0.60;       % [-]  muc charge-sustaining
SOC_MIN  = 0.30;  SOC_MAX = 0.80;
PB_MIN   = -5.0;  PB_MAX  = 31.0;   % [kW] tran cong suat pin (= DP/PMP/Battery2D_Model.slx)
Q_NOM_C  = 115200.0;   % [C]  dung luong pack = 3600*Q_cell_Ah*N_parallel = 3600*4*8
K_PRED   = 0.0;        % [kW/s] du bao tuyen tinh: dem(i)=dem0 + K_PRED*(i-1)*DT.
                       %        0 = PERSISTENCE (giu gia tri hien tai). Thay bang
                       %        du bao SLMP -> P_demand de manh hon (van nhan qua).

%% ================================================================
%  BLOCK 2 — NAP BANG TRA MOT LAN (dong bang -> Flash khi codegen)
% ================================================================
persistent Pfc mH2 socg Vocg okinit
if isempty(okinit)
    if coder.target('MATLAB')
        d = load('ecms_tables.mat');
    else
        d = coder.load('ecms_tables.mat');
    end
    Pfc  = double(d.P_fc_grid(:)');      % [1xNu] gross kW  (tang dan)
    mH2  = double(d.mH2_grid_gps(:)');   % [1xNu] g/s  (Faraday, tai P_fc gross)
    socg = double(d.soc_grid(:)');       % [1xNs] moc SOC
    Vocg = double(d.Voc_grid(:)');       % [1xNs] Voc pack (V)
    okinit = true;
end
Nu = numel(Pfc);

%% ================================================================
%  BLOCK 2b — CHUAN HOA SOC  (SUA LOI FC=0 / cong suat am)
%  Khoi nay YEU CAU SOC dang PHAN DOAN [0,1] (vi SOC_REF=0.60). Neu
%  Simulink cap SOC dang % (vd 60) thi tu doi ve [0,1]. LY TUONG:
%  noi truc tiep tin hieu SOC_out_deci (fraction), KHONG phai SOC_out (%).
% ================================================================
if SOC > 1.5
    SOC = 0.01 * SOC;      % dau vao dang % -> doi ve [0,1]
end
if SOC < 0.0, SOC = 0.0; end
if SOC > 1.0, SOC = 1.0; end

%% ================================================================
%  BLOCK 3 — LUOI SOC CUC BO quanh SOC hien tai
% ================================================================
Imax = max(PB_MAX, -PB_MIN) * 1000.0 / 250.0;          % [A] chan tren dong (OCV floor 250V)
span = min(0.5, max(2e-3, 1.5 * Imax * H * DT / Q_NOM_C));
lo   = max(SOC_MIN, SOC - span);
hi   = min(SOC_MAX, SOC + span);
if hi <= lo, hi = lo + 1e-3; end        % bao ve: dam bao luoi hop le
sg   = zeros(1, NSL);
for n = 1:NSL
    sg(n) = lo + (hi - lo) * (n - 1) / (NSL - 1);
end

%% ================================================================
%  BLOCK 4 — DP LUI tren chan troi (du bao demand NHAN QUA)
%  J(node) = cost-to-go; khoi tao = chi phi cuoi (charge-sustaining)
% ================================================================
J = zeros(NSL, 1);
for n = 1:NSL
    J(n) = W_TERM * (sg(n) - SOC_REF)^2;
end
u_first = ones(NSL, 1);

for i = H:-1:1
    dem_kW = P_demand_kW + K_PRED * (i - 1) * DT;       % du bao demand buoc i (nhan qua)
    Jnew = J;   unew = u_first;                          % pre-size (codegen)
    for n = 1:NSL
        Voc_n = interp1_lin(socg, Vocg, sg(n));          % OCV(SOC) tai nut n
        bestJ = inf;  bestU = 1;
        for j = 1:Nu
            Pb_kW = dem_kW - Pfc(j);                      % pin ganh phan con lai (gross balance nhu DP/PMP)
            if (Pb_kW < PB_MIN) || (Pb_kW > PB_MAX)
                continue;                                 % ngoai tran cong suat pin
            end
            I_A    = (Pb_kW * 1000.0) / max(Voc_n, 1.0);  % OCV-approx: I = Pbatt/Voc
            soc_nx = sg(n) - I_A * DT / Q_NOM_C;           % coulomb thuan (khong Peukert)
            if soc_nx < SOC_MIN, soc_nx = SOC_MIN; end
            if soc_nx > SOC_MAX, soc_nx = SOC_MAX; end
            Jf   = interp1_lin(sg, J, soc_nx);             % cost-to-go tuong lai
            Jtot = mH2(j) * DT + Jf;                       % chi phi H2 buoc nay + tuong lai
            if Jtot < bestJ
                bestJ = Jtot;  bestU = j;
            end
        end
        Jnew(n) = bestJ;  unew(n) = bestU;
    end
    J = Jnew;  u_first = unew;    % sau vong i=1: u_first = chinh sach buoc DAU
end

%% ================================================================
%  BLOCK 5 — CHON CONTROL tai SOC hien tai (nut gan nhat) & OUTPUT
% ================================================================
dmin = inf;  j0 = 1;
for n = 1:NSL
    dd = abs(sg(n) - SOC);
    if dd < dmin
        dmin = dd;  j0 = n;
    end
end
uidx = u_first(j0);

P_fc_cmd_kW   = Pfc(uidx);
P_batt_cmd_kW = P_demand_kW - P_fc_cmd_kW;
end

% ================================================================
%  UTILITY — noi suy tuyen tinh 1-D (codegen-safe, kep bien)
% ================================================================
function yi = interp1_lin(x, y, xi)
    n = numel(x);
    if xi <= x(1)
        yi = y(1);  return;
    end
    if xi >= x(n)
        yi = y(n);  return;
    end
    k = n;
    for m = 2:n
        if xi <= x(m)
            k = m;  break;
        end
    end
    t  = (xi - x(k-1)) / (x(k) - x(k-1));
    yi = y(k-1) + t * (y(k) - y(k-1));
end

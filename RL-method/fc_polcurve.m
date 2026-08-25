function out = fc_polcurve(fc, I, T, th)
%FC_POLCURVE  Duong phan cuc XAC LAP giai tich cua mot cell.
%
%   out = FC_POLCURVE(fc, I)          T mac dinh = fc.T_target
%   out = FC_POLCURVE(fc, I, T)
%   out = FC_POLCURVE(fc, I, T, th)   th = [xi1 xi4 ASR_C] ghi de (dung
%                                     cho fc_calibrate)
%
%   I co the la vector. Tra ve struct cac vector cung kich thuoc:
%     out.V_cell  out.E  out.V_act  out.V_ohm  out.V_conc
%     out.V_stack out.P_W out.eta_stack out.J
%     out.pH2 out.pO2 out.pH2O out.p_ca out.n_air
%     out.mH2_gs  out.P_comp_W  out.P_net_W
%
%   PHUONG TRINH TRUNG TAM
%   ----------------------
%     V_cell = min( E_nernst - V_act - V_ohm - V_conc , Vmax_cell )
%
%     E_nernst = E0 + dEdT*(T-298.15) + (R*T/2F)*[ ln(pH2) + 0.5*ln(pO2) ]
%                ^^ he HOI NUOC: E0 = 1.18434 V, dEdT = -2.30e-4 V/K
%
%     V_act = -[ xi1 + xi2*T + xi3*T*ln(C_O2) + xi4*T*ln(I_eff) ]
%     V_ohm = J*( rho_m*t_mem + ASR_C )
%     V_conc= -B*ln(1 - J/J_max)
%
%   rho_m theo MANN et al. (2000) - KHONG phai Springer 1991:
%     rho_m = 181.6*[1 + 0.03*J + 0.062*(T/303)^2*J^2.5]
%             / { [lambda_mem - 0.634 - 3*J] * exp[4.18*(T-303)/T] }
%   (Springer 1991 cho dang khac: sigma = (0.005139*lam - 0.00326)*
%    exp[1268*(1/303 - 1/T)]. Ban cu ghi sai nguon - da sua.)
%
%   HIEU SUAT: dinh nghia GIONG HET ANL
%     eta_stack = P_dien / (mdot_H2 * LHV) = V_cell*eta_fuel / V_tn

if nargin < 3 || isempty(T),  T  = fc.T_target; end
if nargin < 4 || isempty(th), th = [fc.xi1, fc.xi4, fc.ASR_C]; end
xi1 = th(1);  xi4 = th(2);  ASR = th(3);

I = I(:).';  n = numel(I);
A = fc.A_cell;  F = fc.F;  R = fc.R_SI;
z = zeros(1,n);
out = struct('I',I,'J',z,'E',z,'V_act',z,'V_ohm',z,'V_conc',z,'V_cell',z, ...
             'V_stack',z,'P_W',z,'eta_stack',z,'pH2',z,'pO2',z,'pH2O',z, ...
             'p_ca',z,'n_air',z,'mH2_gs',z,'P_comp_W',z,'P_net_W',z,'V_uncapped',z);

for k = 1:n
    Ik = max(I(k), 0);
    [pH2, pO2, pW, p_ca, n_air] = fc_gas_ss(fc, Ik, T);

    % --- The Nernst (co so HOI NUOC) --------------------------------
    E = fc.E0 + fc.dEdT*(T - fc.T_std) + R*T/(2*F)*( log(pH2) + 0.5*log(pO2) );

    % --- Ton that kich hoat (Amphlett/Mann) -------------------------
    C_O2 = pO2/(5.08e6*exp(-498/T));            % [mol/cm^3]
    C_H2 = pH2/(1.09e6*exp(  77/T));            % [mol/cm^3]
    xi2  = 0.00286 + 0.0002*log(A) + 4.3e-5*log(max(C_H2,1e-12));
    I_eff= Ik + fc.J_leak*A;                    % [A] dong ro khu ky di ln(0)
    V_act= -( xi1 + xi2*T + fc.xi3*T*log(max(C_O2,1e-12)) + xi4*T*log(I_eff) );
    V_act= min(max(V_act, 0), 1.0);

    % --- Ton that ohm (Mann 2000) -----------------------------------
    J     = Ik/A;
    J_lim = (fc.lambda_mem - 0.634)/3 - 0.05;   % giu mau so duong
    Jc    = min(J, J_lim);
    num   = 181.6*(1 + 0.03*Jc + 0.062*(T/303)^2*Jc^2.5);
    den   = (fc.lambda_mem - 0.634 - 3*Jc)*exp(4.18*(T - 303)/T);
    rho_m = num/max(den, 0.05);                 % [Ohm*cm]
    V_ohm = J*( rho_m*fc.t_mem + ASR );         % [V]  (ASR tinh theo cm^2)

    % --- Ton that nong do -------------------------------------------
    V_conc = -fc.B_conc*log(max(1 - J/fc.J_max, 1e-3));

    Vun  = E - V_act - V_ohm - V_conc;
    Vc   = min(Vun, fc.Vmax_cell);              % TRAN dien ap chong hoa tan Pt
    Vc   = max(Vc, 0);

    % --- Tieu thu H2 va BOP -----------------------------------------
    mH2  = fc.N_cell*Ik/(2*F)*fc.M_H2/fc.eta_fuel;              % [g/s] H2 TUOI
    Pc   = n_air*fc.Cp_gas*fc.T_amb/fc.eta_comp * ...
           ( (p_ca/fc.p_amb)^fc.gamma_air - 1 );                % [W] may nen
    Pg   = fc.N_cell*Vc*Ik;

    out.J(k)=J; out.E(k)=E; out.V_act(k)=V_act; out.V_ohm(k)=V_ohm;
    out.V_conc(k)=V_conc; out.V_cell(k)=Vc; out.V_uncapped(k)=Vun;
    out.V_stack(k)=fc.N_cell*Vc; out.P_W(k)=Pg;
    out.eta_stack(k)=Vc*fc.eta_fuel/fc.V_tn;
    out.pH2(k)=pH2; out.pO2(k)=pO2; out.pH2O(k)=pW; out.p_ca(k)=p_ca;
    out.n_air(k)=n_air; out.mH2_gs(k)=mH2;
    out.P_comp_W(k)=Pc; out.P_net_W(k)=Pg - Pc - fc.P_pump;
end
end

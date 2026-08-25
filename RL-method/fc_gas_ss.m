function [pH2, pO2, pH2O_ca, p_ca, n_air] = fc_gas_ss(fc, I, T)
%FC_GAS_SS  Trang thai XAC LAP cua duong khi tai dong I [A], nhiet do T [K].
%
%   Dung cho fc_calibrate va fc_polcurve (tinh duong phan cuc giai tich).
%   Mo hinh Simulink KHONG dung ham nay - o do khi la bien trang thai that.
%   Ham nay va khoi Cathode_dpdt trong Simulink PHAI cho cung ket qua o
%   xac lap; fc_validate_ANL co kiem tra dieu do.
%
%   CATHODE (mo hinh CSTR - Pukrushpan et al. 2004)
%   -----------------------------------------------
%     n_air  = max( lambda_O2 * n_O2_react / 0.21 , n_air_min )   [mol/s]
%     n_O2 vao rong  = 0.21*n_air - N*I/(4F)
%     n_N2 vao       = 0.79*n_air
%     n_H2O vao rong = RH_in*p_sat*n_air + N*I/(2F)
%     n_ra = k_ca*(p_ca - p_amb), chia theo PHAN MOL cua khoang cathode
%
%   Xac lap khong ngung tu:  n_ra = tong dong vao rong = S
%       => p_ca = p_amb + S/k_ca ,  p_i = p_ca * (dong vao rong)_i / S
%
%   Neu p_H2O tinh ra > p_sat(T) thi hoi NGUNG TU: p_H2O bi kep = p_sat,
%   va p_ca duoc giai lai tu can bang cua rieng pha khi kho:
%       k_ca*(p_ca - p_amb)*(1 - p_sat/p_ca) = n_O2 + n_N2
%   (giai bang chia doi - khong can Optimization Toolbox)
%
%   ANODE
%   -----
%     Bo dieu ap H2 giu p_H2 bam theo lich trinh tai:
%       p_H2 = pH2_ref0 + pH2_refS * min(I/(J_ref*A), 1.2)

ps   = fc_psat(T);
nrO2 = fc.N_cell*max(I,0)/(4*fc.F);            % [mol/s] O2 phan ung
ngW  = fc.N_cell*max(I,0)/(2*fc.F);            % [mol/s] H2O sinh ra (cathode)

n_air = max(fc.lambda_O2*nrO2/0.21, fc.n_air_min);   % [mol/s] khong khi vao
nO2i  = 0.21*n_air - nrO2;                     % [mol/s] O2  vao rong
nN2i  = 0.79*n_air;                            % [mol/s] N2  vao
nWi   = fc.RH_in*ps/fc.p_amb*n_air + ngW;      % [mol/s] H2O vao rong

S     = nO2i + nN2i + nWi;
p_ca  = fc.p_amb + S/fc.k_ca;
pW    = p_ca*nWi/S;

if pW <= ps
    % --- khong ngung tu ---------------------------------------------
    pO2 = p_ca*nO2i/S;
    pH2O_ca = pW;
else
    % --- co ngung tu: kep p_H2O = p_sat, giai lai p_ca --------------
    f  = @(pc) fc.k_ca*(pc - fc.p_amb)*(1 - ps/pc) - (nO2i + nN2i);
    lo = fc.p_amb + ps + 1e-6;   hi = fc.p_amb + 50;
    if f(lo) > 0
        p_ca = lo;                              % truong hop suy bien
    else
        for k = 1:80                            % chia doi 80 lan -> ~1e-15
            mid = 0.5*(lo+hi);
            if f(mid) < 0, lo = mid; else, hi = mid; end
        end
        p_ca = 0.5*(lo+hi);
    end
    pH2O_ca = ps;
    pO2 = (p_ca - ps)*nO2i/(nO2i + nN2i);
end

pO2 = min(max(pO2, fc.p_min), fc.p_max);
pH2 = fc.pH2_ref0 + fc.pH2_refS*min(max(I,0)/(fc.J_ref*fc.A_cell), 1.2);
pH2 = min(max(pH2, fc.p_min), fc.p_max);
end

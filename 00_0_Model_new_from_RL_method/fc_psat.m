function p = fc_psat(T_K)
%FC_PSAT  Ap suat hoi bao hoa cua nuoc [atm] theo nhiet do [K].
%
%   Tuong quan chuan dung trong van lieu PEMFC (Springer et al. 1991,
%   duoc Pukrushpan et al. 2004 dung lai nguyen ven):
%
%     log10( p_sat[bar] ) = -2.1794 + 0.02953*Tc - 9.1837e-5*Tc^2
%                                                + 1.4454e-7*Tc^3
%     voi Tc = T - 273.15  [degC]
%
%   Doi sang atm: 1 bar = 0.986923 atm.
%
%   Kiem tra:  fc_psat(353.15) = 0.4608 atm   (80 degC, bang tra: 0.467 bar)
%              fc_psat(333.15) = 0.1962 atm   (60 degC)
%
%   DUNG DE LAM GI: [SUA LOI F] ban cu KHONG chan hoi nuoc theo ap suat
%   bao hoa nen o tai cao cho p_H2O = 0.63 atm > p_sat = 0.46 atm, tuc la
%   hoi qua bao hoa - phi vat ly. Nay phan vuot se NGUNG TU va bi thao ra.

Tc = min(max(T_K - 273.15, -20), 200);          % [degC] chan an toan
l  = -2.1794 + 0.02953*Tc - 9.1837e-5*Tc.^2 + 1.4454e-7*Tc.^3;
p  = (10.^l) * 0.986923;                        % [bar] -> [atm]
end

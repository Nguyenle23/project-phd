function [n_starts, pct_time_on, avg_on_duration_s] = count_fc_onoff(P_fc_kW, dt, varargin)
%COUNT_FC_ONOFF  Dem so lan Fuel Cell BAT (chuyen OFF->ON), dung nguong tre
% (Schmitt trigger, 2 nguong) tren tin hieu cong suat FC da log.
%
%   [n_starts, pct_on, avg_on_s] = count_fc_onoff(P_fc_kW, dt)
%   ... = count_fc_onoff(P_fc_kW, dt, 'P_on_kW', 1.0, 'P_off_kW', 0.5)
%
% INPUT
%   P_fc_kW : vector cong suat FC (kW) - dung CUNG mot tin hieu (vd
%             out.P_fc_out_kW, P_net) cho MOI phuong phap dang so sanh
%             (Rule-based, DP, XGBoost, RF...) de dam bao dem cong bang.
%   dt      : buoc thoi gian log [s] (vd 0.1)
%
% NAME-VALUE
%   'P_on_kW'  (mac dinh 1.0)  - nguong BAT: P > P_on  => coi la ON
%   'P_off_kW' (mac dinh 0.5)  - nguong TAT: P < P_off => coi la OFF
%   (giua P_off va P_on la "vung chet" khong doi trang thai)
%
% TAI SAO DUNG 2 NGUONG (khong dung 1 nguong don, vd P>0):
%   Neu chi dung 1 nguong, nhieu nho quanh muc nguong (ripple cua rate
%   limiter, sai so noi suy, dao dong tuc thoi trong tin hieu) se bi dem
%   thanh nhieu chu ky BAT/TAT "ao", thoi phong so lan khoi dong that.
%   Hai nguong tao mot vung tre (hysteresis) - dung Y HET nguyen tac ma
%   chinh EMS rule-based (ems_rulebase_v12, P_TH_ON/P_TH_OFF) da dung noi
%   bo - nen ket qua dem se on dinh va co the so sanh giua cac phuong
%   phap (bao gom ca cac thuat toan tuong lai KHONG co logic hysteresis
%   rieng, vd DP hay mot mo hinh ML thuan tuy - do la ly do PHAI dem tu
%   TIN HIEU DAU RA, khong dua vao bien trang thai noi bo cua tung
%   thuat toan, vi khong phai thuat toan nao cung co bien do).
%
% Y NGHIA KY THUAT: moi lan OFF->ON la mot chu ky khoi dong/tat may that
% cua FC - trong tai lieu ve do ben (durability) cua PEMFC oto, so lan
% start/stop la mot chi so quan trong gay lao hoa (carbon corrosion,
% membrane cycling) tuong duong hoac quan trong hon tong gio van hanh.
% Vi vay day la mot tieu chi so sanh THEM (ngoai H2 tieu thu) giua cac
% chien luoc dieu khien: mot thuat toan tiet kiem nhien lieu hon nhung
% bat/tat FC lien tuc co the KHONG thuc te trien khai vi lam giam tuoi
% tho stack.

p = inputParser;
addParameter(p,'P_on_kW', 1.0);
addParameter(p,'P_off_kW', 0.5);
parse(p, varargin{:});
P_on  = p.Results.P_on_kW;
P_off = p.Results.P_off_kW;
assert(P_off < P_on, 'P_off_kW phai nho hon P_on_kW de tao vung tre hop le.');

P_fc_kW = P_fc_kW(:);
N = numel(P_fc_kW);

state      = P_fc_kW(1) > P_on;
on_samples = false(N,1);
on_samples(1) = state;
n_starts = 0;

for i = 2:N
    if ~state && P_fc_kW(i) > P_on
        state = true;
        n_starts = n_starts + 1;
    elseif state && P_fc_kW(i) < P_off
        state = false;
    end
    on_samples(i) = state;
end

pct_time_on     = 100 * sum(on_samples) / N;
total_on_time_s = sum(on_samples) * dt;
if n_starts > 0
    avg_on_duration_s = total_on_time_s / n_starts;
else
    avg_on_duration_s = NaN;
end

fprintf('[FC ON/OFF] So lan khoi dong (OFF->ON): %d lan | FC ON: %.1f%% thoi gian chu ky | TB moi lan ON: %.1f s\n', ...
    n_starts, pct_time_on, avg_on_duration_s);
end

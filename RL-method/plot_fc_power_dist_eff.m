function stats = plot_fc_power_dist_eff(P_fc_kW, fc, varargin)
%PLOT_FC_POWER_DIST_EFF  Bieu do gon: histogram phan bo xac suat (%) cong
% suat FC (truc trai) chong len duong hieu suat he thong FC ly thuyet
% (truc phai), highlight vung hieu suat cao voi nhan % ngay tren hinh
% (dang bo cuc giong hinh mau nguoi dung cung cap, doi bang mau khac).
%
%   stats = plot_fc_power_dist_eff(P_fc_kW, fc)
%   stats = plot_fc_power_dist_eff(P_fc_kW, fc, 'MethodName','DP (replay)', ...
%               'P_on_kW', 1.0, 'EtaHighlight', 0.50, 'NBins', 24)
%
% INPUT
%   P_fc_kW : vector cong suat FC (kW) da log tu mo phong (out.P_fc_out_kW)
%             - day la P_net (sau BOP), dat nhan truc la "FC Stack Power"
%             theo yeu cau hien thi, nhung ban chat la cong suat NET dua
%             ra DC bus (khop voi eta_system o truc phai - xem ly do chon
%             eta_system thay vi eta_stack trong tra loi chat truoc do).
%   fc      : struct tra ve tu fc_params(...) - dung ve duong eta ly
%             thuyet qua fc_polcurve.m (CUNG mot nguon vat ly voi toan bo
%             du an).
%
% NAME-VALUE
%   'MethodName'    (mac dinh '')      - hien thi trong text annotation
%   'P_on_kW'       (mac dinh 1.0)     - loai mau FC OFF/idle khoi histogram
%   'EtaHighlight'  (mac dinh 0.50)    - nguong hieu suat de highlight
%   'NBins'         (mac dinh 24)      - so bin histogram
%   'NSweep'        (mac dinh 300)     - do phan giai duong eta ly thuyet
%
% OUTPUT
%   stats.pct_samples_above_threshold : % mau (khi FC ON) nam trong vung
%       eta_system > EtaHighlight (chinh la con so hien annotation tren hinh)
%   stats.P_band_high_eff_kW : [Nband x 2] cac khoang cong suat [kW] co
%       eta_system > EtaHighlight

p = inputParser;
addParameter(p,'MethodName','');
addParameter(p,'P_on_kW', 1.0);
addParameter(p,'EtaHighlight', 0.60);
addParameter(p,'NBins', 24);
addParameter(p,'NSweep', 300);
parse(p, varargin{:});
r = p.Results;

P_fc_kW      = P_fc_kW(:);
P_on_samples = P_fc_kW(P_fc_kW > r.P_on_kW);
assert(~isempty(P_on_samples), 'Khong co mau nao P_fc_kW > P_on_kW - kiem tra du lieu dau vao.');

% ---- 1. Duong hieu suat LY THUYET (static, tu fc_polcurve.m) ----
I_sweep  = linspace(0, fc.I_max, r.NSweep);
fc_sweep = fc_polcurve(fc, I_sweep, fc.T_target);

P_net_kW_sweep   = fc_sweep.P_net_W(:) / 1000;
eta_system_sweep = fc_sweep.P_net_W(:) ./ max(fc_sweep.mH2_gs(:)/1000 * fc.LHV_H2, 1e-9);

valid = (P_net_kW_sweep > 0) & (eta_system_sweep > 0) & (eta_system_sweep <= 1);
P_net_kW_sweep   = P_net_kW_sweep(valid);
eta_system_sweep = eta_system_sweep(valid);
[P_net_kW_sweep, ia] = sort(P_net_kW_sweep);
eta_system_sweep = eta_system_sweep(ia);

% ---- 2. Mau sac (khac bang mau cua hinh mau: teal / cam chay / xanh bac ha) ----
col_bar    = [0.16 0.49 0.55];   % teal - cot histogram
col_line   = [0.82 0.38 0.10];   % cam chay - duong hieu suat
col_shade  = [0.75 0.90 0.86];   % xanh bac ha nhat - vung highlight

% ---- 3. Ve ----
figure('Color','w','Position',[100 100 430 330]);

yyaxis left
% [SUA LOI] "h.Values" cua doi tuong Histogram la READ-ONLY (khong gan
% duoc truc tiep) - thay vi ep gia tri sau khi ve, tu tinh histcounts()
% roi ve bang bar() de CHU DONG kiem soat % hien thi, on dinh hon va
% khong phu thuoc vao thuoc tinh noi bo cua doi tuong Histogram.
Pmin = min(P_on_samples); Pmax = max(P_on_samples);
if Pmax <= Pmin   % [ON DINH] tranh loi neu tat ca mau FC-ON bang nhau (bin rong = 0)
    Pmax = Pmin + 1;
end
edges  = linspace(Pmin, Pmax, r.NBins+1);
counts = histcounts(P_on_samples, edges);
prob_pct = counts / sum(counts) * 100;         % [%] tong cac cot = 100%
centers  = edges(1:end-1) + diff(edges)/2;
bh = bar(centers, prob_pct, 1, 'FaceColor', col_bar, 'EdgeColor','none');
bh.FaceAlpha = 0.95;   % gan qua handle (on dinh hon truyen 'FaceAlpha' thang vao bar() o mot so ban MATLAB)
ylabel('Probability (%)', 'Color','k');
ax = gca; ax.YColor = 'k';
ylim_left = ax.YLim;

% ---- 4. Highlight vung eta_system > EtaHighlight (co the nhieu doan) ----
above  = eta_system_sweep > r.EtaHighlight;
dtrans = diff([false; above(:); false]);
starts = find(dtrans == 1);
ends   = find(dtrans == -1) - 1;

hold on;
for i = 1:numel(starts)
    Plo = P_net_kW_sweep(starts(i));
    Phi = P_net_kW_sweep(min(ends(i), numel(P_net_kW_sweep)));
    patch([Plo Phi Phi Plo], [ylim_left(1) ylim_left(1) ylim_left(2) ylim_left(2)], ...
        col_shade, 'FaceAlpha', 0.55, 'EdgeColor','none', 'HandleVisibility','off');
end
ax.YLim = ylim_left;

% ---- 5. Duong hieu suat (truc phai) ----
yyaxis right
plot(P_net_kW_sweep, eta_system_sweep, '-', 'Color', col_line, 'LineWidth', 2.0);
ylabel('Efficiency', 'Color','k');
ax.YColor = 'k';

xlabel('FC Stack Power (kW)');
box on; grid off;
set(gca, 'Layer','top', 'FontSize', 9, 'TickDir','out');

% ---- 6. Thong ke + annotation "High efficiency region: XX.X%" tren hinh ----
P_on_clip = min(max(P_on_samples, P_net_kW_sweep(1)), P_net_kW_sweep(end));
eta_at_sample = interp1(P_net_kW_sweep, eta_system_sweep, P_on_clip, 'linear');
stats.pct_samples_above_threshold = 100 * mean(eta_at_sample > r.EtaHighlight);
stats.P_band_high_eff_kW = [P_net_kW_sweep(starts), P_net_kW_sweep(min(ends, numel(P_net_kW_sweep)))];

if ~isempty(starts)
    Plo1 = P_net_kW_sweep(starts(1));
    txt_x = Plo1 + 0.04*diff(xlim);   % diff(xlim) thay vi range(xlim) - tranh phu thuoc Statistics Toolbox o ban MATLAB cu
    yyaxis left
    txt_y = ylim_left(2) * 0.80;
    label_line1 = 'High efficiency region:';
    label_line2 = sprintf('%.2f%%', stats.pct_samples_above_threshold);
    if ~isempty(r.MethodName)
        label_line1 = [r.MethodName ' - ' label_line1];
    end
    text(txt_x, txt_y, sprintf('%s\n%s', label_line1, label_line2), ...
        'FontWeight','bold', 'FontSize', 9, 'Color',[0.15 0.15 0.15], ...
        'VerticalAlignment','top');
end

fprintf('[FC Power-Eff] %s: %.2f%% cac mau FC-ON nam trong vung eta_system > %.0f%%\n', ...
    r.MethodName, stats.pct_samples_above_threshold, r.EtaHighlight*100);
end

function bp = batt_params(preset)
%BATT_PARAMS  Nguon tham so DUY NHAT cho pack pin Panasonic NCR20700B.
%
%   bp = BATT_PARAMS()          -> preset mac dinh '86S1P' (khop Toyota Mirai II)
%   bp = BATT_PARAMS('86S1P')  -> giong tren, viet ro rang
%   bp = BATT_PARAMS('80S8P')  -> cau hinh 80 noi tiep x 8 song song
%
%   Day la NGUON SU THAT DUY NHAT - moi block Simulink / script khac deu
%   phai doc tu day, khong duoc chep so tay vao noi khac. TOAN BO cong
%   thuc ben duoi deu viet TONG QUAT theo bp.N_series/bp.N_parallel, nen
%   chi can doi 2 dong nay (qua tham so preset) la moi dai luong pack
%   (dien ap, dong, nang luong, he so chuan hoa Peukert) tu dong tinh
%   lai dung, khong phai sua tay o nhieu noi.
%
%   LUU Y QUAN TRONG NEU DUNG PRESET '80S8P': day la cau hinh KHONG khop
%   thong so Toyota Mirai II thuc te (xem doi chieu ben duoi) - chi nen
%   dung cho muc dich rieng cua ban (vi du: yeu cau cua thay huong dan,
%   nghien cuu do nhay cau hinh pack, so sanh truoc/sau). Neu muc tieu la
%   mo phong dung xe Toyota Mirai II that, dung preset '86S1P' (mac dinh).
%
%   ============================================================
%   XAC NHAN DANH TINH CELL  (theo yeu cau doi chieu voi PDF that)
%   ============================================================
%   Cell: Panasonic/Sanyo NCR20700B (21700 hinh tru, hoa hoc NCA)
%   Nguon: "NCR20700B data sheet - Tentative", Automotive & Industrial
%          Systems Company of Panasonic Group / SANYO Electric Co., Ltd.
%          (ban PDF cong khai qua batteryspace.com/prod-specs)
%
%   So lieu GOC tu chinh datasheet nay (KHONG suy dien):
%     Dung luong danh dinh (rated, 20 C)      : 4000 mAh
%     Dung luong toi thieu / dien hinh (25 C) : 4050 / 4250 mAh
%     Dien ap danh nghia                      : 3.6 V
%     Sac: CC-CV, 4.20 V, dong chuan 2000 mA (0.5C), thoi gian chuan 180 min
%     Xa : thu nghiem lien tuc toi 4A/8A/12A/15A (1C/2C/3C/3.75C) den 2.5V
%     Khoi luong toi da                       : 63.0 g / cell
%     Nhiet do sac                            : 10 ... 45 degC
%     Nhiet do xa                             : -20 ... 60 degC
%
%   Ten bien MATLAB trong cac khoi Simulink hien tai la "NCR2070B_Batt"
%   (THIEU MOT SO 0 so voi ten that "NCR20700B"). Day chi la loi chinh ta
%   trong ten bien, KHONG anh huong tinh toan. GIU NGUYEN ten bien nay de
%   khong phai sua lai ~15 tham chieu bieu thuc trong cac khoi Gain/Constant
%   hien co (rui ro sua tay cao hon loi ich thuan tuy tham my). Neu muon
%   doi ten, xem huong dan o cuoi file build_FC_and_Batt patch.
%
%   ============================================================
%   XAC NHAN CAU HINH PACK  (86 noi tiep x 1 song song, KHONG PHAI 80S8P)
%   ============================================================
%   File du lieu cu "BATT_DATA_80S8P.mat" mo ta pack 80 noi tiep x 8 song
%   song (32 Ah, 204-333 V, 9.17 kWh) — CAU HINH NAY SAI so voi thiet ke
%   thuc te. Doi chieu voi thong so Toyota Mirai II cong bo:
%
%       Battery capacity   : 1.24 kWh
%       Power output       : 310.8 V
%       Battery capacity   : 4.0 Ah
%       Battery pack weight: 44.6 kg
%
%   Vi Q_cell (datasheet that) = 4.0 Ah TRUNG KHOP TUYET DOI voi dung
%   luong PACK cong bo (4.0 Ah) => N_PARALLEL = 1 (khong co nhanh song
%   song nao ca — day la mot module tro luc/assist cong suat nho, khong
%   phai pack nang luong lon kieu BEV).
%
%   Do voi N_series, thu cac gia tri lan can quanh V_pack/V_cell_danh_nghia:
%       Ns=84: V=302.4V (lech -2.70%)  E=1.210 kWh
%       Ns=85: V=306.0V (lech -1.54%)  E=1.224 kWh
%       Ns=86: V=309.6V (lech -0.39%)  E=1.238 kWh   <-- KHOP TOT NHAT
%       Ns=87: V=313.2V (lech +0.77%)  E=1.253 kWh
%       Ns=88: V=316.8V (lech +1.93%)  E=1.267 kWh
%
%   => N_series = 86, N_parallel = 1 khop ca BA con so Toyota cong bo
%      (dien ap sai lech 0.39%, nang luong sai lech <0.2%, dung luong
%      dung tuyet doi) — day la bang chung manh nhat co the co khi
%      khong co so lieu goc tu Toyota ve so luong cell chinh xac.
%
%   Kiem tra khoi luong: 86 cell x 0.063 kg = 5.42 kg (khoi luong CELL).
%   Pack cong bo 44.6 kg => phan vo/BMS/lam mat/day dan chiem ~39.2 kg
%   (~88% khoi luong pack). Ty le nay CAO nhung HOP LY cho mot module
%   cong suat nho, boc giap chac chan theo tieu chuan o to (khac han
%   pack BEV lon, noi ty le cell thuong 60-70%).
%
%   ============================================================
%   QUY UOC DON VI (giong fc_params.m de nhat quan toan du an)
%   ============================================================
%     Dien ap        : V        Dong dien      : A
%     Dien tro       : Ohm      Dung luong     : Ah
%     Cong suat      : W        Nang luong     : Wh
%     Nhiet do       : K        SOC            : [-] thap phan 0..1
%   ============================================================

% =====================================================================
% 1. DANH TINH CELL (Panasonic NCR20700B — so lieu GOC tu datasheet)
% =====================================================================
bp.cell_name   = 'Panasonic/Sanyo NCR20700B (21700, NCA)';
bp.cell_source = ['NCR20700B data sheet (Tentative), Automotive & Industrial ' ...
                   'Systems Company of Panasonic Group / SANYO Electric Co., Ltd.'];

bp.Q_cell_Ah_rated = 4.000;   % [Ah]  dung luong danh dinh @20degC (datasheet)
bp.Q_cell_Ah_min   = 4.050;   % [Ah]  dung luong toi thieu @25degC (datasheet)
bp.Q_cell_Ah_typ   = 4.250;   % [Ah]  dung luong dien hinh @25degC (datasheet)
bp.V_nom_cell      = 3.60;    % [V]   dien ap danh nghia (datasheet)
bp.V_chg_cell      = 4.20;    % [V]   dien ap sac toi da / cutoff tren (datasheet)
bp.V_dis_cutoff    = 2.50;    % [V]   dien ap cutoff xa (datasheet, tu do thi xa)
bp.m_cell_kg       = 0.063;   % [kg]  khoi luong toi da 1 cell (datasheet)

% --- Gioi han dong theo DATASHEET THAT (khong suy dien) --------------
bp.I_chg_cell_A  = 2.000;     % [A]   dong sac chuan CC-CV (0.5C) - datasheet
bp.I_dis_cell_A  = 15.00;     % [A]   dong xa lien tuc cao nhat co do thi
                              %       trong datasheet (4A/8A/12A/15A =
                              %       1C/2C/3C/3.75C). Mot so nguon ban
                              %       le (khong phai datasheet chinh
                              %       hang) neu 20A la gioi han tuyet doi
                              %       - CHUA co trong ban datasheet da
                              %       doi chieu, nen KHONG dung o day.
bp.T_chg_range_C = [10 45];   % [degC] nhiet do cho phep SAC (datasheet)
bp.T_dis_range_C = [-20 60];  % [degC] nhiet do cho phep XA (datasheet)

% =====================================================================
% 2. CAU HINH PACK — chon qua tham so preset (mac dinh '86S1P')
% =====================================================================
if nargin < 1 || isempty(preset), preset = '86S1P'; end
bp.preset = upper(preset);

switch bp.preset
    case '86S1P'
        % 86 noi tiep x 1 song song - KHOP thong so Toyota Mirai II that
        % (xem bang doi chieu Ns=84..88 va ly luan N_parallel=1 o duoi).
        bp.N_series   = 86;   % [-]
        bp.N_parallel = 1;    % [-]  KHONG co nhanh song song
    case '80S8P'
        % 80 noi tiep x 8 song song - cau hinh GOC trong file .mat cu,
        % KHONG khop thong so Toyota Mirai II (xem canh bao dau file).
        bp.N_series   = 80;   % [-]
        bp.N_parallel = 8;    % [-]
    otherwise
        error('batt_params: preset "%s" khong hop le. Dung ''86S1P'' hoac ''80S8P''.', preset);
end

bp.Q_cell_Ah  = bp.Q_cell_Ah_rated;         % dung cho tinh toan (gia tri "rated")
bp.Q_pack_Ah  = bp.Q_cell_Ah * bp.N_parallel;             % [Ah] = 4.0
bp.V_nom_pack = bp.V_nom_cell * bp.N_series;              % [V]  = 309.6
bp.V_max_pack = bp.V_chg_cell * bp.N_series;              % [V]  = 361.2
bp.V_min_pack = bp.V_dis_cutoff * bp.N_series;            % [V]  = 215.0
bp.E_pack_Wh  = bp.V_nom_pack * bp.Q_pack_Ah;              % [Wh] xap xi 1238

bp.m_pack_kg_toyota = 44.6;   % [kg] Toyota cong bo (ca vo/BMS/lam mat) - CHI dung de doi chieu, khong phai gia tri cua cau hinh 80S8P
bp.m_cells_kg       = bp.N_series*bp.N_parallel*bp.m_cell_kg;  % [kg] chi rieng cell

% --- Doi chieu voi spec Toyota Mirai II (in ra khi can, xem bt_build_data.m) --
% LUU Y: bang doi chieu nay LUON so voi Toyota Mirai II, bat ke preset nao
% dang chon. Voi preset '80S8P', ket qua se lech NHIEU (~7.4x nang luong,
% ~-7% dien ap) - day la CHU DICH, khong phai loi, de ban thay ro muc do
% sai khac neu chon dung cau hinh nay.
bp.toyota.E_kWh = 1.24;
bp.toyota.V_V   = 310.8;
bp.toyota.Q_Ah  = 4.0;
bp.toyota.m_kg  = 44.6;

% --- Gioi han dong PACK (viet tong quat theo N_parallel, dung duoc cho
%     ca hai preset) -----------------------------------------------------
bp.I_chg_pack_A = bp.I_chg_cell_A * bp.N_parallel;   % [A] 86S1P=2.0  | 80S8P=16.0
bp.I_dis_pack_A = bp.I_dis_cell_A * bp.N_parallel;   % [A] 86S1P=15.0 | 80S8P=120.0

% =====================================================================
% 3. HE SO PEUKERT — CHUAN HOA DUNG DON VI
% =====================================================================
%   Cong thuc Peukert chuan: t = C_p / I^k  (I la BOI SO cua dong tham
%   chieu, thuong la dong 1C dung khi do dung luong tren datasheet).
%   Neu ap truc tiep len dong PACK tho (nhu ban cu) thi ket qua phu
%   thuoc phi vat ly vao viec chon N_parallel — sua bang cach chuan hoa
%   theo dong 1C truoc khi lay mu, roi tra ve dung don vi dong dien:
%
%     I_norm = I_pack / I_ref          (khong thu nguyen)
%     I_for_SOC = sign(I_pack) * |I_norm|^k * I_ref   [A] - dung don vi
%
%   QUAN TRONG (loi da phat hien va sua khi mo rong sang preset 80S8P):
%   dong I_in di vao khoi Peukert trong Simulink la DONG PACK (lay tu
%   khoi "Switch Current", tinh tren OCV_Pack/R_..._Pack - xac nhan qua
%   wiring thuc te trong system_296.xml), KHONG PHAI dong tren 1 cell.
%   Vi vay dong tham chieu I_ref PHAI la "1C cua CA PACK", tuc la
%   Q_cell_Ah_rated * N_parallel, KHONG PHAI Q_cell_Ah_rated don thuan.
%   Voi preset 86S1P (N_parallel=1) hai cach tinh nay TRUNG NHAU mot
%   cach tinh co (4.0A = 4.0A), nen loi nay VO HINH cho toi khi mo rong
%   sang 80S8P (N_parallel=8): neu khong nhan them N_parallel, I_ref se
%   la 4.0A thay vi dung phai la 32A - lam sai lech he so chuan hoa
%   Peukert theo dung 8 lan.
bp.Peukert_k     = 1.10;                            % [-] he so Peukert (gia tri du kien ban dau)
bp.Peukert_I_ref = bp.Q_cell_Ah_rated * bp.N_parallel;   % [A] dong tham chieu = 1C CUA CA PACK

% =====================================================================
% 4. GIOI HAN SOC
% =====================================================================
bp.SOC_min = 0.0;
bp.SOC_max = 1.0;

% =====================================================================
% 5. MO RONG DUOI/TREN BANG DIEN TRO (UOC LUONG KY THUAT - CHUA CO
%    DU LIEU DO THAT, xem ghi chu). Bang R_Chg/R_Dis goc chi phu SOC
%    0.213 - 0.793. Them cac diem duoi/tren de tranh Clip phang tai
%    hai dau dai SOC, dung dang "hockey-stick" pho bien trong van lieu
%    Li-ion (dien tro tang manh gan het pin / gan day pin).
%    HE SO NHAN o day LA UOC LUONG KY THUAT, khong phai do dac.
%    Neu co du lieu HPPC that, THAY THE ngay cac diem nay.
% =====================================================================
bp.R_tail_lo_SOC    = [0.00, 0.10];   % [-] diem SOC them vao o duoi
bp.R_tail_lo_factor = [1.45, 1.15];   % [-] he so nhan len bien duoi hien co
bp.R_tail_hi_SOC    = [0.90, 1.00];   % [-] diem SOC them vao o tren
bp.R_tail_hi_factor = [1.10, 1.35];   % [-] he so nhan len bien tren hien co

% =====================================================================
% 6. FILE DU LIEU
% =====================================================================
% matfile_old LUON la file goc (dung lam nguon hinh dang OCV/R - xem
% bt_build_data.m), KHONG phu thuoc preset. matfile_new phu thuoc preset
% de hai cau hinh khong ghi de len nhau, dung tam so sanh truoc/sau.
bp.matfile_old = 'BATT_DATA_80S8P.mat';    % du lieu GOC (chua sua, N_series/N_parallel sai so voi Toyota) - GIU LAM BACKUP, KHONG XOA, KHONG GHI DE
switch bp.preset
    case '86S1P'
        bp.matfile_new = 'BATT_DATA_86S1P.mat';        % du lieu DA SUA, khop Toyota Mirai II
    case '80S8P'
        bp.matfile_new = 'BATT_DATA_80S8P_FIXED.mat';  % du lieu 80S8P nhung DA SUA cac loi vat ly (Peukert I_ref, mo rong bang R, ExtrapMethod...) - KHAC voi matfile_old (file tho, chua sua gi)
end
bp.struct_name = 'NCR2070B_Batt';          % GIU NGUYEN ten bien (xem ghi chu dau file)

end

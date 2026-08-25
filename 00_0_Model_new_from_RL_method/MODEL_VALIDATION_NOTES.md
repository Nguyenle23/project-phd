# FCHEV Simulink Models — Tài liệu Validation & Ghi chú kỹ thuật

> **Mục đích:** Ghi lại chi tiết cấu trúc, tham số, công thức, cách hoạt động, điểm mạnh/yếu và
> hướng cải thiện của 5 mô hình Simulink, dùng làm (1) nguồn viết bài báo IEEE journal và
> (2) file context cho AI hỏi–đáp về hệ thống.
>
> **Đối tượng nghiên cứu:** Fuel Cell Hybrid Electric Vehicle (FCHEV), lấy cảm hứng từ Toyota Mirai II.
> **Trọng tâm bài báo (novelty):** Energy Management Strategy (EMS). Giai đoạn hiện tại: *validate mô
> hình đúng vật lý & logic trước khi xây thuật toán tối ưu (MPC/RL).*
>
> **Cách validate:** Phân tích tĩnh (static analysis) toàn bộ cấu trúc block, tham số `.mat`, mã
> MATLAB Function/Stateflow + tính toán kiểm chứng vật lý bằng Python. *Chưa* chạy mô phỏng động
> trong Simulink (xem `validate_fchev.m` kèm theo để chạy tại máy có MATLAB).
>
> **Ngày lập:** 2026-08-03. **Đơn vị chính:** SI, trừ nơi ghi rõ (áp suất khoang FC dùng `atm`).

---

## 0. Bản đồ file & kiến trúc tổng thể

| File | Vai trò | Ghi chú |
|---|---|---|
| `TransmissionModel.slx` | Động lực học dọc xe + motor/inverter + hộp số | Sinh công suất điện DC yêu cầu `P_demand` |
| `BatteryModel.slx` | Pin Li-ion 80S8P (cell NCR20700B) | Rint model + giới hạn dòng theo datasheet |
| `FuelCellModel.slx` | PEMFC động (Mirai II, 330 cell) | Điện hóa + khí + nhiệt + lớp kép |
| `Full_FCHEVModel.slx` | Tích hợp 4 model + EMS rule-based + driving cycle | Mô hình "tổng" để mô phỏng toàn diện |
| `Full_FCHEV_PwrSplit_FIXED.slx` | Bản backup/biến thể của model tổng | Kiểm tra trùng lặp trước khi dùng |
| `BATT_DATA_80S8P_FIXED.mat` | Dữ liệu pin (Specs, OCV, R_Dis, R_Chg) | Load trước khi chạy Battery/Full |
| `FC_InverseLookup_N330.mat` | LUT nghịch Power→Current cho FC (330 cell, **khuyến nghị**) | Load trước khi chạy FC/Full |
| `FC_InverseLookup.mat` | LUT nghịch **CŨ** (max ~802 kW — sai scale) | ⚠️ Không dùng cho Mirai II |
| `Veh_Data.mat` | Bản đồ tổn hao/hiệu suất motor & inverter, breakpoints | Load trước khi chạy Transmission/Full |

**Luồng tín hiệu trong `Full_FCHEVModel`:**

```
Driving Cycle (WLTC/NEDC)  ->  v, a
        |
        v
Physical Transmission  ->  P_demand_kW (điện DC tại bus)   [gồm tổn hao motor+inverter+hộp số]
        |
        v
EMS Rule-based (ems_rulebase_v12)  ->  P_fc_cmd_kW , P_batt_cmd_kW = P_demand - P_fc_cmd
        |                                   |
        v                                   v
1D LUT Power->Current (FC_LUT)         Battery Model 80S8P (Rint + clamp dòng)
   -> I_fc (sat 0..600A)                    -> V_batt, I_batt, SOC, P_feasible
        v
FuelCell Model (điện hóa động)  -> P_net, mH2, eta
```

**Quy ước dấu công suất:** `P_demand > 0` = xe cần kéo (traction); `P_demand < 0` = phanh tái sinh
(regen). Pin nhận phần bù: `P_batt = P_demand − P_fc` (âm ⇒ pin sạc).

---

## 1. Dữ liệu (.mat) — giá trị thực đã trích xuất

### 1.1 `BATT_DATA_80S8P_FIXED.mat` → struct `NCR2070B_Batt`

**Specs (cấu hình pack 80S8P, cell Panasonic/Sanyo NCR20700B 21700 NCA):**

| Tham số | Giá trị | Đơn vị | Ghi chú |
|---|---|---|---|
| `N_series` | 80 | – | số cell nối tiếp |
| `N_parallel` | 8 | – | số nhánh song song |
| `Q_cell_Ah` | 4 | Ah | dung lượng 1 cell |
| `V_nom_pack` | 288 | V | = 3.6 V/cell × 80 |
| `V_max_pack` | 336 | V | = 4.2 V/cell × 80 |
| `V_min_pack` | 200 | V | = 2.5 V/cell × 80 |
| `I_dis_pack_A` | 120 | A | xả liên tục = 15 A/cell × 8 |
| `I_chg_pack_A` | 16 | A | sạc CC-CV = 2 A/cell × 8 (0.5C) |
| `Peukert_k` | 1.1 | – | hệ số Peukert |
| `Peukert_I_ref` | 32 | A | = Q_cell × N_parallel (dòng 1C pack) |

**Dẫn xuất:** Q_pack = 32 Ah; **E_pack ≈ 9.22 kWh**; C-rate xả 120A = **3.75C**; C-rate sạc = **0.5C**.

**Bảng tra (lookup):**
- `OCV.SOC` (73 điểm, 0→1) ↔ `OCV.Val` (điện áp **cell**, 2.546 → 4.163 V).
- `R_Dis.SOC` / `R_Dis.Val` (47 điểm): nội trở xả **cell**, ~24.3 mΩ vùng giữa, tăng ở 2 biên.
- `R_Chg.SOC` / `R_Chg.Val`: nội trở sạc **cell**, ~22.3 mΩ vùng giữa.

> ⚠️ **Cảnh báo trung thực (ghi trong `note` của file):**
> - Đường OCV là **ước lượng**, *chưa* đối chiếu đường OCV đo thực của NCR20700B (datasheet công khai
>   chỉ có đường xả có tải). Nên số hóa đường xả 1C trong datasheet và bù sụt áp do R để tách OCV chính xác hơn.
> - Nội trở vùng `SOC ∈ [0.213, 0.793]` là dữ liệu gốc; **hai đầu là ước lượng kỹ thuật (nhân hệ số), KHÔNG phải đo**.
>   Nên thay bằng dữ liệu **HPPC** thật khi có điều kiện.

### 1.2 `FC_InverseLookup_N330.mat` → struct `FC_LUT` (KHUYẾN NGHỊ)

| Trường | Giá trị |
|---|---|
| `Power_bp` | 601 điểm, 0 → **129.59 kW** (công suất gross stack) |
| `Current_table` | 0 → 600 A (dòng tương ứng) |
| `N_cell` | 330 |
| `A_cell_cm2` | 295 |
| `T_op_K` | 353.15 (80 °C) |
| `note` | "Toyota Mirai II thật (khuyến nghị)" |

Đây là **LUT nghịch**: vào công suất FC mong muốn → ra dòng điện setpoint (dùng ở model tổng, sau đó bão hòa 0–600 A).

⚠️ `FC_InverseLookup.mat` (bản cũ) có `Power_bp` tới **802 kW** — sai scale (dùng nhầm sẽ cho dòng FC sai hoàn toàn). **Chỉ dùng bản N330.**

### 1.3 `Veh_Data.mat` — bản đồ motor/inverter

- `BP_Speed`: 241 điểm, 1 → 12001 rpm (breakpoint tốc độ).
- `BP_Torque`: 301 điểm, 0 → 300 Nm (breakpoint mô-men).
- `Table_LossINV` (301×241): tổn hao inverter [W], 34.8 → 2423 W.
- `Table_LossTM` (301×241): tổn hao motor [W], ~0 → 11 960 W.
- `DesizingEffMTPA`: `Eff_TM` (đỉnh **97.9%**), `Eff_INV` (đỉnh **99.4%**), các thành phần tổn hao
  (đồng `LossTM_COP`, sắt `LossTM_IRON`), `Te_WmMax` (đường bao mô-men: 300 Nm ở tốc thấp → 113 Nm ở tốc cao).
- Thiết kế theo MTPA (Maximum Torque Per Ampere). Motor peak ~300 Nm / ~12000 rpm.

---

## 2. TransmissionModel — Động lực học dọc xe + truyền động

### 2.1 Tham số vật lý (từ block Constant)

| Tham số | Ký hiệu | Giá trị | Đơn vị |
|---|---|---|---|
| Khối lượng xe | m | 2000 | kg |
| Hệ số cản khí động | C_d | 0.3 | – |
| Diện tích cản chính diện | A_f | 2.23 | m² (ghi chú có phương án 1.93) |
| Mật độ không khí | ρ_air | 1.2 | kg/m³ |
| Hệ số cản lăn | C_rr | 0.01 | – (ghi chú phương án 0.015) |
| Độ dốc | θ | 0 (sin(15°) có sẵn nhưng ×0) | rad |
| Gia tốc trọng trường | g | 9.80665 | m/s² |
| Bán kính bánh xe | R_wheel | 0.37 | m |
| Tỉ số truyền cuối | N_g | 11.691 | – |
| Hiệu suất hộp số | η_g | 0.95 | – |

### 2.2 Công thức (road load equation)

Lực cản tổng tại bánh xe:

```
F_road = ½·ρ_air·C_d·A_f·v²  +  C_rr·m·g·cos θ  +  m·g·sin θ  +  m·a
         (aero drag)            (rolling)          (grade)       (inertia)
```

- Mô-men bánh xe: `T_wheel = F_road · R_wheel`
- Mô-men motor: `T_motor = T_wheel / (N_g · η_g)` (khi kéo); regen xử lý ở nhánh riêng
  (`New Motoring/Regen Function`, `Torque_Motor_GearSplit`).
- Tốc độ motor: `ω_motor = (v / R_wheel) · N_g`; đổi rpm bằng gain `30/π`.
- Công suất cơ: `P_mech = T_motor · ω_motor`.
- Tổn hao motor & inverter tra 2D LUT `Table_LossTM(BP_Torque, BP_Speed)`, `Table_LossINV(...)`.
- Công suất điện DC bus: `P_elec_DC = P_mech + P_loss_TM + P_loss_INV` (đơn vị đổi ×1/1000 sang kW).

### 2.3 Cách hoạt động
Vào `v, a` (từ driving cycle) → tính lực cản → mô-men & tốc độ bánh → quy về trục motor qua hộp số
→ tra tổn hao motor/inverter theo điểm làm việc (T, ω) → cộng ra công suất điện DC. Các subsystem
lõi (`SFunction`) là MATLAB Function đã biên dịch cho tách mô-men/hộp số & hàm motoring/regen.

### 2.4 Điểm mạnh
- Road load đầy đủ 4 thành phần, đúng chuẩn động lực học dọc.
- Tổn hao motor+inverter dùng **bản đồ 2D thực nghiệm** (MTPA), chính xác hơn nhiều so với hiệu suất hằng số.
- Có đường bao mô-men–tốc độ (`Te_WmMax`) → phản ánh giới hạn thực của máy điện.

### 2.5 Điểm yếu / rủi ro
- **Độ dốc = 0** (chỉ đường bằng). Không đánh giá được leo dốc/xuống dốc → nên tham số hóa θ theo cycle.
- `A_f`, `C_rr` có 2 phương án trong comment (2.23/1.93; 0.01/0.015) → **cần chốt 1 bộ** và trích nguồn.
- Khối lượng 2000 kg là **khối lượng cố định** — chưa tính khối lượng hành khách/tải, chưa có quán tính
  quay tương đương (rotational inertia của bánh + rotor). Có thể thêm hệ số quán tính khối lượng (mass factor 1.03–1.1).
- Regen giới hạn nằm ở nhánh riêng (S-function biên dịch) → cần xác nhận giới hạn mô-men regen & ma sát cơ khí.

---

## 3. BatteryModel — Pin Li-ion 80S8P (Rint equivalent circuit)

### 3.1 Kiến trúc
Mô hình **Rint (nội trở đẳng hiệu)** cấp pack, quy đổi từ cell:
- OCV pack = OCV_cell(SOC) × `N_series` (Gain10).
- R pack = R_cell(SOC) × `N_series / N_parallel` (Gain11/13). R xả/sạc tách riêng (`R_Dis`, `R_Chg`).
- SOC bằng **coulomb counting** (Integrator2), tụ = `Q_cell_Ah`, hệ số 3600 (Ah↔As), bão hòa `SOC ∈ [0,1]`.
- Hiệu chỉnh **Peukert** trước khi tích phân SOC.

### 3.2 Công thức lõi

**(a) Giải dòng từ công suất (Rint, closed-form)** — block `Fcn`:
```
P = V·I ,  V = OCV − I·R   ⇒   R·I² − OCV·I + P = 0
I = ( OCV − sqrt( OCV² − 4·R·P ) ) / (2·R)
```
Cài đặt thực (chống nghiệm ảo khi P vượt P_max):
```
I = ( u1 − sqrt( 0.5·((u1²−4·u2·u3) + |u1²−4·u2·u3|) ) ) / (2·u2)
  với u1 = OCV, u2 = R, u3 = P
```
Biểu thức `0.5·(x+|x|) = max(x,0)` đảm bảo trong căn không âm. **Đúng vật lý.**

**(b) Peukert** — `fcn_Process_Peukert(I_in, k, I_ref)`:
```
if I_in > 0 (xả):  I_for_SOC = (I_in / I_ref)^k · I_ref     % k=1.1, I_ref=32A
else       (sạc):  I_for_SOC = I_in                          % không áp Peukert
```
> Sửa lỗi so bản cũ: chuẩn hóa theo dòng tham chiếu để **đúng thứ nguyên** và **độc lập với N_parallel**.

**(c) Giới hạn dòng vật lý** — `Current_Limit_Clamp(...)`: lấy `min` của 2 ràng buộc độc lập:
```
Xả:  I_dis_limit = min( I_dis_rated(=120A) , max(0, (OCV − V_min_pack)/R_dis) )
Sạc: I_chg_limit = min( I_chg_rated(=16A)  , max(0, (V_max_pack − OCV)/R_chg) )
I_batt_real = clamp( I_raw , −I_chg_limit , +I_dis_limit )
P_feasible  = ( |I_batt_real − I_raw| < 0.01 )   % cờ báo lệnh bị cắt (cho EMS/RL)
```
Ràng buộc điện áp mô phỏng hành vi **CC-CV** thật (dòng sạc tự giảm khi gần đầy để không vượt 4.2 V/cell).

### 3.3 Số liệu kiểm chứng (tính từ dữ liệu thật)

| SOC | OCV cell | OCV pack | R pack (xả) | P_max xả @120A |
|---|---|---|---|---|
| 20% | 3.344 V | 267.5 V | 247 mΩ | **32.1 kW** |
| 50% | 3.607 V | 288.6 V | 236 mΩ | **34.6 kW** |
| 60% | 3.713 V | 297.0 V | 241 mΩ | **35.6 kW** |
| 80% | 3.911 V | 312.9 V | 257 mΩ | **37.5 kW** |

### 3.4 Điểm mạnh
- Quy đổi cell→pack đúng (điện áp ×Ns, nội trở ×Ns/Np).
- Giải dòng dạng đóng (không lặp) → nhanh, ổn định số.
- Giới hạn dòng **kép** (datasheet + điện áp headroom) rất sát vật lý; có cờ `P_feasible` cực kỳ hữu ích cho EMS/RL.
- OCV & R **phụ thuộc SOC** (không hằng số); R xả/sạc tách riêng.
- Peukert được sửa đúng thứ nguyên.

### 3.5 Điểm yếu / rủi ro
- **Mô hình Rint, chưa có động học RC (Thevenin 1–2 nhánh)** → thiếu phân cực quá độ (transient
  polarization), đáp ứng áp khi tải biến thiên nhanh sẽ *cứng* hơn thực tế.
- **Không có mô hình nhiệt pin** → R, OCV không phụ thuộc nhiệt độ; bỏ qua sinh nhiệt I²R và ảnh hưởng nhiệt tới khả dụng.
- **OCV và R hai đầu SOC là ước lượng**, chưa hiệu chuẩn HPPC → sai số ở vùng SOC thấp/cao.
- **Không mô hình lão hóa (SOH, capacity fade, resistance growth)** → không đánh giá độ bền/tuổi thọ.
- **Công suất khả dụng rất khiêm tốn (~32–37 kW)** dù năng lượng lớn (9.22 kWh): pin *energy-heavy nhưng
  power-limited* do giới hạn xả 3.75C. **Sạc chỉ 0.5C (~4.8 kW)** → giới hạn nghiêm trọng khả năng thu hồi regen (xem §5).
- Peukert dùng cho pin Li-ion là **gần đúng** (Peukert vốn cho chì-axit); nên nêu rõ là hiệu chỉnh kinh nghiệm.

---

## 4. FuelCellModel — PEMFC động (Toyota Mirai II, 330 cell)

Đây là mô hình **điện hóa động đa vật lý** (không phải chỉ lookup), gồm 6 khối tương tác: điện áp cell
(tĩnh), lớp kép điện tích (động), khí anode, khí cathode, cân bằng công suất, và nhiệt 2 nút.

### 4.1 Tham số chung
`N_cell = 330`, `A_cell = 295 cm²`, `T_op = 353.15 K (80°C)`, `F = 96485 C/mol`, `LHV_H2 = 119.96 MJ/kg`.
Cơ sở nhiệt động: **hơi nước** (water vapor), nhất quán giữa khối điện áp và khối nhiệt.

### 4.2 Khối `Cell_Static` — các đại lượng tĩnh (Amphlett/Mann)

**Thế Nernst (cơ sở hơi nước):**
```
E = E0 + dE/dT·(T − 298.15) + (R·T)/(2F)·[ ln(p_H2) + 0.5·ln(p_O2) ]
E0 = 1.18448 V ,  dE/dT = −2.3e−4 V/K
```
**Tổn hao kích hoạt (activation, Amphlett 1995):**
```
V_act = −[ ξ1 + ξ2·T + ξ3·T·ln(C_O2) + ξ4·T·ln(I_eff) ]
C_O2 = p_O2 / (5.08e6·exp(−498/T)) ,  C_H2 = p_H2 / (1.09e6·exp(77/T))   [mol/cm³]
ξ2 = 0.00286 + 0.0002·ln(A) + 4.3e−5·ln(C_H2)
ξ1 = −0.941281 (hiệu chỉnh ANL), ξ3 = 7.6e−5, ξ4 = −1.021e−4 (hiệu chỉnh ANL)
I_eff = I + J_leak·A  (J_leak = 0.002 A/cm², dòng rò/crossover → khử ln(0) bằng vật lý, không clamp cứng)
```
**Tổn hao ohm (điện trở màng, Mann et al. 2000):**
```
ρ_m = 181.6·[1 + 0.03·J + 0.062·(T/303)²·J^2.5] / { [λ_mem − 0.634 − 3·J]·exp[4.18·(T−303)/T] }
R_ohm = (ρ_m·t_mem + ASR_C) / A_cell
t_mem = 0.0008 cm, λ_mem = 14, ASR_C = 0.03363 Ω·cm² (tiếp xúc+GDL, hiệu chỉnh)
```
**Tổn hao nồng độ (concentration):**
```
V_conc = −B·ln( 1 − J/J_max ) ,  B = 0.016 V, J_max = 3 A/cm²
```
**Điện trở tương đương nhánh hoạt hóa (cho lớp kép):** `R_act = (V_act + V_conc)/I_eff`.

### 4.3 Khối `DL_dvdt` — động học lớp kép điện tích (double-layer)
```
C_dl · dv_dl/dt = I_eff − v_dl / R_act        C_dl = 8.85 F (= 0.03 F/cm² × 295), I_leak = 0.59 A
```
Ở **xác lập**: `v_dl → I_eff·R_act = V_act + V_conc` ⇒ mô hình động **trùng** mô hình tĩnh (nhất quán).
Hằng số thời gian τ = R_act·C_dl ≈ 8 ms @590A → vài giây khi không tải (nằm trong băng thông MPC/RL).

### 4.4 Khối `Cell_Assemble` — ghép điện áp cell
```
V_ohm  = I·R_ohm  (tức thời, không qua tụ)
V_cell = min( E_nernst − v_dl − V_ohm , Vmax_cell )        Vmax_cell = 0.85 V
```
> Trần `Vmax_cell = 0.85 V` mô phỏng việc Toyota **chủ động giới hạn điện áp cell** để chống hòa tan Pt ở
> điện thế cao (cơ chế suy giảm chính của xúc tác Pt/C). Nhờ đó OCV stack khớp ~315 V của ANL.

### 4.5 Khí Anode `Anode_dpdt` (2 trạng thái: p_H2, p_H2O_an)
Khí lý tưởng `dp/dt = (R·T/V)·dn/dt`, **R = 0.08206 L·atm/(mol·K)**, V_an = 4.5 L, η_fuel = 0.98.
```
n_react   = N·I/(2F)                              (H2 tiêu thụ)
n_H2_fresh = max( n_react/η_fuel + K_reg·(p_ref − p_H2) , 0 )   (bộ điều áp H2, K_reg=8)
dp_H2/dt   = (RT/V)·( n_H2_fresh − n_react − n_purge·x_H2 )
```
Có mô hình purge, crossover nước qua màng, ngưng tụ theo áp suất hơi bão hòa p_sat(T).

### 4.6 Khí Cathode `Cathode_dpdt` (3 trạng thái: p_O2, p_N2, p_H2O_ca) — CSTR (Pukrushpan 2004)
```
n_O2_react = N·I/(4F) ,  n_H2O_gen = N·I/(2F)
n_air = max( λ_O2·n_O2_react/0.21 , n_air_min )    λ_O2 = 2 (hệ số dư oxy), V_ca = 9 L, k_ca=7.6
dp_i/dt = (RT/V_ca)·( n_in,i − n_react,i − n_out·x_i )    (thành phần ra = thành phần trong bình)
```
Có N2 (không phản ứng), ngưng tụ hơi nước khi vượt p_sat. p_sat theo Springer 1991/Pukrushpan.

### 4.7 Cân bằng công suất `Power_Balance`
```
V_stack = N·V_cell ;  P_gross = V_stack·I
mH2 = N·I/(2F)·M_H2 / η_fuel                          (g/s, H2 tươi; M_H2=2.01588)
P_comp = n_air·Cp·T_amb/η_comp · [ (p_ca/p_amb)^0.286 − 1 ]   (máy nén, đoạn nhiệt; η_comp=0.376)
P_net  = P_gross − P_comp − P_pump   (P_pump = 200 W)
η_stack  = P_gross / (mH2·LHV) ;  η_system = P_net / (mH2·LHV)     (cơ sở LHV, giống ANL)
```

### 4.8 Nhiệt 2 nút `Thermal_dTdt` + `Thermostat` (PI)
```
Nút stack:   C_st·dT_st/dt = Q_gen − Q_exh − UA_sc·(T_st − T_cl)     C_st = 44980 J/K
Nút coolant: C_cl·dT_cl/dt = UA_sc·(T_st − T_cl) − UA_rad·(T_cl − T_amb)   C_cl = 35000 J/K
Q_gen = I·N·max(V_tn − V_cell, 0)   với V_tn = 1.2531 V (thế nhiệt trung tính, cơ sở hơi nước)
Q_exh = n_exh·Cp·(T_st − T_amb)     (nhiệt mang đi bởi khí thải — MỚI so bản cũ)
UA_rad = UA_min + u_cool·(UA_max − UA_min)   UA_min=40, UA_max=5000 W/K
```
Bộ ổn nhiệt **PI có anti-windup**, `T_target = 353.15 K (80°C)`, Kp=0.08, Ki=0.004.
> `u_cool ∈ [0,1]` chính là **biến điều khiển nhiệt** — khối `Thermostat` được thiết kế để **thay bằng
> MPC/RL** mà không đụng phần còn lại của mô hình.

### 4.9 Số liệu kiểm chứng đường phân cực (từ LUT N330)

| I (A) | J (A/cm²) | P_gross (kW) | V_stack (V) | V_cell (V) |
|---|---|---|---|---|
| 50 | 0.17 | 13.6 | 272.7 | 0.826 |
| 100 | 0.34 | 26.3 | 263.1 | 0.797 |
| 200 | 0.68 | 50.3 | 251.6 | 0.762 |
| 300 | 1.02 | 72.9 | 242.9 | 0.736 |
| 400 | 1.36 | 93.9 | 234.8 | 0.711 |
| 500 | 1.69 | 113.1 | 226.1 | 0.685 |
| 600 | 2.03 | **129.6** | 216.0 | 0.654 |

**Nhận xét:** đường phân cực (0.83→0.65 V/cell) và mật độ công suất đỉnh ~1.33 W/cm² **rất khớp** Mirai II
thực (stack 128 kW, 330 cell, ~1.3 W/cm²). Mô hình vật lý hợp lý.

### 4.10 Điểm mạnh
- **Mô hình điện hóa đầy đủ 3 loại tổn hao** (activation/ohmic/concentration) theo Amphlett–Mann có trích nguồn.
- **Đa vật lý & động**: điện + khí (áp suất từng thành phần) + nhiệt + lớp kép → mô phỏng được quá độ thật.
- **Nhất quán năng lượng**: cùng cơ sở hơi nước cho E0/V_tn ⇒ cân bằng nhiệt đóng, so sánh trực tiếp với ANL.
- **Thiết kế sẵn cho điều khiển nâng cao**: `u_cool` (nhiệt) là điểm cắm MPC/RL; nhiều biến trạng thái đo được.
- Có dòng rò/crossover xử lý ln(0) bằng vật lý; trần điện áp chống hòa tan Pt (khớp hành vi thật của Toyota).
- Số hóa khớp Mirai II (128 kW, 330 cell, 1.3 W/cm²).

### 4.11 Điểm yếu / rủi ro
- **Nhiều tham số đã "hiệu chỉnh theo ANL"** (ξ1, ξ4, ASR_C…) → cần nêu rõ quy trình hiệu chuẩn & mức sai số
  (RMSE đường phân cực) để bảo vệ trong phần validation của bài báo.
- **Chưa mô hình hóa lão hóa/suy giảm FC** (mất diện tích Pt, xuống cấp màng) → không đánh giá độ bền dài hạn.
- **Quản lý nước (water management) đơn giản hóa**: RH_in = 0 (khí vào khô), λ_mem = 14 hằng số (không
  theo độ ẩm cục bộ) → chưa mô phỏng ngập úng (flooding)/khô màng (drying) chi tiết.
- **Máy nén/BOP đơn giản**: η_comp = 0.376 gộp, không có động học máy nén/manifold riêng → đáp ứng khí có thể *nhanh* hơn thực.
- Trần `Vmax_cell = 0.85 V` là biện pháp kỹ thuật; cần biện luận rõ trong bài báo (không phải OCV nhiệt động ~0.98 V).
- **Chưa ghép quá độ khởi động lạnh (cold start)** và độ trễ làm ẩm.

---

## 5. Full_FCHEVModel — Tích hợp + EMS rule-based

### 5.1 Kiến trúc & giá trị chốt
- `SOC_init = 0.6` (Constant1); driving cycle từ **Driving Cycle Blockset** (mask có WLTC, NEDC…).
- FC: `P_fc_cmd → 1D LUT (FC_LUT) → I_fc → Saturation [0, 600 A] → FuelCell Model`.
- Battery: nhận `P_batt_cmd`; logging đầy đủ ra workspace (`To Workspace*`).

### 5.2 EMS `ems_rulebase_v12(P_demand_kW, SOC) → [P_fc_cmd, P_batt_cmd]`

Chiến lược **charge-sustaining** với máy trạng thái on/off + lọc + rate-limit. Tham số (đã tune, giá trị lẻ gợi ý dùng optimizer):

| Nhóm | Tham số | Giá trị |
|---|---|---|
| Giới hạn FC | P_FC_MAX / P_FC_MIN_ON | 100 / 5 kW |
| SOC | TARGET / LOW / HIGH | 60.11 / 55.58 / 62.11 % |
| SOC gain | K_SOC | 2.67 |
| On/Off demand | P_TH_ON / P_TH_OFF | 6.08 / 1.47 kW |
| Lọc demand | TAU_FC | 1.065 s |
| Rate limit | RATE_UP / RATE_DOWN | 17.87 / 12.78 kW/s |
| Timer tối thiểu | MIN_ON / MIN_OFF | 9416 / 3344 bước (×1e-3 s = 9.42 / 3.34 s) |
| Power band FC | LOW / HIGH | 14.86 / 54.12 kW |

**Logic (rút gọn):**
1. LPF demand: `p_lpf = (1−α)·p_lpf + α·max(P_demand,0)`, `α = DT/TAU_FC`.
2. Bật FC nếu (đủ thời gian off) VÀ (`SOC < SOC_LOW` HOẶC `p_lpf > P_TH_ON`).
3. Tắt FC nếu (đủ thời gian on) VÀ `p_lpf < P_TH_OFF` VÀ (`SOC > SOC_HIGH` HOẶC `SOC ≥ SOC_TARGET`).
4. Setpoint: `P_fc_base = p_lpf + K_SOC·(SOC_TARGET − SOC)`, kẹp vào `[P_FC_MIN_ON, min(P_FC_BAND_HIGH, P_FC_MAX)]`;
   nếu SOC rất thấp (emergency) cho phép `1.2·P_fc_base`.
5. Rate limiter đồng nhất (up/down) → `p_fc_out`.
6. Xuất: `P_fc_cmd = p_fc_out`, `P_batt_cmd = P_demand − P_fc_cmd`.

### 5.3 Điểm mạnh
- Cấu trúc rõ ràng, tách khối, **charge-sustaining** hợp lý; có hysteresis + min on/off timer chống chattering.
- Lọc + rate-limit bảo vệ FC khỏi biến thiên đột ngột (tốt cho độ bền FC).
- FC chạy trong **power band hiệu quả** (14.9–54.1 kW), tránh vùng công suất thấp kém hiệu suất.
- Có cờ `P_feasible` từ pin để tầng trên biết lệnh có bị cắt (thuận lợi cho RL/MPC học ràng buộc).
- Là **baseline chuẩn** để so sánh với thuật toán tối ưu (đúng định hướng novelty EMS).

### 5.4 Điểm yếu / rủi ro (quan trọng cho bài báo)
- ⚠️ **Nghẽn công suất pin:** `P_batt_cmd = P_demand − P_fc_cmd` không bị giới hạn ở tầng EMS. Khi tăng tốc mạnh
  (P_demand có thể >100 kW) và FC bị rate-limit/capped ở 100 kW, phần bù dồn lên pin — nhưng pin **chỉ xả
  được ~32–37 kW**. Clamp dòng pin sẽ cắt lệnh (`P_feasible=0`) → **thiếu công suất bánh xe**. Cần kiểm tra
  bằng mô phỏng và cân nhắc đưa giới hạn pin vào EMS (feed-forward split có ràng buộc).
- ⚠️ **Thu hồi regen bị bóp nghẹt:** khi phanh, `P_batt_cmd` rất âm nhưng pin **chỉ sạc 0.5C (~4.8 kW)** →
  phần lớn năng lượng phanh **bị lãng phí** (không có nơi hấp thụ; FC không nhận ngược). Đây là điểm yếu lớn về
  fuel economy — nên (a) tăng giới hạn sạc, (b) thêm siêu tụ, hoặc (c) điều phối regen trong EMS.
- **Comment lệch giá trị:** trong code ghi "5 kW/s"/"6 kW/s" nhưng biến thực RATE_UP=17.87, RATE_DOWN=12.78 →
  dọn comment để tránh nhầm khi viết bài.
- **Tham số EMS lẻ (60.1066, 55.5778…)** gợi ý đã tune bằng optimizer nhưng **quy trình chưa ghi lại** → cần
  tài liệu hóa (hàm mục tiêu, cycle, phương pháp) để bảo vệ trong bài báo.
- **Không có thành phần dự báo/khấu hao FC** trong hàm mục tiêu → khó lập luận về độ bền; đây chính là khoảng
  trống cho MPC/RL (novelty).
- Cần xác nhận **model tổng load đúng `FC_InverseLookup_N330.mat`** (không phải bản 802 kW).

---

## 6. Validation vật lý — Tổng hợp (mức độ tin cậy)

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| Road load equation | ✅ Đúng | 4 thành phần chuẩn, tham số hợp lý |
| Motor/inverter loss map | ✅ Đúng | bản đồ MTPA thực, đỉnh 97.9%/99.4% |
| Battery cell→pack scaling | ✅ Đúng | V×Ns, R×Ns/Np |
| Battery Rint solver | ✅ Đúng | nghiệm đóng của R·I²−OCV·I+P=0 |
| Battery current clamp | ✅ Đúng, sát vật lý | min(datasheet, voltage-headroom) |
| Battery OCV/R hai đầu SOC | ⚠️ Ước lượng | note trong .mat — cần HPPC |
| FC polarization curve | ✅ Khớp Mirai II | 0.65–0.83 V/cell, 1.33 W/cm², 129.6 kW |
| FC năng lượng nhất quán | ✅ Đúng | cùng cơ sở hơi nước E0/V_tn |
| FC tham số hiệu chỉnh ANL | ⚠️ Cần nêu quy trình | ξ1, ξ4, ASR_C tuned |
| EMS charge-sustaining | ✅ Hợp lý | hysteresis+timer+rate limit |
| EMS ràng buộc công suất pin | ⚠️ Rủi ro | pin ~35 kW vs demand có thể >100 kW |
| Regen capture | ⚠️ Yếu | sạc 0.5C giới hạn ~4.8 kW |

**Kết luận validation:** Cả 4 mô hình con **đúng về vật lý và logic** ở mức baseline nghiên cứu. Ba vấn đề
cần đối chiếu bằng **mô phỏng động** (dùng `validate_fchev.m`): (1) cân bằng công suất khi tăng tốc mạnh,
(2) lượng regen bị cắt, (3) sai số đường phân cực FC so ANL.

---

## 7. Hướng cải thiện (định hướng bài báo IEEE)

### 7.1 Battery (ưu tiên)
1. **Nâng cấp lên Thevenin 1–2 RC** (thêm động học phân cực quá độ): cải thiện độ chính xác đáp ứng áp khi
   tải biến thiên nhanh — quan trọng cho EMS thời gian thực. Nhận dạng tham số RC từ HPPC.
2. **Hiệu chuẩn OCV & nội trở bằng HPPC thật** (thay vùng ước lượng ở 2 đầu SOC).
3. **Thêm mô hình nhiệt pin** (1 nút RC nhiệt): R(SOC,T), OCV(T), sinh nhiệt I²R → khả dụng phụ thuộc nhiệt.
4. **Mô hình lão hóa (SOH)**: capacity fade + resistance growth theo throughput/nhiệt → phục vụ mục tiêu độ bền.
5. **Xem lại chiến lược sạc**: 0.5C quá thấp cho regen; cân nhắc tăng giới hạn sạc động theo SOC/nhiệt, hoặc
   ghép **siêu tụ (supercapacitor)** cho đỉnh công suất/regen (FC+Batt+SC là hướng novelty mạnh).
6. **Cân đối lại power/energy**: pin 9.22 kWh nhưng chỉ ~35 kW → hoặc tăng khả năng xả (cell power-type),
   hoặc dùng năng lượng lớn này cho chế độ plug-in/blended (mở rộng phạm vi nghiên cứu).

### 7.2 Fuel Cell (ưu tiên)
1. **Mô hình quản lý nước & màng chi tiết** (λ_mem theo độ ẩm, RH khí vào >0, flooding/drying) → ảnh hưởng
   trực tiếp hiệu suất và độ bền.
2. **Mô hình suy giảm FC (degradation)**: mất ECSA của Pt theo số chu kỳ điện thế cao & tải động → **liên kết
   trực tiếp với EMS** (EMS giảm cycling ⇒ kéo dài tuổi thọ) — đây là *câu chuyện novelty* rất mạnh cho IEEE.
3. **Động học máy nén + manifold khí** (thay η_comp gộp) → mô phỏng đáp ứng oxy/áp cathode thực hơn, quan
   trọng khi tải tăng nhanh (oxygen starvation).
4. **Ghép nhiệt FC vào EMS**: dùng `u_cool` như biến điều khiển đồng thời với power split (multi-objective).
5. **Báo cáo hiệu chuẩn**: công bố RMSE đường phân cực mô hình vs ANL/thực nghiệm để tăng độ tin cậy.

### 7.3 EMS (novelty chính)
1. **Đưa ràng buộc công suất/dòng pin & FC vào bài toán split** (không để pin gánh vượt khả năng).
2. **Baseline → tối ưu**: dùng rule-based v12 làm baseline, so với **ECMS / Pontryagin (PMP) / DP (offline
   benchmark)**, rồi **MPC** và **RL (DDPG/SAC/PPO)** — bám đúng trọng tâm bài báo.
3. **Hàm mục tiêu đa tiêu chí**: `min` (tiêu hao H2 + phạt cycling FC [độ bền] + phạt lệch SOC + phạt vi phạm
   ràng buộc). Tận dụng cờ `P_feasible` và biến suy giảm FC.
4. **Đồng điều khiển nhiệt–năng lượng** (u_cool + split) — hiếm trong literature, dễ tạo đóng góp mới.
5. **Tài liệu hóa quy trình tune** v12 (optimizer, cycle, seed) để tái lập.

---

## 8. Checklist trước khi chạy mô phỏng (quan trọng)

1. Load **đúng 4 biến** vào workspace trước khi chạy: `NCR2070B_Batt` (từ `BATT_DATA_80S8P_FIXED.mat`),
   `FC_LUT` (từ **`FC_InverseLookup_N330.mat`** — KHÔNG dùng bản 802 kW), và `Veh_Data.mat` (BP_Speed,
   BP_Torque, Table_LossINV, Table_LossTM, DesizingEffMTPA).
2. Kiểm tra `Full_FCHEVModel` và `Full_FCHEV_PwrSplit_FIXED` — xác định bản nào là "chính thức" (tránh chạy nhầm bản cũ).
3. Xóa/cập nhật cache `Full_FCHEVModel.slxc` và thư mục `slprj` nếu đổi tham số/model reference.
4. Chọn driving cycle trong block **Driving Cycle** (WLTC/NEDC…) và chốt để so sánh nhất quán.
5. Solver: FC có hằng số thời gian ~ms (lớp kép) → dùng solver biến bước (ode23t/ode15s) hoặc bước cố định đủ nhỏ.

---

## 9. Gợi ý mô tả cho bài báo IEEE (khung mô hình)

- **Vehicle & powertrain:** longitudinal dynamics (road load 4 thành phần) + MTPA-based motor/inverter loss
  maps (peak η 97.9%/99.4%), single-speed reduction (N_g=11.691, η=0.95), m=2000 kg.
- **Battery:** 80S8P pack of Panasonic NCR20700B (21700 NCA), 288 V nom / 9.22 kWh, Rint equivalent-circuit
  với SOC-dependent OCV & tách R xả/sạc, coulomb counting + Peukert, giới hạn dòng kép (datasheet 120 A xả /
  16 A sạc + voltage-headroom CC-CV emulation).
- **Fuel cell:** 330-cell PEMFC (A=295 cm², 80 °C) theo Mirai II, mô hình điện hóa động Amphlett–Mann
  (activation/ohmic/concentration) + double-layer dynamics + anode/cathode gas dynamics (CSTR, Pukrushpan) +
  2-node thermal với PI coolant control; peak 129.6 kW @1.33 W/cm² (khớp Mirai II 128 kW).
- **EMS baseline:** rule-based charge-sustaining v12 (state machine on/off + demand LPF + rate limiter +
  SOC feedback), SOC target 60%, FC power band 14.9–54.1 kW, FC ≤ 100 kW.
- **Proposed (novelty):** thay khối `Thermostat`/`Rule-based` bằng MPC/RL, tối ưu H2 + độ bền FC + SOC,
  có ràng buộc công suất/dòng pin & FC; benchmark với ECMS/DP.

---

*Ghi chú: Tài liệu này dựa trên phân tích tĩnh cấu trúc `.slx` + dữ liệu `.mat` (2026-08-03). Các số liệu
đường phân cực FC và công suất pin được tính trực tiếp từ dữ liệu thật. Cần chạy `validate_fchev.m` trong
MATLAB để xác nhận 3 vấn đề động: cân bằng công suất khi tăng tốc, regen bị cắt, và sai số hiệu chuẩn FC.*

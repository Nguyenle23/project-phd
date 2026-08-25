# NA-ECMS cho FCHEV (Toyota Mirai II) — Tổng hợp toàn bộ công việc

**Dự án:** Chiến lược quản lý năng lượng (EMS) real-time cho xe pin nhiên liệu lai
(FCHEV), triển khai trên ECU sản xuất **Woodward MotoHawk ECM-5554** (MPC5554
80 MHz, 64 KB RAM, 2 MB Flash), kiểm chứng HIL bằng **dSPACE MicroLabBox 1202**
qua CAN, dựng bằng **MATLAB/Simulink** (2026a → R2017a để codegen).

**Mục tiêu:** tối thiểu tiêu thụ H₂ trong khi giữ **charge-sustaining** (SOC_end
trong dải [0.55, 0.65]), chạy được **real-time** trên ECU.

---

## 1. Hành trình: từ RL sang NA-ECMS

Hướng đầu tiên là **học tăng cường (TD3, "MARS-EMS")**. Sau nhiều vòng, RL không
vượt được bộ điều khiển rule-based đã tinh chỉnh tay: biên lợi ích mỏng, huấn luyện
dễ phân kỳ (critic loss bùng nổ), và điểm vận hành FC dao động mạnh (bất lợi độ bền).
Nút thắt gốc được phát hiện: **thiếu giới hạn dòng sạc pin (16 A = 0.5C)** trong mô
hình Python khiến SOC lệch ~25% so với Simulink — đã sửa (kẹp dòng sạc/xả trong
`battery.py`), đưa sai lệch closed-loop về < 2%.

Kết luận chiến lược: đổi sang **Neural-Adaptive ECMS (NA-ECMS)** — kết hợp lý thuyết
điều khiển tối ưu (PMP/ECMS) với học sâu, giữ tính real-time và ổn định của học có
giám sát.

---

## 2. Phương pháp NA-ECMS

Ba bước:

1. **Sinh nhãn (offline):** với mỗi cửa sổ lái, dùng **PMP shooting** (chia đôi trên
   costate `s`) tìm `s*` sao cho charge-sustaining → `s*` là **nhãn costate tối ưu**.
2. **Học (offline):** mạng nơ-ron nhỏ **10→8→1** hồi quy `s*` từ đặc trưng cửa sổ
   (thống kê tải + dự báo SLMP). Costate **liên tục**, khác các hướng phân loại rời
   rạc (PMP-DCR 4 lớp).
3. **Điều khiển (online, real-time):**
   - mỗi **1 s**: cửa sổ lùi 300 s → NN → `ŝ`, rồi phản hồi SOC kiểu A-ECMS:
     `s_eff = clip(ŝ + Kp·(SOC_ref − SOC), 1.2, 2.2)`.
   - mỗi **0.1 s**: cực tiểu Hamiltonian tức thời
     `argmin_j [ ṁ_H2(j) + s_eff·P_batt_eff(j)/LHV ]` (kẹp giới hạn sạc 16 A) → P_fc.

**Ba trụ novelty:** (T1) costate **liên tục** học bằng DL > rời rạc; (T2) đặc trưng
dự báo **SLMP** nhẹ (ma trận 21×21, 1.76 kB) nằm trong top-3 quan trọng; (T3) triển
khai được trên **ECU sản xuất** (RAM/Flash/WCET thực).

---

## 3. Pipeline & kiểm chứng plant

Plant Python (fc_model + battery 2D-LUT + giới hạn sạc 16 A) đã đối chiếu Simulink ở
mức linh kiện (FC: sai số dòng < 0.0023 A; battery 2D-LUT) và **closed-loop** sau khi
sửa giới hạn sạc. 15 chu trình lái; tập test giữ riêng **ArtUrb / US06 / WLTC3**.

---

## 4. Kết quả từng Phase (đều có hình cho bài báo)

| Phase | Nội dung | Kết quả chính | Hình |
|---|---|---|---|
| A | Plant đúng + PMP shooting | PMP-optimal **thắng** rule-based → có headroom | — |
| B | Sinh dataset (s* + đặc trưng) | 105 mẫu, `s*∈[1.51, 1.96]`, SLMP top-3 feature | `fig_naecms_dataset` |
| C | Huấn luyện NN + baseline | NN RMSE **0.022** (R²=0.96); liên tục > 4-lớp **2.5×** | `fig_naecms_nn` |
| D | Điều khiển online (Python) | ≈ PMP-optimal (±1%), thắng RB ~5%, FC mượt | `fig_naecms_online_WLTC3` |
| E | Khối MATLAB + deploy | buffer 1 s khớp Phase D; 3 khối `.m` sẵn sàng Simulink | — |

**Checkpoint C** — RMSE(s\*) 5-fold CV: const 0.118 · kmeans4 (PMP-DCR) 0.056 ·
linear 0.026 · **NN 0.022**. Costate liên tục vượt trội rời rạc.

---

## 5. Kiểm chứng Simulink (plant đầy đủ, WLTC3) — Phase E

Chạy NA-ECMS (3 khối MATLAB Function) trên mô hình FCHEV đầy đủ trong Simulink 2026a:

| Chỉ số | **NA-ECMS (Simulink)** | NA-ECMS (Python) | Rule-based | PMP-opt (cận trên) |
|---|---|---|---|---|
| H₂ raw (kg/100km) | **0.756** | 0.783 | 0.861 | 0.836 |
| H₂ SOC-corrected | **0.777** | 0.816 | ~0.861 | 0.806 |
| SOC 60% → | 59.05% (Δ−0.95%) | 58.2% | 60.55% | 61.6% |
| Xăng tương đương | 2.83 L/100km | — | — | — |
| MPGe | 83.15 | — | — | — |
| η_FC (net / gross) | 59.7% / 63.2% | — | — | — |

**Chi phí tính toán (đo trong Simulink):**
- **0.419 ms/bước** (dt_algo = 5 ms) → ≪ khung foreground 5 ms, **dư margin lớn**.
- Tổng gánh nặng chuẩn hoá: 83.8 ms tính toán / 1 s lái.

**Vận hành FC:** 55 lần khởi động, ON 74% thời gian, TB 24.2 s/lần; **82.15%** mẫu
FC-ON nằm trong vùng hiệu suất cao (η_system > 60%) — điểm vận hành dồn về đỉnh đường
cong hiệu suất.

**Bóc tách tổn hao (sizing):** Fuel Cell 80.7% · Motor 10.8% · Inverter 3.8% ·
Battery 2.6% · BOP 2.1%. Hiệu suất cụm truyền động DC→cơ 92.5%, phanh tái sinh 93.4%.

### Đánh giá
- **Python ↔ Simulink nhất quán** (0.756 vs 0.783 raw, lệch ~3%) → pipeline đáng tin,
  sửa giới hạn sạc đã đóng đúng gap trước đây.
- **Thắng rule-based ~10%** (SOC-corrected) **và** charge-sustaining (SOC luôn trong
  [57.5, 61]).
- **Real-time thật** trên plant đầy đủ; nhẹ hơn actor RL.
- Lưu ý trung thực: H₂ raw 0.756 hơi lạc quan vì SOC kết thúc thấp hơn (xả nhẹ) — số
  công bằng là SOC-corrected **0.777**, xấp xỉ PMP-optimal và trên rule-based. Cảnh báo
  `eta_system ngoài (0,1]` chỉ là mẫu FC-OFF (0/0), không phải lỗi.

---

## 6. Sản phẩm bàn giao

**Khối triển khai (Simulink/MotoHawk):**
`fcn_naecms_costate.m` (1 s) · `fcn_naecms_ecms.m` (0.1 s) · `fcn_SLMP_Predictor_pretrained.m` (1 s)
+ `naecms_nn_deploy.mat`, `ecms_tables.mat`, `slmp_matrix_init.mat`.
Hướng dẫn ghép nối & deploy R2017a: `NAECMS_Simulink_Wiring.md`. Tự-kiểm:
`test_naecms_blocks.m`. Ngân sách ECU: **< 8 kB RAM, < 8 kB Flash**.

**Pipeline Python (`plant_py/`):** `ecms_pmp.py` (PMP+ECMS), `phase_B_dataset.py`,
`phase_C_train.py`, `phase_D_controller.py`, `phase_E_verify.py` + 3 hình.

---

## 7. Còn lại

- **Deploy R2017a → HIL** (dSPACE): đo RAM/Flash/WCET thực trên ECU, chạy CAN.
- **Phase F — bảng so sánh cho bài báo:** DP / PMP / **NA-ECMS** / A-ECMS / const-s /
  PMP-DCR (4 lớp) / Rule-based / RL — theo H₂, ΔSOC, η, FC on/off, ms/bước, RAM.

---

*Cập nhật: 2026-08-12.*

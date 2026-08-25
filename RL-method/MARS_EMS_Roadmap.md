# MARS-EMS — Lộ trình triển khai từng bước

Từ predictor đã sửa đến xác nhận HIL trên MotoHawk. Mỗi bước ghi rõ: **việc làm**, **sản phẩm**, **checkpoint** (điều kiện để đi tiếp). Không bỏ qua checkpoint — mỗi cái là một cửa chặn lỗi lan sang bước sau.

Ký hiệu: 🟢 = đã có/đã xong · 🔨 = cần làm · ✅ = checkpoint

---

## PHASE 0 — SLMP predictor (ĐÃ SỬA)

**0.1** 🟢 `fcn_SLMP_Predictor.m` — đã tạo, sửa 3 lỗi (bước thời gian, RAM, rollout suy biến), xuất thêm ma trận T cho Dyna.

**0.2** 🔨 Đưa vào `TestDP_Simulink.slx`, đặt **Sample time = 1.0 s** cho khối (hoặc Function-Call Subsystem 1 Hz). Nối `v_current`, `a_current` từ Drive Cycle Source.

**0.3** 🔨 Chạy một chu trình (vd UDDS), log `v_pred_future` và so với vận tốc thật dịch tới 1..5 s.

✅ **Checkpoint 0**: sai số dự đoán 1 bước (1 s) RMSE < ~1,5 m/s trên chu trình đô thị; đường v_pred KHÔNG phẳng lì (chứng tỏ đã hết lỗi rollout). Nếu phẳng → kiểm tra lại raster có đúng 1 s không.

---

## PHASE 1 — Plant Python vector hóa + kiểm chứng

Đây là bước rủi ro nhất (sai lệch Python↔Simulink). Làm cẩn thận, đừng train gì cho đến khi qua Checkpoint 1.

**1.1** 🔨 Port từng hàm sang NumPy, **cùng phương trình, cùng tham số**, không tự dẫn lại:
- `fc_polcurve.m` → `fc_polcurve.py` (đường phân cực, η_stack, P_comp, ṁ_H2)
- `fc_gas_ss.m` → `fc_gas_ss.py`
- `fc_psat.m`, `fc_params.m`, `batt_params.m` → tương ứng
- Pin: mô hình Rint (OCV/R theo SOC từ `Veh_Data.mat`/`BATT_DATA_80S8P_FIXED.mat`)

**1.2** 🔨 Gói thành `env_fchev.py`: hàm `step(P_fc_cmd)` trả về SOC mới, ṁ_H2, P_batt, η, cờ ràng buộc. Tích phân SOC bằng hình thang, bước dt=0,1 s.

**1.3** 🔨 Vector hóa: chạy **B chu trình song song** (mảng `[B]`), để dùng hết lõi i9.

**Kiểm chứng 3 mức (bắt buộc):**

**1.4** ✅ *Mức hàm*: `fc_polcurve.py` vs `.m` trên lưới (I × T × th) → sai lệch tương đối **< 1e-6**.

**1.5** ✅ *Mức chu trình*: cùng chuỗi lệnh P_fc vào cả hai plant → so ΔSOC và tổng H2 sau 1800 s → **< 0,5 %**.

**1.6** ✅ *Mức xác nhận cuối* (làm ở cuối, sau khi có policy): chạy lại trên `TestDP_Simulink.slx` đầy đủ (Simscape, ode14x) → KPI trong ngưỡng chấp nhận.

✅ **Checkpoint 1**: qua cả 1.4 và 1.5. Nếu 1.5 > 0,5 % → soi lại bộ tích phân SOC và nội suy lookup trước khi đi tiếp.

---

## PHASE 2 — Môi trường RL + dữ liệu

**2.1** 🔨 *Bộ nạp chu trình*: xuất 15 chu trình từ Drive Cycle Source ra `.mat`/`.npy`. Chia:
- Train (12): UDDS, NYCC, LA92, JC08, SC03, HWFET, ArtMotorway, EUDC, FTP75, NEDC, CLTC-P, Artemis Rural Road
- Test giữ riêng (3): **ArtUrb, US06, WLTC3**

**2.2** 🔨 *Tăng cường dữ liệu*: mỗi episode = nối ngẫu nhiên vài chu trình train + cắt đoạn + nhiễu nhỏ vận tốc. SOC khởi đầu random trong **[35, 80] %**.

**2.3** 🔨 *Định nghĩa MDP*:
- **State** s = [v, a, P_dem, SOC, P_fc_prev, v_pred(1..5)] (v_pred từ SLMP)
- **Action** a = ΔP_fc (tốc độ đổi công suất FC), sau đó tích phân + shield
- **Reward** (theo mục 4.4 concept note):
  r = −[ ṁ_H2 + s·P_batt/LHV ]·dt + [γΦ(s′)−Φ(s)], với Φ = −k·(SOC−SOC_ref)²
- **Nhịp**: quyết định 0,1 s; episode 18.000 bước

**2.4** 🔨 *Pre-train ma trận SLMP* offline trên 12 chu trình train → lưu `slmp_matrix_init.mat` (nạp vào EEPROM khi deploy, tránh khởi động lạnh).

✅ **Checkpoint 2**: chạy thử một policy tầm thường (P_fc = P_dem) trong env → SOC ổn định, không NaN, reward hữu hạn; đồ thị SOC/H2 hợp lý so với trực giác.

---

## PHASE 3 — Huấn luyện L0 (actor nền, offline)

**3.1** 🔨 Cài TD3 (tự viết NumPy/PyTorch, ~400 dòng). Mạng **6→32→32→1** cho actor; critic tương tự. Toàn bộ dùng được ở `single` khi suy luận.

**3.2** 🔨 Train trên 12 chu trình (có augmentation) đến khi hội tụ. Theo dõi: H2/100km, |ΔSOC| cuối, reward.

**3.3** ✅ *So với DP/XGBoost* trên chu trình TRAIN: L0 nên bám DP trong vài %.

**3.4** ✅ *Tổng quát hóa* trên 3 chu trình TEST (chưa thấy): ghi lại khoảng cách tới DP-riêng-từng-chu-trình. Đây là baseline "policy đóng băng" để lát nữa so với biến thể có L2.

✅ **Checkpoint 3**: L0 charge-sustaining được trên cả 3 chu trình test (|ΔSOC| nhỏ, SOC không trôi ra ngoài [35,80]). Nếu trôi → tăng trọng số shaping Φ hoặc chỉnh dải s.

---

## PHASE 4 — L2 (residual online) + L3 (shield)

**4.1** 🔨 *L3 shield* — tách logic an toàn từ `ems_rulebase_v12` thành khối độc lập, đặc tả tường minh: giới hạn P_fc [0, P_MAX], rate-limiter (RATE_UP/DOWN), hysteresis on/off (P_TH_ON/OFF, MIN_ON/OFF), **freeze học khi SOC ∉ [45,75]**.

**4.2** 🔨 *L2 residual* — actor-critic tuyến tính trên đặc trưng **tile-coding** (Sutton–Barto §9.5.4). Δ = wᵀφ(s), |Δ| ≤ 5 kW (chặn cứng). Cập nhật TD: w ← w + α·δ·φ(s).

**4.3** 🔨 *Dyna* — dùng T từ SLMP sinh k=3 trạng thái ảo/bước, làm thêm 3 cập nhật TD. Lịch giảm α theo thời gian.

**4.4** 🔨 *Bốn cơ chế chống phân kỳ*: biên độ Δ chặn cứng, α giảm dần, shield, freeze ngoài dải SOC. Kiểm tra từng cái bật/tắt được.

✅ **Checkpoint 4**: trên một chu trình test, bật L2 → H2 giảm so với chỉ L0, và SOC KHÔNG mất ổn định qua 3 lượt lặp. Nếu dao động → siết biên độ Δ / giảm α.

---

## PHASE 5 — Export sang mã R2017a thuần

**5.1** 🔨 Trích trọng số L0 (và tile-weights khởi tạo L2) → `mars_weights.mat` dạng `single`.

**5.2** 🔨 Viết `predict_actor_L0.m` (forward MLP) theo đúng mẫu `predict_xgb`: `coder.load` + `coder.const` → Flash, `single`, vòng lặp tĩnh.

**5.3** 🔨 Viết `residual_L2.m` (forward + update TD online) với biến học là `persistent single`.

**5.4** 🔨 Viết `shield_L3.m` (thuần logic, chạy 5 ms).

**5.5** ✅ *Kiểm tra cú pháp R2017a*: không `string`/`arguments`/cell động; chạy `codegen`-check (hoặc `pcode`/`checkcode`) xác nhận `%#codegen` sạch.

✅ **Checkpoint 5**: 4 file `.m` chạy trong R2026a cho kết quả TRÙNG với bản Python (cùng input → cùng P_fc_cmd, sai số < 1e-4).

---

## PHASE 6 — Validate trong Simulink (biến thể D và E)

**6.1** 🔨 Ghép L0+L1+L3 (**không L2**) vào `TestDP_Simulink.slx` → **biến thể D**.

**6.2** 🔨 Ghép L0+L1+L2+L3 → **biến thể E**.

**6.3** 🔨 Chạy cả D và E trên plant Simscape đầy đủ (đây cũng là Checkpoint 1.6). Log `out` cùng schema để `Eval_Computational_v5.m` đọc được.

✅ **Checkpoint 6**: E ≤ D về H2 trên chu trình test; cả hai charge-sustaining; ms/step < 0,4 ms.

---

## PHASE 7 — Chuyển R2017a + build MotoHawk + HIL (bạn tự làm)

**7.1** 🔨 Mở model controller-only ở **Simulink 2017a**, dán 4 khối `.m`, giữ nguyên `.mat` weights.

**7.2** 🔨 Build MotoHawk → `.hex`. Đọc **map file**: xác nhận RAM (biến online) và Flash (weights) khớp ngân sách (~6 kB RAM / ~10 kB Flash).

**7.3** 🔨 Flash lên ECM-5554-112-0904, ghép HIL với dSPACE MicroLabBox 1202 (plant FCHEV) qua CAN.

**7.4** 🔨 Chạy HIL: đo ms/step thật, xác nhận đóng deadline 0,1 s / 5 ms.

✅ **Checkpoint 7**: thuật toán chạy hard real-time trên ECU thật, không tràn task.

---

## PHASE 8 — Thí nghiệm & phân tích (cho luận án/bài báo)

**8.1** 🔨 Chạy đủ **5 cấu hình** trên cùng plant + `Eval_Computational_v5.m`:
A Rule-based · B DP · C XGBoost · D (không L2) · E (đầy đủ).

**8.2** 🔨 *Money plot 1 — Tổng quát hóa*: trên US06, khoảng cách tới DP-riêng-US06 của C, D, E. Giả thuyết: E thu hẹp nhất.

**8.3** 🔨 *Money plot 2 — Đường học trên HIL*: chạy US06 **3 lượt liên tiếp**, vẽ H2 theo lượt. E đi xuống, D nằm ngang.

**8.4** 🔨 Bảng KPI đầy đủ: H2 kg/100km (thô + hiệu chỉnh SOC), |ΔSOC|, η_system TB, **số lần bật/tắt FC** (`count_fc_onoff.m`), ms/step, burden rate.

✅ **Checkpoint 8**: có đủ hai money plot + bảng KPI → đủ chất liệu viết Results.

---

## Bản đồ phụ thuộc (làm song song được gì)

```
Phase 0 ─┐
         ├─► Phase 1 (plant Python) ─► Phase 2 ─► Phase 3 ─► Phase 4 ─► Phase 5 ─► Phase 6 ─► Phase 7 ─► Phase 8
Phase 2.1 (nạp chu trình) ┘   (có thể làm ngay, song song Phase 1)
```

- Phase 0 và Phase 2.1 (nạp chu trình) làm được ngay, song song.
- Phase 1 là đường găng — mọi thứ sau phụ thuộc plant Python đúng.
- Phase 4 (L2/L3) thiết kế được trên giấy song song Phase 3.

## Việc tiếp theo NGAY BÂY GIỜ

Ba việc không phụ thuộc gì, có thể giao tôi làm luôn:
1. Nhúng `fcn_SLMP_Predictor.m` vào Simulink + script kiểm chứng Checkpoint 0.
2. Bắt đầu port plant Python (`fc_polcurve.py`, `env_fchev.py`) — Phase 1.1–1.2.
3. Script nạp + phân loại 15 chu trình từ Drive Cycle Source — Phase 2.1.

Nói tôi biết muốn bắt đầu từ việc nào.

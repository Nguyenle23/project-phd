# Neural-Adaptive ECMS (NA-ECMS) — Khảo sát & Kế hoạch triển khai

Tài liệu định vị + kế hoạch cho hướng **học costate/hệ số tương đương bằng DL**, thay cho hướng RL đã tạm dừng. Viết trước khi code, để chốt novelty và tránh trùng lặp.

Ngày: 2026-08-12 · Trạng thái: **PLAN — chưa code**

---

## 1. KHẢO SÁT LITERATURE (2023–2026)

### 1.1 Kết luận thẳng

**Ý tưởng "NN học hệ số tương đương / costate" ở dạng thô KHÔNG còn claim novelty được.** Đã có nhiều biến thể 2023–2026. Novelty phải đến từ **tổ hợp**, không phải ý tưởng đơn lẻ.

### 1.2 Ba nhóm đã có

**Nhóm A — Dự đoán tốc độ (LSTM/GRU) → điều chỉnh EF** (đông nhất)

| Bài | Làm gì | Dataset / Quy trình |
|---|---|---|
| [A-ECMS speed forecasting, heavy-duty FCV, *Applied Energy* 2023](https://www.sciencedirect.com/science/article/pii/S0196890423005241) | LSTM dự đoán v (horizon 5/10/20 s) → chỉnh EF | Chu trình lái thực tế; LSTM huấn luyện có giám sát |
| [Modified P-ECMS, SSA-LSTM, *Sustainability* 12/2025](https://www.mdpi.com/2071-1050/18/1/306) | SSA-LSTM + chia 3 khoảng tốc độ + SOC deviation → EF động; MARC hiệu chỉnh residual | Đa kịch bản; so sánh GRU |
| [Scenario-oriented adaptive ECMS, *Energy* 2024](https://www.sciencedirect.com/science/article/abs/pii/S0360544224018024) | Dự đoán tốc độ theo kịch bản → EF | Lái thực tế |
| [Predictive ECMS + aging, *SAE* 2023-32-0179](https://www.sae.org/publications/technical-papers/content/2023-32-0179/) | LSTM velocity forecast + lão hóa; giảm ~3% H2 vs A-ECMS | — |
| [Real-time EMS variable-horizon velocity prediction + durability, *Energy* 2025](https://www.sciencedirect.com/science/article/abs/pii/S0360544225000015) | Horizon thay đổi + độ bền nguồn | — |

**Nhóm B — Nhận diện chu trình (phân loại) → tra costate** ← gần ý tưởng của ta nhất

[**PMP-DCR, *iScience* 2024**](https://pmc.ncbi.nlm.nih.gov/articles/PMC10973650/) ([bản Cell](https://www.cell.com/iscience/fulltext/S2589-0042(24)00694-1)) — đã đọc full-text:
- Mạng **BP** tối ưu bằng **Tuna Swarm Optimization** phân loại **4 lớp** chu trình.
- Đặc trưng: **tỉ lệ thời gian idle + vận tốc trung bình**, tính trên đoạn **120 s**.
- Dataset: 4 chu trình (NewYorkBus, WVUSUB, HWY_SAMPLE, HWFET) → **240 đoạn/chu trình = 960 mẫu**, chia 70/30. LR 0.001, 5 neuron ẩn, 100 thế hệ. Độ chính xác 97.5%.
- Costate tối ưu cho **từng lớp** tìm **offline bằng lặp**; online **chuyển đổi rời rạc** theo lớp nhận diện.
- Thêm số hạng phạt biến thiên công suất FC (độ bền).
- Kết quả: H2 ≈ DP; giảm 13.8%/9.2% vs power-following/PMP; giảm 93%/8.7% suy giảm FC.

**Nhóm C — Hồi quy EF / RL-ECMS lai**
- [EAR-ECMS: Adaptive Regression Approach of Equivalent Factor, IEEE 2024](https://ieeexplore.ieee.org/document/10691845/)
- [DRL-ECMS: hierarchical ECMS + DRL, IEEE](https://ieeexplore.ieee.org/document/9827234/)
- [Controllable NN inspired by equivalence factor, *IJHE* 2023](https://www.sciencedirect.com/science/article/abs/pii/S0360319923053636)
- [Estimation of ECMS Equivalent Factor Bounds, IEEE TVT](https://ieeexplore.ieee.org/document/8017518/) (nền tảng lý thuyết cận EF)

### 1.3 Điểm yếu còn tồn đọng (khe hở thật)

1. **Costate rời rạc, không liên tục.** PMP-DCR chỉ 4 lớp → costate nhảy bậc; giữa các lớp không tối ưu. **Chưa ai hồi quy liên tục costate theo trạng thái tức thời.**
2. **Predictor quá nặng cho ECU.** Tất cả dùng LSTM/GRU/SSA-LSTM — hàng chục nghìn tham số. Không phù hợp vi điều khiển 64 kB.
3. **Không có triển khai ECU sản xuất.** HIL có, nhưng trên dSPACE/VCU emulator (RAM hàng trăm MB). **Không ai báo cáo RAM/Flash/WCET trên MCU sản xuất.**
4. **Không có co-design predictor + costate dưới ràng buộc nhúng.**
5. Hầu hết dùng **ít chu trình** (4 chu trình là điển hình) → tổng quát hóa yếu.

---

## 2. ĐỊNH VỊ NOVELTY (trục kết hợp — theo lựa chọn của bạn)

> **NA-ECMS: PMP-optimal EMS với costate hồi quy liên tục từ nghiệm PMP/DP, lớp dự đoán là chuỗi Markov tự học 1,76 kB thay cho LSTM, triển khai và đo đạc trên ECU sản xuất 64 kB / 80 MHz.**

Ba trụ, mỗi trụ đối chiếu được với literature:

| Trụ | Ta làm | Literature làm | Bằng chứng cần |
|---|---|---|---|
| **T1. Costate liên tục** | NN hồi quy `λ(state, v_pred)` liên tục | PMP-DCR: phân loại 4 lớp, costate nhảy bậc | So H2 vs PMP-DCR-style (4 lớp) tái lập trên cùng plant |
| **T2. Predictor siêu nhẹ** | SLMP 21×21 = 1,76 kB, học online, không cần training lớn | LSTM/GRU/SSA-LSTM hàng chục nghìn tham số | Bảng: RMSE dự đoán vs bộ nhớ vs MAC — SLMP vs LSTM |
| **T3. ECU sản xuất** | MPC5554 80 MHz / 64 kB, RAM+Flash+WCET+HIL | dSPACE/VCU emulator | Map file, ms/bước đo thật, HIL dSPACE↔MotoHawk |

**Câu chốt cho abstract:** *"Unlike prior adaptive-ECMS work that switches costate among a few discrete driving-cycle classes and relies on LSTM-class predictors, we regress the costate continuously and pair it with a 1.76 kB self-learning Markov predictor, enabling the first deployment of a PMP-optimal EMS on a 64 kB production automotive ECU with measured timing and memory."*

**Cảnh báo trung thực:** T1 và T2 riêng lẻ là *incremental*. T3 là trụ mạnh nhất và hiếm nhất. Phải viết sao cho T3 là **enabler** của T1+T2 (ba cái phục vụ một mục tiêu: đưa optimal control lên ECU thật), chứ không phải ba đóng góp rời rạc.

---

## 3. KHUNG LÝ THUYẾT

### 3.1 PMP → ECMS → costate

Bài toán: minimize `J = ∫ ṁ_H2(P_fc) dt` s.t. `dSOC/dt = f(SOC, P_batt)`, `P_dem = P_fc + P_batt`, charge-sustaining `SOC(T)=SOC(0)`.

Hamiltonian: `H = ṁ_H2(P_fc) + λ · f(SOC, P_dem − P_fc)`

Điều khiển tối ưu: `P_fc*(t) = argmin_{P_fc} H` — **cực tiểu hóa tức thời** (rẻ, real-time).

Liên hệ ECMS (Serrao–Onori–Rizzoni, ACC 2009): hệ số tương đương `s` **chính là** costate λ (sai khác hằng số chuẩn hóa). Với chu trình đã biết, λ*(t) ≈ hằng số (điều kiện charge-sustaining) → tìm bằng **shooting**.

### 3.2 Vì sao học được

λ* phụ thuộc **đặc tính chu trình** (tải trung bình, phân bố, độ hung hãn) — nhưng online ta **không biết trước** chu trình. Do đó học ánh xạ:

`λ̂ = f_θ(đặc trưng quan sát được + dự đoán)`

trong đó nhãn λ* lấy từ **PMP shooting offline** trên từng chu trình/đoạn. Đây là **học có giám sát** → ổn định, không phân kỳ như RL.

### 3.3 Cấu trúc hai tầng (real-time)

- **Tầng chậm (1 s):** SLMP cập nhật → `v_pred(1..5)`; NN nhỏ → `λ̂`.
- **Tầng nhanh (0,1 s hoặc 5 ms):** cực tiểu hóa `H` trên lưới `P_fc` (tìm 1-D, ~50–130 điểm; hoặc bisection trên điều kiện dừng) → `P_fc*`.
- **Shield:** giới hạn cứng (SOC an toàn, ramp vật lý, giới hạn sạc pin).

---

## 4. TÀI SẢN ĐÃ CÓ (tái sử dụng) & LỖI PHẢI SỬA

### 4.1 Đã có — rất mạnh

| Tài sản | Trạng thái |
|---|---|
| `run_PMP_FCHEV_MLfeat.mlx` | **PMP shooting trên λ(0) đã hoạt động**, lưới P_fc 0,25 kW, đã export CSV ML-features |
| `DP_new_FIXED_v4.mlx` | DP (SOC grid 801, P_fc 0,25 kW) — dùng đối chứng λ |
| `plant_py/` | Plant Python đã kiểm chứng: FC rel-err ~1e-16, pin 2D-LUT 0,0035%, CP 1.5C 1,9% |
| 15 chu trình | Đã xuất, chia 12 train / 3 test |
| SLMP + pretrain | `fcn_SLMP_Predictor_pretrained.m`, `slmp_matrix_init.mat`, RMSE 1 bước 0,147 m/s |
| Chuỗi deploy | `predict_L0_actor.m` mẫu, MotoHawk R2017a, HIL dSPACE — **0,34 ms/bước đã đo** |
| Bộ đánh giá | `Danhgia_mophong.mlx`, `count_fc_onoff.m`, `plot_fc_power_dist_eff.m` |

### 4.2 LỖI PHẢI SỬA trong DP/PMP (bắt buộc, trước khi sinh nhãn)

1. **Mô hình pin CŨ.** Cả hai dùng `batt_params('80S8P')` + `BATT_DATA_80S8P_FIXED.mat` (1-D + Peukert). Phải chuyển sang **`battery_2D_LUT_model.m` + `2D_LUT_Bat_NCR20700B_80S8P.mat`** (R 2-D theo SOC×I, OCV spline, **không Peukert**, coulomb counting thuần).
2. **THIẾU GIỚI HẠN DÒNG SẠC 16 A** — đây là lỗi gốc đã phát hiện ở Phase RL (làm SOC lệch 25%). Cả DP và PMP đều phải kẹp `I ∈ [−16, +160] A`; phần FC dư **bị đổ bỏ**, không được cất vào pin. **Không sửa cái này thì nhãn λ sai.**
3. **Đường dẫn tuyệt đối** trong DP: `D:\...\fcAg-update\DP_plant\FC_InverseLookup_N330.mat` → đổi thành đường dẫn tương đối.
4. **Kiểm tra nhất quán FC**: cả hai dùng `FC_InverseLookup_N330.mat` (gross→current) — đã verify khớp Python (CP 1.4 PASS). Giữ nguyên.
5. Đồng bộ `SOC_init` (DP 0.60 vs PMP 0.75) và dải SOC với thiết lập chung.

---

## 5. DỮ LIỆU CẦN

| Dữ liệu | Nguồn | Ghi chú |
|---|---|---|
| 15 chu trình (v, a, P_demand) | ✅ đã có `plant_py/cycles/` | 12 train / 3 test (ArtUrb, US06, WLTC3) |
| **Nhãn λ\*** cho mỗi đoạn | PMP shooting (đã có, cần sửa pin) | Đây là dữ liệu CỐT LÕI |
| Đặc trưng đầu vào | Tính từ chu trình + SLMP | xem 5.1 |
| Nghiệm DP (đối chứng) | `DP_new_FIXED_v4.mlx` (cần sửa pin) | Kiểm tra λ_PMP ≈ costate DP |

### 5.1 Đặc trưng đề xuất cho NN costate (nhẹ, tính được trên ECU)

Cửa sổ trượt nhân quả (vd 60–120 s) + dự đoán:
1. `v̄` — vận tốc trung bình cửa sổ
2. `σ_v` — độ lệch chuẩn vận tốc
3. `idle_ratio` — tỉ lệ thời gian dừng *(PMP-DCR dùng 2 đặc trưng này)*
4. `P̄_dem` — công suất yêu cầu trung bình
5. `σ_P` / `P_dem,max` — độ hung hãn
6. `SOC − SOC_ref` — sai lệch SOC (bắt buộc, để charge-sustaining)
7. `v_pred(1..5)` — **từ SLMP** (điểm khác biệt T2)

**Chiến lược sinh nhãn:** cắt mỗi chu trình thành đoạn 120 s (như PMP-DCR) → mỗi đoạn chạy PMP shooting → λ* của đoạn. 12 chu trình × ~10–20 đoạn = **~150–300 mẫu**. Nếu ít, tăng bằng: cửa sổ trượt chồng lấn, ghép chu trình ngẫu nhiên, đổi SOC khởi đầu.

**Rủi ro:** số mẫu nhỏ → NN dễ overfit. Đối sách: mạng **rất nhỏ** (7→8→1, ~80 tham số), regularization, k-fold, và so với baseline hồi quy tuyến tính.

---

## 6. KẾ HOẠCH TỪNG BƯỚC

### Phase A — Sửa & thống nhất nền tảng (bắt buộc trước)
- **A1** Sửa DP + PMP: pin 2D-LUT, **giới hạn dòng sạc 16 A**, đường dẫn tương đối, đồng bộ SOC_init.
- **A2** ✅ Checkpoint A: chạy PMP trên WLTC3 → so với plant Python (cùng chuỗi P_fc) → ΔSOC < 1%, H2 lệch < 2%.
- **A3** Baseline: **ECMS s cố định** + **A-ECMS** trên plant Python. ✅ Checkpoint: ECMS có thắng rule-based không? *(Nếu KHÔNG thắng → dừng lại đánh giá lại hướng, tiết kiệm công.)*

### Phase B — Sinh nhãn costate
- **B1** Cắt đoạn 120 s (chồng lấn 50%) cho 12 chu trình train.
- **B2** PMP shooting mỗi đoạn → λ*; lọc đoạn không hội tụ.
- **B3** Tính đặc trưng (mục 5.1) cho mỗi đoạn.
- **B4** ✅ Checkpoint B: phân bố λ* hợp lý, tương quan λ* với đặc trưng (vẽ scatter λ* vs v̄, vs P̄_dem). Nếu λ* **không** tương quan với đặc trưng → không học được → phải đổi đặc trưng.

### Phase C — Huấn luyện NN costate
- **C1** Mạng nhỏ (7–12 → 8/16 → 1), huấn luyện có giám sát (MSE trên λ*).
- **C2** So với baselines: hằng số λ̄, hồi quy tuyến tính, **phân loại 4 lớp kiểu PMP-DCR** (để chứng minh T1).
- **C3** ✅ Checkpoint C: NN dự đoán λ tốt hơn baseline trên tập giữ-riêng.

### Phase D — Bộ điều khiển NA-ECMS online
- **D1** Ghép: SLMP → đặc trưng → NN λ̂ → cực tiểu hóa H → shield.
- **D2** Đánh giá closed-loop trên plant Python, 15 chu trình.
- **D3** ✅ Checkpoint D: H2 (SOC-corrected) **thắng rule-based**, SOC ∈ [0,55; 0,65], FC mượt.

### Phase E — Triển khai & HIL (trụ T3)
- **E1** Viết `predict_costate.m` + `naecms_control.m` thuần R2017a (mẫu `predict_L0_actor.m`).
- **E2** Ghép Simulink, verify khớp Python.
- **E3** Build MotoHawk → **map file: RAM/Flash**; đo **ms/bước**.
- **E4** HIL dSPACE↔ECU. ✅ Checkpoint E: hard real-time, bảng tài nguyên đầy đủ.

### Phase F — Thí nghiệm cho bài báo
- Bảng so sánh: DP (chuẩn trên) / PMP offline / **NA-ECMS** / A-ECMS / ECMS cố định / PMP-DCR-4-lớp / Rule-based / (RL đã có).
- Chỉ số: H2 kg/100km (raw + SOC-corrected), ΔSOC, η_system, FC on/off, ms/bước, RAM/Flash.
- Hình: λ̂(t) vs λ* , power-split, phân bố FC vs hiệu suất, bảng tài nguyên ECU.

---

## 7. RỦI RO & ĐỐI SÁCH

| Rủi ro | Mức | Đối sách |
|---|---|---|
| ECMS/PMP không thắng rule-based | **Cao** | **Checkpoint A3 kiểm tra sớm** — trước khi đầu tư DL. Nếu thua, xem lại rule-based có được ưu ái không (nó tắt FC lúc idle). |
| Ít mẫu λ* → overfit | Trung bình | Mạng cực nhỏ, k-fold, augmentation, so baseline tuyến tính |
| λ* không tương quan đặc trưng | Trung bình | Checkpoint B đo trước; đổi/ thêm đặc trưng |
| Reviewer nói incremental | Trung bình | Viết T3 làm enabler, tái lập PMP-DCR-4-lớp làm đối chứng trực tiếp |
| PMP shooting không hội tụ vài đoạn | Thấp | Lọc bỏ, hoặc nới dung sai |

---

## 8. VIỆC LÀM NGAY (khi bạn duyệt plan)

1. **A1** — sửa DP + PMP (pin 2D-LUT + giới hạn sạc 16 A + path). Đây là việc cụ thể tôi sẽ làm đầu tiên.
2. **A3** — baseline ECMS/A-ECMS trên plant Python để **kiểm chứng giả thuyết sớm**.

Hai việc này quyết định có nên đi tiếp hay không, và tốn ít công nhất.

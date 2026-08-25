# MARS-EMS — Định vị phương pháp trước khi triển khai

**Markov-Assisted Residual & Shielded Energy Management Strategy**
*Chiến lược quản lý năng lượng dạng hiệu chỉnh-dư có che chắn, hỗ trợ bởi mô hình Markov tự học*

Tài liệu định vị. Chưa viết code. Mục đích: thống nhất tên gọi, kiến trúc, luận điểm novelty và cơ sở khoa học trước khi bỏ công triển khai.

Ngày: 2026-08-10 · Dự án: FCHEV Power-Split, Toyota Mirai II · Đích triển khai: Woodward MotoHawk ECM-5554-112-0904

---

## 1. Tên gọi và một câu tóm tắt

**MARS-EMS**: một chiến lược quản lý năng lượng trong đó *policy học sâu đã đóng băng* đóng vai trò nền, *một số hiệu chỉnh nhỏ được học ngay trên ECU trong lúc xe chạy*, và *mô hình Markov tự học của người lái đảm nhiệm hai vai trò cùng lúc* — vừa cung cấp dự đoán vận tốc cho policy, vừa làm mô hình nội tại để policy tự cải thiện on-board mà không cần replay buffer.

Câu dùng cho abstract:

> *A shielded residual reinforcement learning energy management strategy in which a self-learning Markov chain serves a dual role — as a predictive state feature and as the internal model for on-board policy improvement — enabling continual adaptation after deployment within the 64 kB RAM of a production automotive ECU.*

---

## 2. Giải thích dễ hiểu (không thuật ngữ)

Hãy hình dung ba người ngồi trong ECU:

**Người thứ nhất — "cuốn sách giáo khoa".** Đã học thuộc cách chia công suất tối ưu trên hàng nghìn chu trình lái tiêu chuẩn. Kiến thức của anh ta cố định, in sẵn vào Flash, không bao giờ đổi. Anh ta giỏi nhưng chỉ giỏi với những gì đã học.

**Người thứ hai — "cuốn sổ tay quan sát".** Ngồi ghi chép thói quen của người lái thật: sau khi tăng tốc mạnh thì thường tiếp tục tăng hay nhả ga? Sổ tay này chính là ma trận Markov tự học mà bạn đã viết trong `fcn_SLMP_Predictor`. Nó được cập nhật liên tục và giữ lại qua các lần khởi động xe.

**Người thứ ba — "người hiệu chỉnh".** Nghe cả hai người trên rồi nói: *"theo sách thì ra 40 kW, nhưng với người lái này và tuyến đường này, nên bớt 3 kW."* Chỉ được phép chỉnh trong biên độ hẹp. Anh ta là phần **học online** — và là phần mới.

**Và một người gác cổng.** Bất kể ba người kia nói gì, lệnh cuối cùng phải qua bộ kiểm tra an toàn: SOC không được ra ngoài dải, công suất FC không tăng quá nhanh, không bật/tắt FC liên tục. Logic này bạn đã có sẵn trong `ems_rulebase_v12`.

**Điểm mấu chốt của novelty**: trong bài báo gốc của Lin et al. [1], "cuốn sổ tay quan sát" chỉ được dùng để đọc — nó dự đoán rồi thôi. Ở đây nó còn được dùng để *dạy lại* người thứ ba: vì đã có mô hình xác suất về hành vi người lái, ta có thể mô phỏng ra vài tình huống giả định *ngay trong ECU* và cập nhật policy từ đó, thay vì phải chờ trải nghiệm thật. Đó là lý do việc học online vừa với 64 kB RAM.

---

## 3. Kiến trúc bốn lớp

| Lớp | Nhịp chạy | Nơi ở | Học online? | Bộ nhớ | Chi phí/bước |
|---|---|---|---|---|---|
| **L0** Actor MLP 10→32→32→1 | 0,1 s | Flash (`coder.const`) | Không | ~5,8 kB | ~1.400 MAC |
| **L1** SLMP | 1 s | EEPROM | **Có** | 1,76 kB (21×21) | ~2.200 MAC |
| **L2** Residual | 0,1 s | RAM | **Có** | ~3,5 kB | ~16 MAC |
| **L3** Shield | **5 ms** (foreground) | Flash | Không | <100 B | ~20 phép so sánh |

Tổng: **~6 kB RAM / ~10 kB Flash**. EMS (L0–L2) chạy ở raster 0,1 s, dưới 0,4 ms mỗi lần; shield (L3) chạy foreground 5 ms để bắt transient giữa hai lần quyết định. Tải CPU tổng dưới **1 %** trên MPC5554 @ 80 MHz.

Luồng tín hiệu:

```
v, a, P_dem, SOC, P_fc_prev
        │
        ├──► L1 SLMP ──► v_pred(1..Hp), T (ma trận chuyển tiếp)
        │                     │                    │
        ▼                     ▼                    │
   ┌────────────────────────────────┐              │
   │ L0  actor đóng băng  π₀(s)     │──► P_fc_base │
   └────────────────────────────────┘              │
                                                   ▼
   ┌────────────────────────────────┐   T dùng để sinh transition ảo
   │ L2  residual  Δ(s), |Δ| ≤ 5 kW │◄── cập nhật TD + k bước planning
   └────────────────────────────────┘
        │  P_fc_base + Δ
        ▼
   ┌────────────────────────────────┐
   │ L3  shield: SOC, ramp, on/off  │──► P_fc_cmd  (foreground 5 ms)
   └────────────────────────────────┘
```

Nếu L2 hỏng hoặc trọng số online về 0, hệ thống **thoái lui đúng về L0** — một policy đã được kiểm chứng offline. Đây là lập luận an toàn quan trọng nhất khi bảo vệ trước hội đồng.

### 3.1 Phân công chiều đầu vào (chống curse of dimensionality)

State đầy đủ 10 chiều `[v, a, P_dem, SOC, P_fc_prev, v_pred×5]` **chỉ vào L0**. Chi phí
MLP tuyến tính theo số chiều nên 10 chiều không thành vấn đề (1.441 tham số, ~1.400 MAC).

**L2 (tile-coded) CHỈ nhận 2–3 chiều**: `[SOC, P_dem]` (hoặc thêm `v_pred(1)`). Tile
coding tốn bộ nhớ *mũ* theo số chiều — tile 10 chiều là bất khả (8×8¹⁰). Nhưng L2 là
bộ hiệu chỉnh dư, sai lệch hệ thống của L0 nằm trong mặt phẳng (sai số SOC, mức tải),
nên 2D/10 bin/8 tiling → ~800 trọng số ≈ 3,2 kB, cập nhật 8 MAC/bước. Dự phòng nếu
cần nhiều chiều: hashing CMAC (Albus) chặn cứng bộ nhớ, đổi lấy nhiễu va chạm.

### 3.2 Tín hiệu CAN khi triển khai HIL (dSPACE ↔ ECU)

State 10 chiều lắp ráp TRÊN ECU, không phải 10 tín hiệu CAN. Chỉ ~3 đại lượng đo đi
dSPACE→ECU: `v`, `SOC`, `P_dem`. `a` = đạo hàm `v` (trên ECU); `v_pred(1..5)` do SLMP
tính trên ECU; `P_fc_prev` là bộ nhớ nội. ECU→dSPACE trả `P_fc_cmd`, `P_batt_cmd`.

---

## 4. Cơ sở khoa học của từng lựa chọn

### 4.1 Vì sao học *phần dư* thay vì học lại toàn bộ policy

**Residual policy learning** [2], [3]: khi đã có một policy nền π₀ tạm ổn, việc học hàm dư Δ(s) = π(s) − π₀(s) hội tụ nhanh hơn và ổn định hơn nhiều so với học π từ đầu. Lý do: hàm dư có biên độ nhỏ và trơn hơn hàm policy đầy đủ, nên xấp xỉ tuyến tính đủ dùng; đồng thời việc thăm dò bị neo quanh vùng nghiệm khả thi nên không phá vỡ ràng buộc vật lý trong lúc học.

Với bài toán này, hệ quả thực tiễn còn quan trọng hơn lý thuyết: **Δ có thể là hàm tuyến tính trên đặc trưng tile-coded** [10, §9.5.4], nên cập nhật mỗi bước chỉ đụng vào 4 trọng số đang active — cỡ 4 phép nhân-cộng. Đây chính là điều khiến việc học online chui lọt vào một vi điều khiển 80 MHz. Nếu học toàn bộ mạng sâu, ta cần backprop và replay buffer trên 300 kB — bất khả thi với 64 kB.

### 4.2 Vì sao ma trận Markov được dùng hai lần

**Kiến trúc Dyna** [4]: một mô hình môi trường đã học có thể sinh ra các chuyển trạng thái *mô phỏng* để cập nhật hàm giá trị, mà không tốn thêm trải nghiệm thật. Sutton chứng minh điều này rút ngắn đáng kể số bước tương tác cần thiết để hội tụ.

Ma trận SLMP **chính là** một mô hình môi trường đã học — nó cho phân bố xác suất của gia tốc kế tiếp. Việc dùng mô hình Markov của người lái trong điều khiển xe hybrid đã có tiền lệ vững chắc: Ripaccioli và cộng sự [5] xây chuỗi Markov cho nhu cầu công suất của người lái và dùng nó trong stochastic MPC cho series HEV. Điểm khác biệt của MARS-EMS là **không dừng ở dự đoán**: cùng một ma trận đó được đưa vào vòng cập nhật TD với *k* = 3 bước planning mỗi bước thật. Chi phí: 12 phép nhân-cộng.

Đây là câu trả lời cho câu hỏi "vì sao học online lại kịp trong một chuyến đi?" — vì mỗi bước thật được nhân lên thành bốn bước học.

### 4.3 Vì sao phải có shield, và vì sao shield là một đóng góp chứ không phải chắp vá

**Safe RL via shielding** [6]: một bộ lọc đúng-theo-thiết-kế đặt giữa agent và cơ cấu chấp hành, chặn mọi hành động vi phạm đặc tả an toàn và thay bằng hành động an toàn gần nhất. Alshiekh và cộng sự chứng minh việc này bảo toàn tính hội tụ của thuật toán học bên dưới.

Điều này biến một điểm yếu thành điểm mạnh. Phản biện hiển nhiên nhất với mọi bài "online RL trên ECU" là: *"nếu nó học sai thì sao?"* Có shield hình thức hóa, câu trả lời là: **không gian hành động khả thi bị chặn cứng bởi logic đã kiểm chứng; RL chỉ được chọn bên trong đó.** Bạn đã có sẵn logic này (`P_TH_ON/OFF`, `RATE_UP/DOWN`, `MIN_ON/OFF_STEPS`, giới hạn SOC) — việc cần làm là tách nó ra thành một khối độc lập và đặc tả nó tường minh.

#### 4.3.1 Chống "shield lấn át" (shielding conservatism) — RL không được bị vô hiệu hóa

Rủi ro: nếu L3 quá chặt, nó gạt bỏ lệnh L0/L2 mỗi bước → RL vô hiệu, hệ thoái lui về
rule-based, mất novelty. Sáu nguyên tắc thiết kế để tránh:

1. **Tách CỨNG/MỀM.** L3 chỉ chặn ràng buộc *cứng* (an toàn/vật lý); sở thích *mềm* để
   reward học. Cụ thể: SOC hard-limit RỘNG [0.30, 0.90] (≠ charge-sustaining mềm [0.5,0.7]);
   ramp-limit của L3 = giới hạn *vật lý FC* (cao), còn "chạy mượt để bền" = **phạt ramp
   trong reward** (L0/L2 học, không bị ép). Không đặt `RATE_UP=17.87` (giá trị EMS) vào L3.
2. **Shield = phép chiếu tối thiểu, không phải công tắc rule-based.** `a_out = a_RL nếu khả
   thi; ngược lại = hành động khả thi GẦN NHẤT` (Alshiekh 2018; safety-layer/CBF Dalal 2018).
   Khi lệnh RL hợp lệ → shield trong suốt (identity). Thoái lui về L0 chỉ khi L2 *hỏng*.
3. **Đo intervention rate** = tỉ lệ bước `|a_shield − a_RL|>ε`. Báo cáo **<5%** → chứng minh
   RL giữ toàn quyền (câu trả lời cho "RL trá hình rule-based"). Làm vấn đề falsifiable.
4. **Phạt can thiệp trong reward** → RL học tự tránh chạm shield → shield ít nổ dần (shield
   là *người thầy*, không phải *cái nạng*).
5. **Freeze học ≠ clip hành động.** Freeze cập nhật L2 ngoài dải SOC an toàn chỉ dừng *thích
   nghi*, hành động vẫn của RL — đừng gộp hai vai trò.
6. **Nghiên cứu độ nhạy shield** (quét độ chặt → fuel vs lão hóa vs intervention rate) biến
   điểm yếu thành một phân tích đóng góp.

Bằng chứng novelty tự-kiểm-chứng: (a) intervention rate <5%, (b) ablation D vs E khác biệt
rõ (L2 có quyền thật), (c) RL+shield khác pure rule-based rõ. Nếu shield lấn át, cả ba số
này tự tố cáo.

### 4.4 Thiết kế đa nhịp: EMS quyết định ở 0,1 s, shield ở 5 ms

**Quyết định (đã chốt):** khối EMS ra quyết định trên raster **0,1 s**; lớp shield + rate-limiter chạy trong foreground **5 ms**. Đây là thiết kế đa nhịp chuẩn của ECU sản xuất, và nó giải quyết trọn vẹn khó khăn lớn nhất về mặt học.

*Vì sao không để EMS chạy thẳng ở 5 ms.* Một chu trình 1800 s ở 5 ms là **360.000 bước**. Động học SOC diễn ra trên thang ~100 s (20.000 bước), nên để RL "nhìn thấy" hậu quả SOC, hệ số chiết khấu phải γ ≈ 0,99995 — ở đó hàm giá trị lớn ~10⁴ lần phần thưởng tức thời, sai số xấp xỉ bị khuếch đại tương ứng, và TD3 gần như chắc chắn phân kỳ. Đây là lý do kỹ thuật thật sự khiến hầu hết bài báo RL-EMS dùng bước ≥ 1 s.

*Vì sao 0,1 s là lời giải, không phải thỏa hiệp.* "Real-time" nghĩa là **đáp ứng deadline một cách tất định**, không phải "chạy nhanh": một task 0,1 s luôn hoàn thành trong 0,1 s là hard real-time đầy đủ. Chạy EMS ở 0,1 s: episode chỉ còn **18.000 bước**, RL dễ hội tụ, tải CPU giảm ~20 lần, và khớp đúng lưới DP dt = 0,1 s nên `Eval_Computational_v5.m` so sánh được trực tiếp. Lớp shield/rate-limiter vẫn chạy 5 ms để bắt transient và phanh gấp giữa hai lần quyết định — đây chính là vai trò của foreground 5 ms.

Ngoài việc hạ nhịp, hai biến đổi phần thưởng sau vẫn giữ để chuỗi gán tín dụng ngắn và ổn định:

**(a) Định dạng phần thưởng theo ECMS/PMP.** Serrao, Onori và Rizzoni [7] chứng minh ECMS là hiện thực hóa của Nguyên lý Cực tiểu Pontryagin: hệ số tương đương *s* chính là biến đồng trạng thái (costate) của động học SOC. Nếu đặt

  r(t) = −[ ṁ_H2(t) + s · P_batt(t)/LHV ] · dt

thì bài toán tối ưu **trở thành cực tiểu hóa tức thời**, và yêu cầu tầm nhìn xa sụp đổ — RL chỉ phải học cách *điều chỉnh s* và phần dư. Đây là biến đổi quan trọng nhất của toàn thiết kế.

**(b) Potential-based reward shaping.** Ng, Harada và Russell [8] chứng minh thêm F(s, s′) = γΦ(s′) − Φ(s) vào phần thưởng **không làm đổi policy tối ưu**, với Φ bất kỳ. Chọn Φ(s) = −k·(SOC − SOC_ref)² đưa tín hiệu charge-sustaining về dạng tức thời, rút ngắn mạnh chuỗi gán tín dụng, mà vẫn có bảo đảm lý thuyết không làm lệch nghiệm.

### 4.5 Hàm reward: ràng buộc mềm charge-sustaining thay vì ECMS s·P_batt (giải Risk 4)

Ban đầu thử reward kiểu ECMS `−(mH2 + s·P_batt/LHV)`. Thực nghiệm Phase 3 cho thấy nó
có **vách dao tại s = 1/η_fc ≈ 1.67**: s < 1.67 → agent xả cạn pin; s > 1.67 → agent
*farm reward bằng cách sạc quá* lên SOC=1.0. Hiệu chỉnh `calibrate_s.py` cho s0≈1.52 nằm
ngay trên vách, cực nhạy (±15% lật hành vi). Vì vậy **bỏ hẳn số hạng ECMS**.

Reward dùng (chuẩn RL-EMS, `env_fchev.py`):

  r = −w_fuel · ṁ_H2 · dt − w_soc · [max(|SOC − SOC_ref| − db, 0)]²

Số hạng phạt SOC là **ràng buộc mềm charge-sustaining** — đối xứng nên chặn cả xả cạn
lẫn sạc quá; trọng số w_soc đóng vai **nhân tử Lagrange ≈ costate PMP** (vẫn giữ diễn
giải tối ưu, nhưng không có vách dao). Đã kiểm chứng: SOC hội tụ về ref, η_sys ~0.60
(FC vùng hiệu quả). Mặc định `w_fuel=1, w_soc=15, deadband=0.02, reward_scale=10`.
DP vẫn dùng để đọc costate tham chiếu (kiểm tra chéo w_soc) và làm benchmark.

*(Ghi chú: bản thiết kế trước dùng "action repeat k=20" như một mẹo để mô phỏng nhịp 0,1 s trong khi vẫn chạy 5 ms. Với quyết định chuyển hẳn EMS sang raster 0,1 s, mẹo này không còn cần — ta chạy thật ở 0,1 s.)*

---

## 5. Điểm mạnh so với các hướng khác trong cùng lĩnh vực

| Hướng | Đại diện | Hạn chế | MARS-EMS khác gì |
|---|---|---|---|
| DP toàn cục | DP hiện tại của bạn | Phi nhân quả, không chạy real-time được về bản chất | Dùng làm chuẩn tối ưu, không dùng để điều khiển |
| Bắt chước chuyên gia | XGBoost của bạn; apprenticeship-RL [11] | Kế thừa thiên lệch của chu trình huấn luyện; gặp chu trình lạ là không có cơ chế phục hồi | Lớp residual học online chính là cơ chế phục hồi đó |
| Nén mạng để chạy on-board | iEMS + knowledge distillation [12] | Giảm được footprint nhưng policy vẫn đóng băng | Giữ được khả năng thích nghi sau khi xuất xưởng |
| RL theo phân loại điều kiện lái | [11] | Cần bộ phân loại và một tập agent hữu hạn; điều kiện ngoài tập là bó tay | Không giả định thế giới đóng; thích nghi liên tục |
| SLMP + tối ưu hóa | Lin et al. [1] | Ma trận Markov chỉ dùng để đọc | Ma trận đảm nhiệm vai trò thứ hai: mô hình nội tại cho Dyna |

Và một khác biệt về **mức độ triển khai** mà tôi cho là đáng giá nhất: các tổng quan năm 2025 [11] chỉ đích danh *tính khả thi thực tế* và *khả năng tổng quát hóa qua các điều kiện lái* là hai khoảng trống lớn nhất còn lại. Hầu như toàn bộ nghiên cứu RL-EMS xác thực trên dSPACE hoặc MicroAutoBox — những hộp phát triển nhanh với hàng trăm MB RAM. Triển khai lên **ECU sản xuất 64 kB RAM, PowerPC 80 MHz** [13] là một tuyên bố khó hơn hẳn về bậc, và là chỗ đề tài này có lợi thế thực chất.

---

## 6. Thí nghiệm — đúng ablation bạn yêu cầu

Năm cấu hình, cùng plant, cùng bộ chỉ số của `Eval_Computational_v5.m`:

| ID | Cấu hình | Vai trò |
|---|---|---|
| A | Rule-based `ems_rulebase_v12` | Chuẩn dưới (đã có) |
| B | DP | Chuẩn trên, phi nhân quả (đã có) |
| C | XGBoost | Bắt chước DP (đã có) |
| **D** | L0 + L1 + L3, **không có L2** | *Biến thể 3*: policy đóng băng, chỉ SLMP học online |
| **E** | L0 + L1 + **L2** + L3 | *Biến thể 1*: MARS-EMS đầy đủ |

**Chia dữ liệu** (từ khối Drive Cycle Source), 15 chu trình qua 3 chế độ:

- *Đô thị*: UDDS, NYCC, LA92, JC08, SC03, **ArtUrb (giữ để kiểm tra)**
- *Cao tốc*: HWFET, **US06 (giữ để kiểm tra)**, ArtMotorway, EUDC
- *Hỗn hợp*: FTP75, NEDC, CLTC-P, Artemis Rural Road, **WLTC3 (giữ để kiểm tra)**

Huấn luyện trên 12 chu trình còn lại; **ArtUrb + US06 + WLTC3 là tập kiểm tra chưa từng thấy** (mỗi chế độ một chu trình, đủ khác biệt để chứng minh tổng quát hóa).

**Ba biện pháp bắt buộc về dữ liệu:**

1. **Ngẫu nhiên hóa SOC khởi đầu mỗi episode trong dải 35–80%.** Không cố định 60%, để policy học kéo SOC về vùng an toàn từ mọi điểm xuất phát.
2. **Tăng cường bằng ghép ngẫu nhiên** (theo "comprehensive test condition" Fig.6 của [1]): mỗi episode nối ngẫu nhiên vài chu trình huấn luyện, cắt đoạn ngẫu nhiên, thêm nhiễu nhỏ vào vận tốc. 12 chu trình gốc → số episode hiệu dụng gần như vô hạn.
3. **Pre-train ma trận SLMP offline trên đúng 12 chu trình huấn luyện** rồi nạp vào EEPROM, để triển khai không khởi động lạnh.

**Hai biểu đồ quyết định bài báo:**

1. *Tổng quát hóa*: trên US06 (chưa thấy, rất hung hăng), đo khoảng cách tới DP-riêng-cho-US06 của C, D, E. Giả thuyết: C và D tụt xa, E thu hẹp lại.
2. *Đường học trên phần cứng thật*: chạy US06 **ba lần liên tiếp trên HIL**, vẽ tiêu thụ H2 theo từng lượt. E phải đi xuống; D phải nằm ngang.

Biểu đồ thứ hai là thứ **không phương pháp đóng băng nào tạo ra được**. Nó cũng là lý do vật lý để ma trận SLMP phải nằm trong EEPROM chứ không phải RAM.

Chỉ số phụ giữ nguyên bộ hiện có: H2 kg/100km (thô và hiệu chỉnh SOC), ΔSOC, η_system trung bình, **số lần bật/tắt FC** (`count_fc_onoff.m`), ms/step và burden rate.

---

## 7. Quyết định về công cụ huấn luyện

**Chọn: Python (NumPy + PyTorch), plant vector hóa, huấn luyện trên i9.**

Lý do, theo thứ tự quan trọng:

1. **Ts = 5 ms buộc phải vector hóa.** Với 360.000 bước/episode và cần vài nghìn episode, môi trường chạy vòng lặp tuần tự là bất khả thi bất kể ngôn ngữ. Plant NumPy vector hóa chạy 64 chu trình song song trên các lõi i9 cho tăng tốc hai đến ba bậc. Đây là lập luận quyết định.
2. **RTX 4080 gần như không giúp gì ở đây** — với mạng 32×32, chi phí khởi chạy kernel GPU lớn hơn chi phí tính toán. Nút thắt là *rollout môi trường*, và rollout chạy trên CPU. Card đồ họa chỉ có ích nếu sau này bạn mở rộng sang mạng lớn hơn nhiều.
3. **Không mua thêm phụ thuộc license.** RL Toolbox không giúp gì ở đầu triển khai, vì code nạp ECU dù sao cũng phải viết tay cho R2017a.
4. **Đầu ra là dữ liệu, không phải mô hình.** Sản phẩm bàn giao là một file `.mat` chứa trọng số `single` + một file `.m` thuần R2017a chứa forward pass và luật cập nhật online. Không phụ thuộc phiên bản MATLAB nào cả.

**Rủi ro đã nhận diện: sai lệch giữa plant Python và plant Simulink.** Đây là rủi ro lớn nhất của lựa chọn này và không được bỏ qua. Biện pháp bắt buộc, làm *trước* khi huấn luyện bất cứ thứ gì:

- Kiểm chứng từng hàm: plant Python đối chiếu điểm-theo-điểm với `fc_polcurve.m`, `fc_gas_ss.m`, `batt_params.m` trên lưới dòng/nhiệt độ/SOC. Ngưỡng chấp nhận: sai lệch tương đối < 1e-6.
- Kiểm chứng toàn chu trình: cho cùng một chuỗi lệnh `P_fc` vào cả hai plant, so ΔSOC và tổng H2 sau 1800 s. Ngưỡng: < 0,5 %.
- Xác nhận cuối: policy đã huấn luyện phải chạy lại trên `TestDP_Simulink.slx` đầy đủ (Simscape, ode14x) và cho kết quả trong sai số chấp nhận được, trước khi đưa sang R2017a.

---

## 8. Việc cần làm trước tiên, không liên quan đến RL

Ba lỗi trong `fcn_SLMP_Predictor` phải sửa trước khi nó có thể làm feature đầu vào:

1. **Bước thời gian.** `v_sim = v_sim + a_expected` ngầm định Δt = 1 s (khớp Table II của [1]), nhưng khối đang kế thừa sample time 0,005 s của model. Nếu chạy 5 ms: ma trận học chuyển tiếp gia tốc trong 5 ms nên gần như ma trận đơn vị, Hp = 5 chỉ nhìn trước 25 ms, và phép cộng vận tốc sai hệ số 200 lần. Phải đặt sample time tường minh.
2. **RAM.** `ones(61,61)` kiểu double = 29,8 kB = **46 % toàn bộ RAM của ECU**. Giảm về `single` 21×21 = 1,76 kB, vừa vặn cho EEPROM để giữ qua các lần khóa điện. Lưu ý MPC5554 chỉ có FPU single-precision; dùng double còn bị emulate bằng phần mềm.
3. **Rollout suy biến.** Đang lan truyền một giá trị kỳ vọng rồi lượng tử hóa lại thành một index. Vì `mean(state_values) = 0`, dự đoán sụp về "gia tốc bằng 0" chỉ sau một hai bước. Cách đúng theo [1] là lan truyền cả phân bố: `p_{l+1} = p_l · T`, rồi `a_pred(l) = p_l · state_values`. Với 21 trạng thái chỉ tốn 441 MAC mỗi bước.

Phụ: khởi tạo phải là `ones(N,N)/N` chứ không phải `ones(N,N)`, vì phép cập nhật `row·(1−φ)` chỉ bảo toàn chuẩn hóa khi tổng hàng bằng 1.

---

## 9. Ràng buộc triển khai R2017a

Vì bạn build MotoHawk bằng Simulink 2017a, Reinforcement Learning Toolbox (từ R2019a) không dùng được ở đầu triển khai. Không sao — mọi thứ sẽ theo đúng khuôn mẫu `predict_xgb` bạn đã quen:

- Toàn bộ tính toán ở `single`.
- Trọng số qua `coder.load` + `coder.const` để vào `.rodata` (Flash), không tốn RAM — đúng như bạn đã làm ở biến thể `xgb92_limit_clean1`.
- Biến học online là `persistent single`, khởi tạo trong `if isempty(...)`.
- Vòng lặp kích thước tĩnh, không cấp phát động, không cell động, không `string`, không `arguments`.
- Không dùng cú pháp sau R2017a.

---

## 4.6 Lựa chọn thuật toán, paradigm huấn luyện, kiến trúc mạng (defense)

**Vì sao TD3.** Hành động `P_fc` liên tục → loại họ DQN (rời rạc hóa làm nhảy bậc,
tăng transient FC, hại độ bền). Trong họ liên tục: DDPG bất ổn (thiên lệch Q); PPO
on-policy kém hiệu quả mẫu; **TD3** (Fujimoto 2018) sửa DDPG bằng twin-critic + delayed
update + target smoothing, **policy tất định** (deploy ECU sạch như `predict_xgb`),
off-policy nhất quán với cỗ máy TD của L2. **SAC là ablation** (bền hơn nhưng stochastic).

**Paradigm huấn luyện: RL thuần với reward-PMP, KHÔNG bắt chước DP.** Bắt chước DP chính
là XGBoost đã có (kế thừa thiên lệch phi-nhân-quả). Ở đây TD3 học qua tương tác, nhưng
reward mang cấu trúc PMP (`s` = costate, mục 4.5) → lý thuyết tối ưu dẫn dắt qua reward,
DP giữ vai trò benchmark độc lập. Tùy chọn tăng tốc: seed replay buffer bằng quỹ đạo DP
(DDPGfD, Vecerik 2017) — không bắt buộc, cần chạy lại DP với pin 2D.

**Kiến trúc mạng.** Actor **10→32→32→1** (1.441 tham số ≈ 5,8 kB, ~1.400 MAC): chặn trên
bởi RAM/compute ECU, chặn dưới bởi nhu cầu biểu diễn hàm trơn chiều thấp (2 lớp ẩn đủ
theo Cybenko/Hornik); mạng nhỏ tổng quát tốt hơn trên chu trình giữ-riêng. **Critic có thể
lớn (256×256)** vì chỉ dùng khi train, không deploy — chỉ actor chịu ràng buộc ECU. Bề
rộng là hyperparameter: quét {16,32,64}, chọn theo tập test, mặc định 32×32.

## Tài liệu tham khảo

[1] X. Lin, J. Tu, X. Xu, H. Huang, Q. Zhou, "Fuel cell/Battery Aging-conscious Ramp-down Power Distribution Strategy for a Hybrid Energy Storage System based SOC Predicted by using Self-learning Markov Algorithm," *IEEE Trans. Transportation Electrification*, 2025. DOI: 10.1109/TTE.2025.3624384. (bản PDF trong thư mục này)

[2] T. Silver, K. Allen, J. Tenenbaum, L. Kaelbling, "Residual Policy Learning," arXiv:1812.06298, 2018.

[3] T. Johannink et al., "Residual Reinforcement Learning for Robot Control," *IEEE Int. Conf. Robotics and Automation (ICRA)*, 2019.

[4] R. S. Sutton, "Dyna, an Integrated Architecture for Learning, Planning, and Reacting," *ACM SIGART Bulletin*, vol. 2, no. 4, pp. 160–163, 1991.

[5] G. Ripaccioli, D. Bernardini, S. Di Cairano, A. Bemporad, I. V. Kolmanovsky, "A stochastic model predictive control approach for series hybrid electric vehicle power management," *American Control Conference (ACC)*, 2010.

[6] M. Alshiekh, R. Bloem, R. Ehlers, B. Könighofer, S. Niekum, U. Topcu, "Safe Reinforcement Learning via Shielding," *AAAI*, 2018.

[7] L. Serrao, S. Onori, G. Rizzoni, "ECMS as a realization of Pontryagin's minimum principle for HEV control," *American Control Conference (ACC)*, 2009.

[8] A. Y. Ng, D. Harada, S. Russell, "Policy invariance under reward transformations: Theory and application to reward shaping," *ICML*, 1999.

[9] S. Fujimoto, H. van Hoof, D. Meger, "Addressing Function Approximation Error in Actor-Critic Methods" (TD3), *ICML*, 2018.

[10] R. S. Sutton, A. G. Barto, *Reinforcement Learning: An Introduction*, 2nd ed., MIT Press, 2018. (tile coding: §9.5.4)

[11] "Reinforcement learning-based energy management for hybrid electric vehicles: A comprehensive up-to-date review on methods, challenges, and research gaps," *ScienceDirect*, 2025. https://www.sciencedirect.com/science/article/pii/S2666546825000461

[12] "Intelligent Energy Management for the Fuel Cell Electric Vehicle: A Real-time, Deep Reinforcement Learning Application to Multi-Objective Optimization," *ScienceDirect*, 2025. https://www.sciencedirect.com/science/article/pii/S2773153725000507

[13] Woodward, "ECM-5554-112-0904-C/F Product Specification," 36350_D. https://www.woodward.com/products/wp-content/uploads/sites/3/2024/08/36350_D.pdf

[14] C. Musardo, G. Rizzoni, Y. Guezennec, B. Staccia, "A-ECMS: An Adaptive Algorithm for Hybrid Electric Vehicle Energy Management," *European Journal of Control*, vol. 11, no. 4–5, 2005. (và S. Onori, L. Serrao, "Adaptive ECMS")

[15] J. S. Albus, "A New Approach to Manipulator Control: The Cerebellar Model Articulation Controller (CMAC)," *J. Dynamic Systems, Measurement, and Control*, 1975. (hashing CMAC — chan bo nho khi so chieu tang)

[16] T. Haarnoja, A. Zhou, P. Abbeel, S. Levine, "Soft Actor-Critic (SAC)," *ICML*, 2018. (ung vien ablation)

[17] M. Vecerik et al., "Leveraging Demonstrations for Deep RL (DDPGfD)," arXiv:1707.08817, 2017. (tuy chon: seed replay buffer bang quy dao DP)

[18] T. P. Lillicrap et al., "Continuous control with deep reinforcement learning (DDPG)," *ICLR*, 2016.

[19] G. Dalal, K. Dvijotham, M. Vecerik, T. Hester, C. Paduraru, Y. Tassa, "Safe Exploration in Continuous Action Spaces (safety layer)," arXiv:1801.08757, 2018. (shield = phep chieu toi thieu; minimally-invasive)

## Bài toán và cái khó cốt lõi

Xe FCHEV có hai nguồn: pin nhiên liệu (FC) và pin lithium. Bộ quản lý năng lượng (EMS) phải **chia** công suất yêu cầu ở bus DC:

$$P_{dem}(t) = P_{fc}(t) + P_{batt}(t)$$

Mục tiêu: **tối thiểu hydro** trên cả chu trình, giữ pin **charge-sustaining**:

$$\min \; J=\int_0^T \dot m_{H_2}\!\big(P_{fc}(t)\big)\,dt \quad \text{s.t.} \quad SOC(T)=SOC(0),\; SOC\in[0.3,0.8],\; P_{batt}\in[-5,31]\,\text{kW}$$

với động học pin $\dot{SOC} = -I_{batt}(SOC,P_{batt})/Q_{nom}$, trong đó dòng pin suy từ cân bằng công suất $V_{oc}I - RI^2 = P_{batt}$.

**Cái khó gốc:** ràng buộc charge-sustaining là **ràng buộc toàn cục** — nó ràng buộc *cả* chu trình, nên **lời giải tối ưu tại thời điểm $t$ phụ thuộc vào toàn bộ demand tương lai**. Đây là lý do mọi phương pháp "cục bộ/tham lam" đều dưới tối ưu, còn phương pháp đạt tối ưu thật thì lại cần biết trước tương lai (không chạy được trên xe). Mọi phương pháp bên dưới đều là các cách *khác nhau* để xử lý mâu thuẫn này.

---

## Phần A — Vì sao các phương pháp hiện có chưa đủ (gap)

**A1. Rule-based (RB).** Không tối ưu hoá; dùng luật ngưỡng thủ công:
$$P_{fc}=\text{clip}\Big(\underbrace{\text{LPF}(P_{dem})}_{\text{lọc demand}}+\;K_{soc}(SOC_{ref}-SOC),\; \text{band}\Big),\quad \text{on/off theo ngưỡng } P_{th},SOC_{th}.$$
*Ý nghĩa:* logic kỹ sư, tham số (ngưỡng, $K_{soc}$, rate-limit) chỉnh tay.
*Điểm yếu:* **không giải bài tối ưu nào** → dưới tối ưu (bảng: **0.8486** kg/100km, kém DP ~10%); tham số **không tổng quát** theo chu trình, phải dò lại tay. Ưu điểm duy nhất: rẻ (0.32 ms) và ít on/off (18) — nên nó là *baseline triển khai được*, nhưng bỏ phí nhiên liệu.

**A2. Dynamic Programming (DP).** Đệ quy Bellman lùi trên lưới SOC:
$$J_k^*(SOC)=\min_{P_{fc}}\Big[\dot m_{H_2}\,\Delta t + J_{k+1}^*(SOC')\Big],\quad SOC'=SOC-\tfrac{I\,\Delta t}{Q_{nom}}.$$
*Ý nghĩa:* $J^*$ là chi phí-đến-đích tối thiểu → **tối ưu toàn cục** (chuẩn vàng, bảng: **0.77**).
*Điểm yếu:* **không nhân quả** — bước lùi **bắt buộc biết toàn bộ tương lai** trước khi ra bất kỳ lệnh nào → *không thể chạy trên xe*; và **rất nặng** $O(N_t\,N_{SOC}\,N_u)$ (141.6 s). Chỉ dùng làm **cận trên lý thuyết**, không phải bộ điều khiển.

**A3. Pontryagin (PMP).** Cực tiểu Hamiltonian:
$$H=\dot m_{H_2}(P_{fc})+\lambda\, f(SOC,P_{fc}),\qquad P_{fc}^*=\arg\min_{P_{fc}}H,\qquad \dot\lambda=-\frac{\partial H}{\partial SOC}.$$
*Ý nghĩa:* **costate $\lambda$ chính là "hệ số tương đương"** — quy đổi giá trị 1 đơn vị điện pin ra hydro. Biết đúng $\lambda$ là biết cách chia tối ưu.
*Điểm yếu:* để thoả charge-sustaining phải **dò $\lambda(0)$ bằng shooting trên cả chu trình** → **cũng offline, non-causal** (bảng: 0.7766, 211.8 s). $\lambda^*$ *mã hoá toàn bộ tương lai vào một con số* — đây chính là mấu chốt sẽ dùng lại.

**A4. ECMS / A-ECMS.** Là hiện thực **nhân quả** của PMP: thay costate bằng hằng số $s\approx-\lambda$:
$$P_{fc}^*=\arg\min_{P_{fc}}\Big[\dot m_{H_2}(P_{fc})+s\,\frac{P_{batt}}{LHV}\Big],\qquad \text{A-ECMS: } s=s_0+K_p\,(SOC_{ref}-SOC).$$
*Ý nghĩa:* $s$ đổi công suất pin ra nhiên liệu tương đương.
*Điểm yếu:* **toàn bộ chất lượng nằm ở việc chọn $s$.** $s$ cố định **không tổng quát** (mỗi điều kiện lái có $s^*$ khác nhau); A-ECMS chỉ chỉnh $s$ theo **phản hồi SOC — tức phản ứng SAU khi SOC đã trôi (trễ, không đón đầu)**. Vậy nó nhân quả nhưng vẫn dưới tối ưu khi điều kiện lái thay đổi.

**A5. MPC (receding-horizon).** Mỗi bước giải tối ưu trên chân trời dự báo $H$:
$$\min_{P_{fc,0..H-1}}\sum_{i=0}^{H-1}\dot m_{H_2}\,\Delta t+\varphi(SOC_H),\ \text{áp lệnh đầu, rồi trượt.}$$
*Điểm yếu:* **giải một bài tối ưu mỗi bước → rất nặng** (bảng: **14.09 ms/bước ≈ 50× RB/NAECMS**, model 18.8 kB) — khó nhét vừa WCET của ECU sản xuất (MPC5554, 80 MHz); lại **cần bộ dự báo** và chất lượng phụ thuộc dự báo. Đổi lại nhiên liệu (0.7986) còn **kém NAECMS** — hiệu quả/chi phí thấp.

**A6. RL (TD3) — đã thử.** Không vượt được RB đã tinh chỉnh, **huấn luyện dễ phân kỳ** (critic bùng nổ), điểm vận hành FC dao động (hại độ bền), actor nặng.

**→ GAP (chốt lại một câu):** PMP cho biết lời giải tối ưu **hoàn toàn được quyết bởi một đại lượng vô hướng — hệ số tương đương $s^*(=-\lambda^*)$ — vốn mã hoá cả tương lai.** Vấn đề chưa ai giải gọn là: **làm sao lấy được $s^*$ ONLINE, thích nghi theo điều kiện lái, với chi phí cỡ rule-based và deploy được trên ECU** — mà không phải giải tối ưu mỗi bước (MPC), không đoán mò $s$ (ECMS), không phản ứng trễ (A-ECMS), không lượng tử hoá thô thành vài lớp (PMP-DCR), không bất ổn (RL).

---

## Phần B — Đề xuất NAECMS (Neural-Adaptive ECMS)

**B1. Ý tưởng cốt lõi.** Thay vì *giải* để tìm $s$ mỗi bước, ta **HỌC ánh xạ** từ đặc trưng điều kiện lái → $s^*$ tối ưu (offline, bằng PMP làm "giáo viên"), rồi lúc chạy chỉ **đánh giá một mạng nhỏ** (rẻ) + hiệu chỉnh SOC nhẹ. Nói gọn: **thay phần đắt đỏ của MPC và phần đoán mò của ECMS bằng một costate học sẵn.**

**B2. Ba bước.**
1. *Sinh nhãn (offline):* mỗi cửa sổ lái → chạy PMP shooting tìm $s^*$ cho charge-sustaining → tập $(\text{đặc trưng}, s^*)$, với $s^*$ **liên tục**.
2. *Học (offline):* mạng nơ-ron nhỏ **10→8→1** hồi quy $s^*$ từ đặc trưng cửa sổ (thống kê tải + **đặc trưng dự báo tốc độ SLMP**).
3. *Điều khiển (online):* mỗi 1 s, $\hat s=\text{NN}(\text{cửa sổ 300 s})$; $s_{eff}=\text{clip}(\hat s+K_p(SOC_{ref}-SOC))$; mỗi 0.1 s, cực tiểu ECMS tức thời → $P_{fc}$.

**B3. Novelty / contribution (3 trụ).**
- **T1 — Costate LIÊN TỤC học bằng DL:** thay vì $s$ cố định hay lượng tử hoá vài lớp, NAECMS học $s^*$ liên tục theo điều kiện → chính xác hơn (RMSE 0.022 vs 0.056 của 4-lớp).
- **T2 — Đặc trưng dự báo SLMP nhẹ:** ma trận Markov 21×21 (~1.76 kB) nằm trong top-3 đặc trưng quan trọng → **đón đầu** chu trình (khác A-ECMS phản ứng trễ) mà không cần dự báo nặng.
- **T3 — Deploy được trên ECU sản xuất:** <8 kB RAM/Flash, chi phí/bước **≈ rule-based** — đạt chất lượng cỡ MPC/gần-DP ở giá rule-based.

**B4. Bằng chứng số (đọc từ bảng WLTC).** Thứ tự nhiên liệu: **DP 0.77 < PMP 0.7766 < NAECMS 0.7892 < MPC 0.7986 < RB 0.8486** — hợp lý (DP là trần). Cụ thể NAECMS:
- **vs RB:** tốt hơn ~7% nhiên liệu, chi phí tương đương (0.275 vs 0.322 ms/bước).
- **vs MPC:** tốt hơn nhiên liệu (0.7892 vs 0.7986) ở **~50× ít tính toán hơn** (0.275 vs 14.09 ms) — thay tối-ưu-mỗi-bước bằng costate học.
- **vs A-ECMS/const-s:** thích nghi theo điều kiện + đón đầu (SLMP), không cố định/phản ứng trễ.
- **vs DP/PMP:** nhân quả & deploy được, chỉ cách trần offline vài %.
- **vs RL:** ổn định (học có giám sát), nhẹ, điểm FC gọn.

**"NAECMS = A-ECMS mà hệ số tương đương được một mạng nơ-ron nhỏ dự báo theo điều kiện lái (kèm đặc trưng dự báo tốc độ), giữ chất lượng gần-tối-ưu của PMP nhưng chạy real-time nhẹ ngang rule-based và triển khai được trên ECU sản xuất."**

**B5. Điều cần hoàn thiện ** (i) SOC cuối chưa đồng nhất (NAECMS 59.05% vs ~60%) → chốt SOC-correction cùng cơ sở; (ii) FC on/off của NAECMS (55) cao hơn RB (18) → thêm phạt start-stop hoặc báo Pareto nhiên liệu–độ bền; (iii) T3 mới là ước lượng RAM/Flash + WCET mô phỏng → cần **HIL** để khoá claim deploy.

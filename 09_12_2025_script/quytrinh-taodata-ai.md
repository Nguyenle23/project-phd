### GIAI ĐOẠN 1: CHUẨN BỊ MÔ HÌNH VẬT LÝ ("PORTING" MODEL)
*Mục tiêu: Đưa vật lý của xe từ Simulink ra MATLAB Script để tính toán siêu tốc cho DP.*

* [ ] **1.1. Trích xuất Map (Lookup Tables)**
    * [ ] **Fuel Cell Map:** Vào khối FC System trong Simulink, copy dữ liệu đường cong công suất ($P_{fc}$) và lưu lượng nhiên liệu ($\dot{m}_{H2}$). Lưu thành `Map_FC.mat`. 
    * [ ] **Battery Map:** Vào khối Battery, copy dữ liệu OCV theo SOC và Nội trở ($R_{int}$) theo SOC. Lưu thành `Map_Batt.mat`. 
    * [ ] **Motor/Efficiency Map:** Copy bảng hiệu suất động cơ/biến tần (nếu có).

* [ ] **1.2. Viết hàm Vật lý (`f_plant_model`) trong MATLAB**
    * [ ] Viết function tính $P_{demand}$ từ vận tốc ($v$), gia tốc ($a$), khối lượng ($m$), độ dốc ($\alpha$).
    * [ ] Viết function tính dòng điện pin ($I_{batt}$) và $SOC_{next}$ từ $P_{batt}$ (sử dụng lệnh `interp1` để tra các Map trên).
    * [ ] **Kiểm thử:** So sánh kết quả chạy hàm này với kết quả chạy Simulink trên 1 đoạn ngắn (ví dụ 100s) để đảm bảo sai số < 5%.

---

### GIAI ĐOẠN 2: XÂY DỰNG "NGƯỜI THẦY" (ROBUST DP SOLVER)
*Mục tiêu: Tạo ra bộ giải tối ưu hóa hoạt động ổn định trên mọi địa hình mà không cần chỉnh sửa thủ công.*

* [ ] **2.1. Thiết lập Không gian trạng thái (State Space)**
    * [ ] Lưới SOC: Rời rạc hóa từ 0.3 đến 0.9 (ví dụ 100-200 điểm).
    * [ ] Lưới Control ($P_{fc}$): Rời rạc hóa từ 0 đến $P_{max}$ (114kW).

* [ ] **2.2. Xây dựng Hàm Mục tiêu (Cost Function)**
    * [ ] Viết công thức: $J = \text{Fuel} + \alpha \times (SOC - SOC_{target})^2 + \text{Penalty}$.
    * [cite_start][ ] Thêm các ràng buộc vật lý (Constraints): Nếu dòng pin $> 80A$ hoặc $<-16A$ $\to$ Gán Cost = Inf (Vô cùng)[cite: 2].

* [ ] **2.3. Tinh chỉnh tham số phạt (Robust Tuning - Chỉ làm 1 lần)**
    * [ ] Chọn chu trình nặng nhất (ví dụ: HWFET hoặc Artemis Road).
    * [ ] Chạy DP thử nghiệm.
    * [ ] Tăng dần hệ số $\alpha$ cho đến khi SOC cuối cùng của chu trình đó quay về đúng 60% ($\pm 1\%$).
    * [ ] **CHỐT $\alpha$**: Lưu lại số này và không đổi nữa.

---

### GIAI ĐOẠN 3: SẢN XUẤT DỮ LIỆU ("DATA FACTORY")
*Mục tiêu: Tạo ra bộ dữ liệu khổng lồ, đa dạng tình huống để dạy AI.*

* [ ] **3.1. Chuẩn bị "Nguyên liệu" (Inputs)**
    * [ ] Tải các file `.mat` vận tốc của: UDDS, HWFET, US06, Artemis Urban, Artemis Road, WLTP, NEDC.
    * [ ] Định nghĩa danh sách biến thiên:
        * Mass: [1800, 1930, 2100] kg.
        * Grade: [-1, 0, 1, 2] %.
        * SOC Init: [0.4, 0.5, 0.6, 0.7, 0.8].

* [ ] **3.2. Viết Script Tự động hóa (Automation Script)**
    * [ ] Viết vòng lặp lồng nhau (Nested Loops) quét qua tất cả tổ hợp trên.
    * [ ] Gọi hàm DP (`run_dp_function`) trong mỗi vòng lặp.
    * [ ] Tính toán thêm Feature cho AI: $P_{fc\_prev}$ (trạng thái quá khứ), $\Delta P_{demand}$.

* [ ] **3.3. Chạy và Lưu trữ**
    * [ ] Chạy script (có thể mất vài tiếng).
    * [ ] Lưu kết quả vào 1 file lớn `Final_Dataset.mat`.
    * [ ] Kiểm tra sơ bộ: Plot ngẫu nhiên vài mẫu xem $P_{fc\_opt}$ có hợp lý không.

---

### GIAI ĐOẠN 4: HUẤN LUYỆN AI ("THE STUDENT")
*Mục tiêu: Tạo ra mạng Neural Network học được hành vi của DP.*

* [ ] **4.1. Tiền xử lý dữ liệu (Pre-processing)**
    * [ ] **Data Balancing:** Loại bỏ bớt các mẫu dữ liệu khi xe dừng (Idle) hoặc tải quá thấp (nếu chúng chiếm quá nhiều, gây lệch dữ liệu).
    * [ ] **Splitting:** Chia tập Train/Val/Test theo **Scenario** (ví dụ: Train trên UDDS/US06, Test trên Artemis Road để kiểm tra độ thông minh thực sự).
    * [ ] **Normalization:** Chuẩn hóa đầu vào (về khoảng 0-1 hoặc -1 đến 1) để AI học nhanh hơn.

* [ ] **4.2. Training (Python/MATLAB)**
    * [ ] Xây dựng mạng (ví dụ: Feedforward NN: 3 hidden layers, 64 neurons/layer).
    * [ ] Input Layer: $[P_{demand}, SOC, v, a, P_{fc\_prev}]$.
    * [ ] Output Layer: $[P_{fc}]$.
    * [ ] Train và theo dõi Loss Function (MSE).

---

### GIAI ĐOẠN 5: KIỂM CHỨNG & BÁO CÁO (VALIDATION)
*Mục tiêu: Chứng minh AI hoạt động tốt trên xe ảo và viết báo cáo.*

* [ ] **5.1. Đóng gói AI vào Simulink**
    * [ ] Dùng block `Neural Network` (nếu train bằng MATLAB) hoặc import model (nếu train bằng Python).
    * [ ] Thay thế khối Rule-based cũ bằng khối AI này.

* [ ] **5.2. Chạy Mô phỏng Online (Real-time Simulation)**
    * [ ] Chọn một chu trình LẠ (chưa từng xuất hiện trong tập Train).
    * [ ] Chạy mô hình Simulink với AI Controller.

* [ ] **5.3. So sánh và Đánh giá (Benchmark)**
    * [ ] So sánh 3 đường: Rule-based (Baseline) vs. DP (Lý thuyết) vs. AI (Thực tế).
    * [ ] Tính toán % tiết kiệm nhiên liệu của AI so với Rule-based.
    * [ ] Đánh giá khả năng giữ SOC (Charge Sustaining).

---

**Lời khuyên:** Hãy bắt đầu ngay với **Giai đoạn 1**. Làm xong bước nào, bạn cứ báo tôi, tôi sẽ hỗ trợ chi tiết code hoặc gỡ lỗi cho bước đó. Đừng lo lắng, bạn đang đi đúng hướng của một nghiên cứu sinh rồi!

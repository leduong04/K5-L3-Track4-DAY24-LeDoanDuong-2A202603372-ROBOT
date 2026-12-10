# Báo cáo Day 24 · Robot
## Hợp nhất cảm biến và dự đoán chuyển động

**Họ và tên:** Lê Đoàn Dương  
**MSSV:** 2A202603372  
**Nhánh:** Robot  
**Python:** 3.x — cần xác nhận lại bằng `python --version` trong môi trường `.venv`  
**Solution commit:** `29f04cb`  
**Commit trước reveal:** `4a4051f`

---

## 1. Tổng quan

Bài thực hành xây dựng pipeline hợp nhất dữ liệu cảm biến và dự đoán chuyển động trong môi trường robot 2D. Hệ thống sử dụng odometry, gyroscope và LiDAR để ước lượng trạng thái robot, đồng thời theo dõi và dự đoán chuyển động của người đi bộ.

Mục tiêu gồm ba phần:

- **A – Time offset:** Ước lượng và bù độ lệch thời gian giữa LiDAR và trạng thái robot.
- **B – Motion prediction:** So sánh các mô hình dự đoán chuyển động và đánh giá luật dừng an toàn.
- **C – Fault diagnosis:** Phát hiện lỗi cảm biến bằng innovation và đánh giá độ trễ phát hiện.

Các thí nghiệm được chạy trên dữ liệu tuning và eval. Cấu hình được lựa chọn dựa trên tuning, sau đó đánh giá trên eval để hạn chế việc lựa chọn tham số dựa trực tiếp trên tập đánh giá.

---

## 2. Phần A – Ước lượng và bù Time Offset

### 2.1. Dự đoán ban đầu

Giả thuyết ban đầu là việc ghép trực tiếp phép đo LiDAR với pose gần nhất có thể gây sai lệch khi robot đang chuyển động. Nội suy pose tại thời điểm đo LiDAR và bù time offset được kỳ vọng sẽ giảm sai số định vị, đặc biệt khi robot quay.

### 2.2. Cơ chế thực hiện

Hệ thống so sánh ba phương pháp:

1. **Nearest:** Sử dụng pose có timestamp gần nhất với timestamp LiDAR.
2. **Interpolated:** Nội suy pose từ các timestamp odometry lân cận.
3. **Compensated:** Ước lượng time offset và bù sai lệch thời gian trước khi sử dụng phép đo LiDAR.

Thí nghiệm quét offset từ 0 đến 200 ms. Các metric được sử dụng gồm ATE (m), NIS và NEES (không thứ nguyên).

### 2.3. Kết quả

Trên các trường hợp eval, cấu hình compensated cho kết quả ổn định. Với trường hợp eval có seed `14059197631542958338`, tại offset 0,05 s, hệ thống ước lượng offset 0,04 s.

| Metric | Kết quả |
|---|---:|
| ATE | 0,05985 m |
| NEES in band | 0,39720 |
| NIS in band | 0,93437 |
| NIS mean | 2,35361 |
| Dropped measurements | 2 |

Kết quả verifier cũng xác nhận ATE = 0,05985 m, NEES in band = 0,39720 và NIS in band = 0,93437.

### 2.4. Phân tích ảnh hưởng của time offset

Với tốc độ robot \(v = 0,5\ \text{m/s}\) và offset ước lượng \(\Delta t = 0,04\ \text{s}\), sai lệch tịnh tiến xấp xỉ:

\[
e_{\text{translation}} = v\Delta t
= 0,5 \times 0,04 = 0,02\ \text{m}
\]

Nếu robot quay với tốc độ góc minh họa \(\omega = 0,4\ \text{rad/s}\), một beacon cách robot \(r = 3\ \text{m}\) có thành phần sai lệch do quay xấp xỉ:

\[
e_{\text{rotation}} \approx \omega\Delta t r
= 0,4 \times 0,04 \times 3
= 0,048\ \text{m}
\]

Đây là các giá trị minh họa theo giả định, không phải sai số đo trực tiếp. Có thể thấy khi robot quay, sai lệch góc có thể làm tăng đáng kể sai lệch vị trí của các điểm ở xa robot.

### 2.5. Kết luận phần A

Bù time offset và nội suy pose là hướng xử lý phù hợp hơn so với chỉ ghép timestamp gần nhất. Kết quả eval cho thấy hệ thống đạt ATE khoảng 5,99 cm, đồng thời các chỉ số NIS và NEES vượt ngưỡng tối thiểu của verifier.

---

## 3. Phần B – Dự đoán quỹ đạo và quyết định dừng

### 3.1. Dự đoán ban đầu

Giả thuyết ban đầu là không có một mô hình chuyển động nào tối ưu cho tất cả kiểu người đi bộ:

- CV phù hợp với chuyển động gần như đi thẳng đều.
- CTRV phù hợp hơn với chuyển động có vận tốc góc tương đối ổn định.
- Static chỉ phù hợp khi đối tượng thực sự đứng yên.

Khi horizon tăng từ 1 lên 3 giây, sai số dự đoán được kỳ vọng tăng do bất định chuyển động tích lũy.

### 3.2. So sánh mô hình dự đoán

Các mô hình được đánh giá gồm Constant Velocity (CV), Constant Turn Rate and Velocity (CTRV) và Static. Bốn kiểu chuyển động được xét là CTRV, CV, random walk và walk-stop. Metric gồm ADE, FDE và miss rate; một dự đoán được tính là miss khi FDE lớn hơn 0,5 m.

Một số kết quả eval:

| Mô hình dự đoán | Kiểu chuyển động | Horizon | ADE (m) | FDE (m) | Miss rate |
|---|---|---:|---:|---:|---:|
| CTRV | CTRV | 1 s | 0,300 | 0,445 | 30,28% |
| CTRV | CTRV | 2 s | 0,487 | 0,870 | 58,72% |
| CTRV | CTRV | 3 s | 0,696 | 1,308 | 69,72% |
| CV | CV | 1 s | 0,282 | 0,448 | 28,57% |
| CV | CV | 2 s | 0,506 | 0,987 | 61,90% |
| CV | CV | 3 s | 0,793 | 1,702 | 78,57% |
| CTRV | Random walk | 1 s | 0,445 | 0,793 | 72,50% |
| CTRV | Walk-stop | 1 s | 0,449 | 0,853 | 76,56% |

Mô hình CV đạt kết quả tốt nhất trên nhóm chuyển động CV. CTRV thể hiện lợi thế trên nhóm chuyển động có quay, đặc biệt ở horizon dài hơn. Với random walk và walk-stop, sai số tăng nhanh khi horizon tăng, do các kiểu chuyển động này khó dự đoán bằng một mô hình động học đơn giản.

Mô hình Static có kết quả kém hơn rõ rệt khi đối tượng đang chuyển động, với miss rate bằng 100% trong các nhóm được ghi nhận.

### 3.3. Đánh giá tracking

| Metric | Eval |
|---|---:|
| HOTA | 0,28888 |
| IDF1 | 0,35066 |
| IDP | 0,39642 |
| IDR | 0,31438 |
| MOTA | 0,67015 |
| FDE | 1,70837 m |
| FP | 134 |
| FN | 629 |
| ID switches | 26 |
| Matches | 1.763 |

HOTA và IDF1 cho thấy hệ thống vẫn còn hạn chế trong việc duy trì danh tính đối tượng qua các frame. Số lượng FN tương đối cao cũng cho thấy một số đối tượng chưa được phát hiện hoặc duy trì track đầy đủ.

### 3.4. Độ bao phủ uncertainty

Với vùng uncertainty một phía ở mức \(3\sigma\), kết quả eval ghi nhận:

| Nhóm | Coverage | Số mẫu |
|---|---:|---:|
| CV đúng | 0,97619 | 84 |
| CV sai | 0,97233 | 253 |

Coverage của cả hai nhóm đều thấp hơn mức tham chiếu lý thuyết khoảng 99,87% của phân phối Gaussian lý tưởng trong phạm vi 3σ. Điều này cho thấy uncertainty vẫn chưa bao phủ đủ các trường hợp thực tế, đặc biệt khi mô hình chuyển động không khớp với hành vi đối tượng.

### 3.5. Đánh giá luật dừng

Hai luật dừng được so sánh:

- **Worst-case:** Ra quyết định dựa trên tình huống rủi ro bảo thủ.
- **Predictive:** Ra quyết định dựa trên quỹ đạo dự đoán.

Kết quả eval:

| Rule | C | Missed stops | Extra stops | Missing tracks | Danger |
|---|---:|---:|---:|---:|---:|
| Worst-case | 0,1 | 7 | 117 | 111 | 22 |
| Predictive | 0,1 | 8 | 115 | 111 | 22 |
| Worst-case | 1,2 | 3 | 154 | 111 | 22 |
| Predictive | 1,2 | 3 | 143 | 111 | 22 |

Khi tăng C từ 0,1 lên 1,2, số lần bỏ sót điểm dừng giảm từ 7–8 xuống còn 3, nhưng số lần dừng thừa tăng. Đây là sự đánh đổi giữa an toàn và tính liên tục khi vận hành robot.

Với C = 1,2, luật Predictive có 143 extra stops, thấp hơn 154 của Worst-case, trong khi cả hai đều có 3 missed stops. Vì vậy, Predictive cho sự cân bằng tốt hơn trong cặp cấu hình này, dù số lần dừng thừa vẫn còn cao.

### 3.6. Kết luận phần B

Kết quả xác nhận cần lựa chọn mô hình dự đoán theo đặc tính chuyển động thay vì sử dụng một mô hình duy nhất cho mọi đối tượng. CV phù hợp với chuyển động thẳng đều, CTRV phù hợp hơn với chuyển động có quay. Horizon càng dài thì sai số càng tăng.

Đối với quyết định dừng, tăng độ bảo thủ giúp giảm missed stops nhưng gây thêm các lần dừng không cần thiết. Ngoài ra, coverage chưa đạt mức tham chiếu 3σ và số missing tracks còn cao, do đó cần cải thiện tracking và mô hình hóa uncertainty.

---

## 4. Phần C – Chẩn đoán lỗi cảm biến

### 4.1. Dự đoán ban đầu

Giả thuyết ban đầu là lỗi cảm biến có thể được nhận diện thông qua sự thay đổi có hệ thống của innovation. Cửa sổ thống kê innovation có thể phù hợp với lỗi biểu hiện rõ trong một khoảng thời gian, trong khi CUSUM có khả năng tích lũy các sai lệch nhỏ nhưng kéo dài.

Tuy nhiên, tăng độ nhạy phát hiện cũng có thể làm tăng false alarms.

### 4.2. Phương pháp

Hai phương pháp được so sánh:

- **Window:** Đánh giá thống kê innovation trên cửa sổ quan sát.
- **CUSUM:** Tích lũy bằng chứng từ innovation để phát hiện sự thay đổi kéo dài.

Các lỗi được xét gồm gyro drift và LiDAR jump. Các metric chính là diagnosis accuracy, detection delay, delay censored và false alarms per minute.

### 4.3. Kết quả tuning

Kết quả tuning cho thấy Window có khả năng phát hiện các lỗi LiDAR jump và gyro drift với false alarm thấp trong một số trường hợp.

Ví dụ:

| Fault | Method | h | Detection delay (s) | False alarms/min |
|---|---|---:|---:|---:|
| Gyro drift | Window | 4 | 10,512 | 0 |
| Gyro drift | CUSUM | 5 | 3,512 | 0 |
| LiDAR jump | Window | 4 | 1,849 | 0 |
| LiDAR jump | CUSUM | 5 | 2,649 | 0 |

CUSUM có thể phát hiện nhanh trong một số trường hợp, nhưng cũng xuất hiện các trường hợp chẩn đoán sai hoặc không phát hiện được lỗi trong thời gian quan sát. Window với h = 4 được giữ làm cấu hình đánh giá cuối cùng.

### 4.4. Kết quả eval

Cấu hình eval sử dụng Window với h = 4:

| Trường hợp | Chẩn đoán | Delay (s) | Detected | False alarms/min |
|---|---|---:|---|---:|
| Eval 1 | None | 41,206 | No | 0 |
| Eval 2 | LiDAR jump | 1,729 | Yes | 0 |
| Eval 3 | Gyro drift | 10,073 | Yes | 0 |
| Eval 4 | None | 30,680 | No | 0 |

Hai trường hợp có lỗi được phát hiện; hai trường hợp không có lỗi không tạo false alarm. Tuy nhiên, hai trường hợp không phát hiện có delay bị censored, trong đó có trường hợp delay lên tới 41,206 giây.

Verifier ghi nhận:

| Metric | Kết quả |
|---|---:|
| Diagnosis accuracy | 0,50000 |
| False alarms/min | 0 |
| Detection delay | 41,20564 s |

Detection delay vượt ngưỡng yêu cầu của verifier (41,20564 s so với ngưỡng 19,477 s). Đây là cảnh báo còn tồn tại trong kết quả cuối cùng.

### 4.5. Phân tích và kết luận phần C

Window với h = 4 có ưu điểm là không phát sinh false alarm trong các trường hợp eval được ghi nhận. Tuy nhiên, khả năng phát hiện chưa ổn định: một số trường hợp có lỗi được phát hiện nhanh, nhưng một số trường hợp không phát hiện được trong thời gian quan sát.

CUSUM có thể phát hiện sớm hơn trong một số tình huống, nhưng độ nhạy phụ thuộc vào ngưỡng và có nguy cơ tăng false alarm hoặc chẩn đoán nhầm.

Do đó, cấu hình hiện tại ưu tiên giảm false alarm nhưng chưa đáp ứng tốt yêu cầu về detection delay. Hướng cải thiện là điều chỉnh ngưỡng phát hiện, kiểm tra lại đặc tính innovation theo từng loại lỗi và đánh giá trade-off giữa detection delay và false alarms trên nhiều seed.

---

## 5. Hạn chế và hướng cải thiện

1. **Time synchronization:** Sai lệch timestamp vẫn ảnh hưởng đến chất lượng hợp nhất dữ liệu, đặc biệt trong các đoạn robot quay nhanh.
2. **Motion prediction:** Các mô hình CV và CTRV vẫn là mô hình đơn giản, khó mô tả random walk và walk-stop ở horizon dài.
3. **Uncertainty calibration:** Coverage 3σ chưa đạt mức tham chiếu lý thuyết, cho thấy uncertainty chưa được hiệu chỉnh hoàn toàn.
4. **Tracking:** Số lượng false negatives và missing tracks còn cao, ảnh hưởng trực tiếp đến dự đoán và quyết định dừng.
5. **Fault diagnosis:** Detection delay còn vượt ngưỡng ở một số trường hợp eval. Cần tiếp tục cân bằng độ nhạy phát hiện và false alarm.

---

## 6. Khả năng tái lập

Các kết quả được ghi lại trong:

- `results/A.csv`
- `results/B.csv`
- `results/C.csv`
- `results/runs.csv`
- `results/results.json`

Các lệnh kiểm tra và tái chạy:

```bash
cd src/robot
python run_all.py all --mssv 2A202603372
python verify.py --mssv 2A202603372 --rerun
```

Nhật ký `runs.csv` ghi nhận các lần chạy A, B, C, diagnose và reveal. Commit trước reveal là `4a4051f`; commit solution sau reveal là `29f04cb`.

Kết quả verifier cuối cùng:

- 55/55 mục kiểm tra PASS.
- 53 passed, 4 skipped trong pytest TODO/bonus.
- Các thí nghiệm A, B, C chạy lại thành công trong tolerance 0,0001.
- Diagnose rerun không sử dụng ground truth thành công.
- Còn cảnh báo detection delay vượt ngưỡng.

---

## 7. Kết luận chung

Day24 giúp làm rõ vai trò của đồng bộ thời gian, hợp nhất cảm biến, dự đoán chuyển động và chẩn đoán lỗi trong hệ thống robot.

Phần A đạt kết quả định vị tốt với ATE khoảng 0,05985 m trên trường hợp eval được ghi nhận. Phần B cho thấy việc lựa chọn mô hình theo kiểu chuyển động và cân bằng giữa missed stops với extra stops là cần thiết. Phần C cho thấy phương pháp Window có thể hạn chế false alarm, nhưng detection delay chưa đáp ứng yêu cầu ở tất cả trường hợp.

Nhìn chung, pipeline đã hoàn thành các kiểm tra chức năng và tái lập thí nghiệm. Tuy nhiên, để có thể triển khai đáng tin cậy hơn, cần tiếp tục cải thiện tracking, hiệu chỉnh uncertainty và tối ưu bộ phát hiện lỗi cảm biến.

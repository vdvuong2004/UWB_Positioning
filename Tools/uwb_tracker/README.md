# UWB tracker: Kalman filter + bản đồ 2D

Đọc khoảng cách từ tag (sketch `uwb_tag`) qua USB, lọc bằng
Kalman (EKF) rồi vẽ vị trí tag lên bản đồ 2D theo thời gian thực.

## Cài đặt

```
python -m pip install pyserial numpy matplotlib
```

## Chuẩn bị

1. Đặt các anchor (tối thiểu 3) thành một tam giác, càng rộng càng tốt. Không đặt
   3 anchor thẳng hàng. Cả 3 anchor và tag nên ở cùng độ cao.
2. Chọn một gốc tọa độ, đo bằng thước vị trí x, y (mét) của từng anchor, rồi điền
   vào `anchors.json` theo ID của anchor (`ANCHOR_ID` trong sketch anchor).
3. Đóng Serial Monitor của Arduino IDE, vì script cần dùng cổng COM của tag.

Script tự bật trên tag mọi anchor có trong `anchors.json` (gửi phím ID nếu anchor đang tắt),
rồi gửi bù sai số (`scale`, `bias_m`) và hệ số `iir_alpha` xuống tag (lệnh `C`, `L`, tag v3.0+).
Tag v3.0 tự bù và lọc IIR, nên khoảng cách nhận được đã bù sẵn và script không trừ `bias_m` lần nữa.
Đổi `anchors.json` rồi chạy lại script là đủ, không cần nạp lại tag.

## Chạy

```
python uwb_tracker.py --port COM6                 chạy trực tiếp từ board B
python uwb_tracker.py --port COM6 --log run.txt   vừa chạy vừa lưu dữ liệu
python uwb_tracker.py --replay run.txt            phát lại một lần đo đã lưu
python uwb_tracker.py --simulate                  tag giả lập, không cần phần cứng
thêm --imu                                         ghép IMU vào Kalman (tag v3.4+, xem dưới)
thêm --fps 20                                      giảm tốc độ vẽ nếu máy yếu (mặc định 30)
```

## Trên bản đồ

- Tam giác: anchor. Vòng tròn nét đứt: khoảng cách đo mới nhất tới anchor đó.
- Chấm xám: nghiệm least-squares thô (chưa lọc).
- Đường đỏ, chấm đỏ: quỹ đạo và vị trí sau Kalman. Elip đỏ: vùng tin cậy 2σ.
- Góc trái: tọa độ, vận tốc, số khoảng cách được dùng hoặc bị loại, số lần khởi động lại bộ lọc.

## Tham số trong `anchors.json`

| Tham số | Ý nghĩa |
|---|---|
| `x`, `y` | Vị trí anchor (m) |
| `bias_m` | Sai lệch cố định của khoảng cách tới anchor đó (m), lấy từ phép đo ở khoảng cách đã biết: `bias = đo được - thật` |
| `scale` | (Tùy chọn, mặc định 1) Hệ số tỉ lệ nếu hiệu chuẩn nhiều khoảng cách cho thấy sai số tăng theo khoảng cách. Tag tính `d = scale·d_đo − bias_m` |
| `iir_alpha` | Hệ số bộ lọc IIR trên tag, 0–1. Nhỏ thì mượt nhưng trễ; 1 là không lọc. 0.1 ở khung 25 ms: nhiễu còn ~0.23 lần, trễ ~225 ms |
| `range_sigma_m` | Độ nhiễu của một phép đo khoảng cách (std, khoảng 0.1 m) |
| `accel_sigma_mps2` | Mức "linh hoạt" của tag: nhỏ thì đường mượt nhưng trễ, lớn thì bám nhanh nhưng rung. Tag đi bộ: 0.5; di chuyển nhanh, đổi hướng gắt: 1.0 |

## Thuật toán

- EKF, trạng thái `[x, y, vx, vy]`, mô hình vận tốc không đổi.
- Mỗi khoảng cách tới là một lần cập nhật riêng, nên không cần chờ đủ 3 anchor.
- Khoảng cách lệch quá 3σ so với dự đoán thì bị loại (chống đo sai do vật cản / NLOS).
- Bộ lọc được khởi tạo từ nghiệm least-squares đầu tiên. Nếu nhiều nghiệm sạch liên
  tiếp không khớp với bộ lọc (bộ lọc "mất dấu"), nó được khởi tạo lại.

## Kiểm tra IMU trước khi ghép (`imu_check.py`)

Làm theo thứ tự của giáo trình IMU: chưa đạt bước trừ trọng lực thì chưa tích phân, chưa ghép Kalman.

```
python imu_check.py --port COM6 --seconds 120 still.txt   ghi log từ tag rồi phân tích
python imu_check.py run.txt                               phân tích log có sẵn (cả log của uwb_tracker --log)
```

- Thử tư thế: đặt tag nằm yên ~10 s trên từng mặt (6 mặt), di chuyển giữa các lần đặt.
  Mỗi đoạn đứng yên phải có `a_lin` ≈ 0 (đạt khi < 0.05 m/s²). Cột `|a| err` là sai số hiệu chuẩn
  6 mặt, không phụ thuộc bộ lọc tư thế.
- Thử dịch chuyển: đứng yên 5 s, đẩy thẳng 1–2 m, đứng yên 5 s. Script tích phân hai lần
  (vận tốc về 0 ở hai đầu) và in quãng đường để so với thước.
- Phần timing in Δt thực tế của các dòng IMU (tag đọc IMU xen giữa các lần đo UWB nên có mẫu trễ).

## Ghép IMU (`--imu`)

Chuỗi xử lý của giáo trình, UWB thay cho GPS:
IMU đã hiệu chuẩn → tư thế (bộ lọc bù gyro + trọng lực) → body sang world → trừ trọng lực →
EKF dự đoán với gia tốc làm đầu vào (100 Hz) → cập nhật bằng khoảng cách UWB.

- Trạng thái `[x, y, vx, vy, bx, by]`; `b` là bias gia tốc còn sót sau hiệu chuẩn (theo trục của tag).
- Khoảng cách dùng giá trị `raw` rồi bù `scale·raw − bias_m` ngay trong script: median/IIR/dead band
  trên tag gây trễ và nhiễu tương quan, trái với giả thiết của Kalman.
- Khi IMU thấy tag đứng yên (gyro nhỏ, gia tốc đều và khớp trọng lực) thì cập nhật vận tốc = 0 (ZUPT),
  nếu bộ lọc không phản đối; lúc đó cũng học thêm bias gyro còn sót.
- Cần tag v3.4+ (`DIST ... t <ms>`), để khoảng cách và IMU cùng một đồng hồ.
- Đường xám là EKF chỉ dùng UWB như trước, để so sánh.
- MPU6050 không có từ kế nên yaw không có mốc tuyệt đối: `imu.yaw0_deg` là góc từ trục x của bản đồ
  tới trục x của tag lúc bắt đầu, sau đó yaw đi theo gyro (sẽ trôi dần).

| Tham số `imu` | Ý nghĩa |
|---|---|
| `yaw0_deg` | Hướng trục x của tag so với trục x bản đồ lúc khởi động (độ, ngược chiều kim đồng hồ) |
| `accel_noise_mps2` | Nhiễu của gia tốc tuyến tính đưa vào dự đoán (cả sai số tư thế), khoảng 0.3–0.5 |
| `bias_walk_mps2` | Tốc độ trôi của bias gia tốc, khoảng 0.02 |
| `range_sigma_raw_m` | Nhiễu của khoảng cách thô (không qua lọc trên tag) dùng trong `--imu`, khoảng 0.3 |
| `raw_median` | Lấy trung vị N khoảng cách thô gần nhất trước EKF (1 = tắt; thử trên log thật không giúp) |

## Hình và bảng cho báo cáo (`report_figures.py`)

```
python report_figures.py
```

Tạo `report/fig1…fig9*.png` và `report/results.md` từ `walk_los.txt` và `pose.txt` (bố trí anchor của hai log này
nằm trong `anchors_walk.json`; `anchors.json` là bố trí đang dùng), không cần phần cứng:
quỹ đạo, sai số theo thời gian và CDF, mất UWB nhân tạo, sai số khoảng cách ở các góc, tác dụng của bộ lọc
trên tag, liên kết vô tuyến, nhiễu và Δt của IMU, trôi khi tích phân thuần IMU, dead reckoning theo cạnh, HDOP.

## Đánh giá offline (`evaluate.py`)

Phát lại một log qua cả hai bộ lọc (UWB-only và UWB+IMU) và so với quỹ đạo thật (đường gấp khúc theo mạch gạch):
sai số tới quỹ đạo, sai số 2D ở các góc dừng, và các lần cắt UWB nhân tạo (một anchor / tất cả).

```
python evaluate.py walk_los.txt --config anchors_walk.json --path "-0.6,-0.6 -3.6,-0.6 -3.6,0 -0.6,0 -0.6,-0.6" --plot run.png
```

Kết quả 2026-11-23 (walk_los, xe đẩy, có tầm nhìn thẳng, bias đã fit trên cùng log): UWB-only 12.2 cm,
UWB+IMU 13.1 cm trung bình tới quỹ đạo; ở góc ~15 cm cả hai; UWB+IMU không khởi động lại lần nào (UWB-only 7).
Chỉnh tham số fusion gần như không đổi kết quả: giới hạn nằm ở sai số khoảng cách UWB (bias, NLOS, anchor DWM1000).

Xử lý trên tag (`uwb_tag` v3.0), mỗi khung cố định 25 ms (40 Hz):
1. Đo cả 3 anchor. Gói trượt chỉ được thử lại khi khung còn đủ thời gian.
2. Bù sai số: `d_bù = scale·d_đo − bias_m`.
3. Trung vị 5 mẫu gần nhất (loại gai, số đo nhảy mức do phản xạ/NLOS).
4. Lọc IIR bậc 1: `d_lọc[n] = alpha·d_trungvị[n] + (1 − alpha)·d_lọc[n−1]`. Giá trị lệch quá 0.5 m
   trong một khung bị bỏ; lệch 4 khung liên tiếp thì bộ lọc lấy luôn giá trị mới.
5. Vùng chết ±2 cm: đầu ra chỉ đổi khi `d_lọc` ra khỏi ±2 cm quanh nó, nên tag đứng yên cho số ổn định.
6. In `DIST <id> <d_lọc> m raw <d_đo>`. Mỗi 5 s, dòng `SPREAD` cho std của khoảng cách
   thô (`std`) và sau lọc (`filt std`); dòng `IIR` cho số gai bị bỏ và số khung bị vượt.

Tag v3.0 không còn EKF (dòng `POS`); vị trí do EKF trên máy tính tính.

Mô phỏng (tag đi chậm ~0.3 m/s, nhiễu 0.12 m, 3% đo sai): sai số RMS của EKF khoảng
0.18 m, của least-squares thô khoảng 0.33 m.

## UWB + IMU 8 trạng thái (`uwb_tracker_fusion.py`)

Bản thử nghiệm thứ hai của bộ lọc ghép, chạy độc lập với `uwb_tracker.py --imu`: tư thế bằng quaternion
(`attitude_filter.py`), EKF 8 trạng thái `[x, y, vx, vy, d_yaw, b_ax, b_ay, b_gz]` (`uwb_imu_ekf.py`), tự căn hướng
ban đầu, nới R cho khoảng cách NLOS, ZUPT. Tham số và bố trí anchor phòng lab nằm trong `anchors_lab.json`.

```
python uwb_tracker_fusion.py --port COM6 --config anchors_lab.json
python uwb_tracker_fusion.py --replay lab_run1.txt --config anchors_lab.json
python evaluate_filter.py                  mô phỏng, so sánh LS / EKF cũ / EKF mới / UWB+IMU
```

- Luôn chạy với `--config anchors_lab.json` (hoặc file có các khóa `gyro_z_sigma_radps`, `accel_sigma_mps2`, …):
  với `anchors.json` script dùng tham số mặc định, và trên walk_los sai số trung bình là 21.5 cm thay vì 10.4 cm.
- Khoảng cách được gắn thời điểm máy tính nhận dòng; script chưa dùng `t <ms>` của tag v3.4+ như `uwb_tracker.py --imu`.
- Kết quả 2026-12-01 (walk_los phiên 3, bố trí `anchors_walk.json`, tham số `anchors_lab.json`): trung bình 10.4 cm,
  RMS 13.7 cm, 95% 28.0 cm, lớn nhất 52 cm, 0 lần khởi động lại. Tham số được chỉnh trên chính log này nên kết quả lạc quan.
  `lab_run1.txt` (tag v3.5, phòng lab, không có quỹ đạo thật): 2 phiên chạy hết, 0 lần khởi động lại.
- `stm32_uwb_imu_ekf.hpp`: bản C++ (6 trạng thái, float) để chạy trên tag; chưa được đưa vào `uwb_tag`.

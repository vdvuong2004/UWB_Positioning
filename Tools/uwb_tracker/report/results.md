# Kết quả thực nghiệm (tạo bởi report_figures.py)

Log: `walk_los.txt` phiên 3 (198 s, xe đẩy theo hình chữ nhật mạch gạch 3.0 × 0.6 m, có tầm nhìn thẳng tới 3 anchor) và `pose.txt` (IMU, 11990 mẫu).
Bias khoảng cách trong `anchors_walk.json` (A1 0.17 m, A3 0.03 m) được fit trên chính log này, nên sai số dưới đây là sau hiệu chuẩn.

## 1. Sai số định vị (khoảng cách tới quỹ đạo thật, cm)

| Bộ lọc | Trung bình | RMS | 95% | Max |
|---|---|---|---|---|
| EKF chỉ UWB | 12.2 | 16.4 | 30.0 | 81 |
| EKF UWB + IMU | 13.0 | 17.7 | 31.8 | 76 |

Sai số 2D khi dừng ở góc (vị trí thật biết chính xác, 59 s dữ liệu):

| Bộ lọc | Trung bình | RMS | 95% | Max |
|---|---|---|---|---|
| EKF chỉ UWB | 14.9 | 18.2 | 29.8 | 42 |
| EKF UWB + IMU | 15.4 | 18.8 | 30.4 | 35 |

Khởi động lại bộ lọc (mất bám): chỉ UWB 7 lần, UWB + IMU 0 lần. Cập nhật vận tốc 0 (ZUPT): 5871. Tag đứng yên 30% thời gian.

## 2. Mất tín hiệu UWB nhân tạo (2 s mỗi 10 s, 20 lần, cm)

| Trường hợp | Bộ lọc | TB trong lúc mất | RMS | 95% | Max | TB lúc kết thúc |
|---|---|---|---|---|---|---|
| Mất anchor 2 | Chỉ UWB | 8.9 | 11.4 | 24.3 | 30 | 8.2 |
| Mất anchor 2 | UWB + IMU | 10.4 | 13.5 | 26.9 | 34 | 9.8 |
| Mất cả 3 anchor | Chỉ UWB | 16.7 | 28.1 | 45.3 | 188 | 11.3 |
| Mất cả 3 anchor | UWB + IMU | 18.1 | 25.0 | 52.4 | 100 | 21.0 |

## 3. Khoảng cách UWB khi tag đứng yên ở góc (khoảng cách thô, chưa bù)

| Anchor | Góc (x, y) | Khoảng cách thật (m) | TB đo (m) | Sai số (cm) | Độ lệch chuẩn thô (cm) | Độ lệch chuẩn sau lọc trên tag (cm) | Số mẫu |
|---|---|---|---|---|---|---|---|
| 1 | (-3.6, -0.6) | 0.85 | 0.97 | +12.5 | 11.1 | 3.4 | 549 |
| 1 | (-3.6, 0.0) | 0.60 | 0.76 | +16.2 | 11.3 | 2.4 | 458 |
| 1 | (-0.6, -0.6) | 3.65 | 3.85 | +19.6 | 12.8 | 3.3 | 1337 |
| 2 | (-3.6, -0.6) | 2.68 | 2.61 | -6.9 | 12.6 | 7.1 | 547 |
| 2 | (-3.6, 0.0) | 2.16 | 2.14 | -2.6 | 11.0 | 3.0 | 454 |
| 2 | (-0.6, -0.6) | 3.00 | 3.27 | +26.7 | 20.7 | 17.7 | 1241 |
| 3 | (-3.6, -0.6) | 3.65 | 3.76 | +11.5 | 11.5 | 2.7 | 551 |
| 3 | (-3.6, 0.0) | 3.60 | 3.64 | +4.2 | 10.8 | 1.4 | 457 |
| 3 | (-0.6, -0.6) | 0.85 | 0.89 | +4.6 | 14.2 | 7.9 | 1339 |

Sai số trung bình theo anchor (= bias cần bù): anchor 1: +16.1 cm, anchor 2: +5.7 cm, anchor 3: +6.8 cm

## 4. Liên kết vô tuyến trong phiên (39 cửa sổ thống kê 5 s)

| Anchor | Tỉ lệ phản hồi | Tần số đo (Hz) | Mức thu RX TB (dBm) | Công suất phát hay dùng |
|---|---|---|---|---|
| 1 | 98.8% (7545/7637) | 39.5 | -83 | 0x80 |
| 2 | 96.4% (7364/7637) | 38.5 | -86 | 0xC0 |
| 3 | 99.6% (7606/7638) | 39.8 | -85 | 0x80 |

## 5. IMU khi đứng yên (`pose.txt`)

Lấy mẫu: Δt trung bình 10.01 ms, trung vị 10.0 ms, lớn nhất 102 ms, 2 lần > 20 ms (0.02%). IMU được đọc xen giữa các lần đo UWB, nên bộ lọc dùng Δt đo được chứ không giả định 10 ms.

12 đoạn đứng yên ≥ 2 s:

| Đại lượng | x | y | z |
|---|---|---|---|
| Nhiễu gia tốc, độ lệch chuẩn (mg) | 2.2 | 1.4 | 2.3 |
| Nhiễu gyro, độ lệch chuẩn (°/s) | 0.090 | 0.191 | 0.061 |
| Bias gyro còn lại sau bù lúc khởi động, TB (°/s) | -0.043 | +0.018 | +0.002 |

Sai số |a| so với 1 g: +0.032 … +0.044 m/s². Gia tốc tuyến tính sau khi trừ trọng lực: trung bình 0.043 m/s², lớn nhất 0.068 m/s² (ngưỡng đạt < 0.05: 11/12 đoạn).

Tích phân kép thuần IMU trong đoạn đứng yên dài nhất (15 s): vị trí trôi 2.4 cm sau 1 s, 30 cm sau 5 s, 137 cm sau 14 s: gia tốc dư chỉ 0.01–0.04 m/s² sau hai lần tích phân đã thành sai số cỡ mét.

## 6. Dead reckoning chỉ bằng IMU giữa hai lần dừng (vận tốc = 0 ở hai đầu)

| Lần | Thời gian đẩy (s) | Cạnh thật (m) | IMU tính được (m) | Sai số (m) | Vận tốc trôi ở cuối (m/s) |
|---|---|---|---|---|---|
| 1 | 15.3 | 3.00 | 7.11 | +4.11 | 2.13 |
| 2 | 5.5 | 0.60 | 0.58 | -0.02 | 0.26 |
| 3 | 21.8 | 3.00 | 8.95 | +5.95 | 3.48 |
| 4 | 13.2 | 3.00 | 5.51 | +2.51 | 1.60 |
| 5 | 5.1 | 0.60 | 0.59 | -0.01 | 0.27 |
| 6 | 18.1 | 3.00 | 5.03 | +2.03 | 2.72 |
| 7 | 22.2 | 3.00 | 17.31 | +14.31 | 4.82 |
| 8 | 16.3 | 3.00 | 3.71 | +0.71 | 2.79 |

## 7. Hình học anchor: HDOP tại các góc quỹ đạo 1.16, 1.47, 1.19, 1.73 (sai số vị trí ≈ HDOP × sai số khoảng cách).


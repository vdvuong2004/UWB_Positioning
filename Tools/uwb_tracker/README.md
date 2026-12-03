# UWB tracker: Kalman filter + bản đồ 2D

Đọc khoảng cách từ tag (sketch `uwb_tag`) qua USB, lọc bằng
Kalman (EKF) kết hợp IMU của tag rồi vẽ vị trí tag lên bản đồ 2D theo thời gian thực.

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
python uwb_tracker.py --simulate                  tag giả lập (IMU + UWB + một đợt NLOS), không cần phần cứng
thêm --raw                                         chỉ vẽ nghiệm least-squares thô, không EKF
thêm --config anchors_walk.json                    bố trí anchor khác (mặc định anchors.json)
thêm --fps 20                                      giảm tốc độ vẽ nếu máy yếu (mặc định 30)
```

Khi chạy trực tiếp, bấm `f` trong cửa sổ bản đồ để đổi chu kỳ đo của tag.

## Trên bản đồ

- Tam giác: anchor. Vòng tròn: khoảng cách đo mới nhất tới anchor đó.
- Chấm xám: nghiệm least-squares thô (chưa lọc).
- Đường đỏ, chấm đỏ: quỹ đạo và vị trí sau EKF. Elip đỏ: vùng tin cậy 2σ. Vạch đỏ sẫm: hướng của tag (IMU).
- Góc trái: chế độ (`UWB+IMU` / `UWB-ONLY`, `STILL (ZUPT)` / `MOVING`), tọa độ, vận tốc, tư thế và trạng thái căn
  hướng, khoảng cách tới từng anchor, số mẫu IMU, số khoảng cách được dùng / bị loại, số lần khởi động lại, số ZUPT.

## Thuật toán

Chuỗi xử lý của giáo trình IMU, UWB thay cho GPS:
IMU đã hiệu chuẩn → tư thế (`attitude_filter.py`: bộ lọc bù quaternion, gyro + trọng lực) → body sang world →
trừ trọng lực → EKF dự đoán với gia tốc làm đầu vào (100 Hz) → cập nhật bằng từng khoảng cách UWB (`uwb_imu_ekf.py`).

- Trạng thái 8 chiều `[x, y, vx, vy, d_yaw, b_ax, b_ay, b_gz]`: vị trí, vận tốc, độ lệch hướng giữa khung IMU và
  bản đồ, bias gia tốc còn sót (trục x/y của tag), bias gyro z.
- MPU6050 không có từ kế: hướng ban đầu tự căn bằng cách so quãng dịch chuyển của UWB với của IMU ở lần di chuyển
  đầu tiên (`auto_align_yaw`), hoặc đặt sẵn bằng `initial_yaw_deg`. Trước khi căn xong, EKF chạy mô hình vận tốc không đổi.
- Khoảng cách dùng giá trị `raw` rồi bù `scale·raw − bias_m` ngay trong script (`use_raw_range`): median/IIR/dead band
  trên tag gây trễ và nhiễu tương quan, trái với giả thiết của Kalman.
- Chống NLOS bất đối xứng: khoảng cách dài hơn dự đoán (bị che) thì được nới R hoặc bị loại; ngắn hơn hẳn thì loại,
  trừ khi một anchor lặp lại ≥ 3 lần liền (bộ lọc đã trôi, anchor vừa có lại tín hiệu sạch).
- Tag đứng yên (gia tốc ≈ 1 g, gyro nhỏ, 0.35 s) thì cập nhật vận tốc = 0 (ZUPT) và học bias gyro z.
- Bộ lọc khởi tạo từ nghiệm least-squares đầu tiên; chỉ khởi động lại khi nhiều nghiệm sạch liên tiếp không khớp và
  không còn 2 anchor nào đồng ý với bộ lọc.
- Không có dòng IMU (tag cũ, IMU tắt): tự chuyển sang EKF chỉ UWB, mô hình vận tốc không đổi.
- Chạy theo đồng hồ của tag (`t <ms>` trên dòng `DIST`, tag v3.4+), nên chạy trực tiếp, phát lại và `evaluate.py` cho
  cùng một kết quả. Tag cũ không có `t`: dùng giờ máy tính nhận dòng.

## Tham số trong `anchors.json`

| Tham số | Ý nghĩa |
|---|---|
| `x`, `y` | Vị trí anchor (m) |
| `bias_m` | Sai lệch cố định của khoảng cách tới anchor đó (m), lấy từ phép đo ở khoảng cách đã biết: `bias = đo được - thật` |
| `scale` | (Tùy chọn, mặc định 1) Hệ số tỉ lệ nếu hiệu chuẩn nhiều khoảng cách cho thấy sai số tăng theo khoảng cách. Tag tính `d = scale·d_đo − bias_m` |
| `iir_alpha` | Hệ số bộ lọc IIR trên tag, 0–1. Nhỏ thì mượt nhưng trễ; 1 là không lọc. 0.1 ở khung 25 ms: nhiễu còn ~0.23 lần, trễ ~225 ms. Chỉ ảnh hưởng khoảng cách đã lọc (`use_raw_range: false`) |
| `map_size_m` | Cạnh của khung bản đồ vuông (m); bỏ đi thì khung vừa các anchor |

Tham số bộ lọc có giá trị mặc định trong `DEFAULTS` của `uwb_tracker.py` (chỉnh trên `walk_los.txt`); ghi khóa cùng tên
vào `anchors.json` để đổi:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `range_sigma_m` | 0.12 | Nhiễu một phép đo khoảng cách (m) |
| `accel_sigma_mps2` | 0.45 | Nhiễu gia tốc tuyến tính đưa vào dự đoán khi có IMU |
| `accel_sigma_no_imu_mps2` | 0.80 | Độ "linh hoạt" của mô hình vận tốc không đổi khi không có IMU |
| `gyro_z_sigma_radps` | 0.002 | Nhiễu gyro z (trôi hướng); 0.015 làm 5 s mất tín hiệu sai 165 cm thay vì 67 cm |
| `gyro_bias_rw_radps` | 0.0005 | Tốc độ trôi của bias gyro z |
| `accel_bias_rw_mps2` | 0.0015 | Tốc độ trôi của bias gia tốc |
| `initial_yaw_deg` | null | Hướng trục x của tag so với trục x bản đồ lúc khởi động; null = tự căn |
| `auto_align_yaw` | true | Tự căn hướng ban đầu |
| `use_raw_range` | true | Dùng khoảng cách thô (bù trong script) thay vì khoảng cách đã lọc trên tag |

## Kiểm tra IMU trước khi ghép (`imu_check.py`)

Làm theo thứ tự của giáo trình IMU: chưa đạt bước trừ trọng lực thì chưa tích phân, chưa ghép Kalman.
Dùng cùng bộ lọc tư thế với tracker (`attitude_filter.py`).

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

## Hình và bảng cho báo cáo (`report_figures.py`)

```
python report_figures.py
```

Tạo `report/fig1…fig9*.png` và `report/results.md` từ `walk_los.txt` và `pose.txt` (bố trí anchor của hai log này
nằm trong `anchors_walk.json`; `anchors.json` là bố trí đang dùng), không cần phần cứng:
quỹ đạo, sai số theo thời gian và CDF, mất UWB nhân tạo, sai số khoảng cách ở các góc, tác dụng của bộ lọc
trên tag, liên kết vô tuyến, nhiễu và Δt của IMU, trôi khi tích phân thuần IMU, dead reckoning theo cạnh, HDOP.

## Hiệu chuẩn khoảng cách (`calibrate.py`)

1. Hiệu chuẩn từng cặp tag–anchor: tag đứng yên 40 s ở mỗi khoảng cách đo bằng thước (0,5–6 m, thẳng hàng, có tầm nhìn
   thẳng), mỗi khoảng cách một log, liệt kê trong `pairs.csv` (`file,anchor,d`):

```
python uwb_tracker.py --port COM6 --config anchors_cal.json --log cal_pair/A1_1m.txt
python calibrate.py cal_pair/pairs.csv --config anchors_cal.json --plot cal_pair --write anchors_cal.json
python calibrate.py cal_pair/pairs.csv --config anchors_cal.json --into anchors_walk.json --write anchors_walk_cal.json
```

2. Kiểm chứng ở các điểm 2D đã biết (`points.csv`: `file,x,y`), không fit lại:

```
python calibrate.py cal_pts/points.csv --config anchors_cal.json --validate --plot cal_pts
```

Cho từng anchor: sai số khoảng cách thô theo khoảng cách thật, fit `bias` và `scale + bias`, RMS trên dữ liệu và RMS
kiểm tra chéo bỏ-một-điểm (chọn mô hình theo con số này); với các điểm 2D còn có sai số vị trí trước/sau bù.
`--validate` đánh giá hệ số đang có trong `--config` thay vì fit trên dữ liệu đó. `--into` ghi hệ số vào cấu hình của
một log khác để `evaluate.py` đánh giá với hệ số độc lập.

Lưu ý: giữ nguyên module trên mỗi ID anchor (bias thuộc về cặp module). Bias trôi ~10 cm giữa các ngày
(12-01 so với 12-03), nên hiệu chuẩn lại trong cùng buổi với lần đo đánh giá. Đặt anchor ngang độ cao anten tag,
nếu không thì dùng `--dz`. Dữ liệu mẫu: `cal_pair/` (tag v3.5, 12-01), `cal_v36/` (tag v3.6, 12-03, hệ số đang dùng);
`clk_A*_1m.txt`: log tĩnh 1 m từng anchor để so `raw` với `rf`.

## Đánh giá offline (`evaluate.py`, `evaluate_filter.py`)

Phát lại một log qua tracker hai lần, có và không có dòng IMU (UWB+IMU và chỉ UWB), rồi so với quỹ đạo thật (đường gấp
khúc theo mạch gạch): sai số tới quỹ đạo, sai số 2D ở các góc dừng, và các lần cắt UWB nhân tạo (một anchor / tất cả).

```
python evaluate.py walk_los.txt --config anchors_walk.json --path "-0.6,-0.6 -3.6,-0.6 -3.6,0 -0.6,0 -0.6,-0.6" --plot run.png
python evaluate_filter.py      mô phỏng có NLOS: least-squares / EKF chỉ UWB đời cũ / tracker không IMU / tracker có IMU
```

Kết quả 2026-12-02 (walk_los phiên 3, xe đẩy, có tầm nhìn thẳng; bias và tham số bộ lọc chỉnh trên cùng log nên lạc quan):
tới quỹ đạo UWB+IMU trung bình 10.4 cm (RMS 13.6, 95% 27.3, max 48), chỉ UWB 11.0 cm; ở góc 12.5 / 14.5 cm; 0 lần
khởi động lại. Mất anchor 2 trong 2 s: UWB+IMU 17.4 cm (95% 70 cm), kém chỉ UWB (8.4 cm): hướng còn trôi khi chỉ còn
2 anchor. Bộ lọc cũ (EKF 6 trạng thái, đã bỏ) cho 13.0 cm trên cùng log.

Xử lý trên tag (`uwb_tag` v3.6), mỗi khung cố định 25 ms (40 Hz):
1. Đo cả 3 anchor. Gói trượt chỉ được thử lại khi khung còn đủ thời gian. Khoảng cách thô dùng lệch xung
   nhịp đã lọc thông thấp của anchor đó (`CLK_ALPHA`, lệnh `k`).
2. Bù sai số: `d_bù = scale·d_đo − bias_m`.
3. Trung vị 5 mẫu gần nhất (loại gai, số đo nhảy mức do phản xạ/NLOS).
4. Lọc IIR bậc 1: `d_lọc[n] = alpha·d_trungvị[n] + (1 − alpha)·d_lọc[n−1]`. Giá trị lệch quá 0.5 m
   trong một khung bị bỏ; lệch 4 khung liên tiếp thì bộ lọc lấy luôn giá trị mới.
5. Vùng chết ±2 cm: đầu ra chỉ đổi khi `d_lọc` ra khỏi ±2 cm quanh nó, nên tag đứng yên cho số ổn định.
6. In `DIST <id> <d_lọc> m raw <d_đo> t <ms> rf <d_đo theo lệch xung nhịp từng lần>`. Mỗi 5 s, dòng `SPREAD` cho std của khoảng cách
   thô (`std`) và sau lọc (`filt std`); dòng `IIR` cho số gai bị bỏ và số khung bị vượt.

Tag v3.0 không còn EKF (dòng `POS`); vị trí do EKF trên máy tính tính.


## Chạy bộ lọc trên tag

`stm32_uwb_imu_ekf.hpp`: bản C++ (6 trạng thái, float) để chạy trên tag; chưa được đưa vào `uwb_tag`.

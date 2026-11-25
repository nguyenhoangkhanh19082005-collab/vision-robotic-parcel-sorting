# Hướng dẫn cho người mới: Hệ thống phân loại kiện hàng

Cập nhật 25/11/2026. Tài liệu này giúp bạn đi từ "chưa biết gì" tới chạy được phần mềm, hiểu code nằm ở đâu và sửa được an toàn. Đọc theo thứ tự; mục 1–4 không cần phần cứng.

## 1. Hệ thống làm gì (đọc trong 5 phút)

Một kiện hàng thương mại điện tử đi qua trạm theo đúng 5 bước. Giao diện cũng hiện đúng 5 bước này:

| Bước | Thiết bị | Việc xảy ra |
|---|---|---|
| 1. Camera kiểm tra | Webcam 2K nhìn từ trên xuống | Băng tải đang chạy; khi kiện nằm trọn khung hình, phần mềm dừng băng, chụp loạt ảnh, đọc QR trên tem, kiểm tra tem rách, logo, hư hỏng, rồi tra mã vận đơn trong bảng `orders` trên Supabase |
| 2. Tới điểm gắp | Băng tải + ESP32 + cảm biến quang | Kiện **đạt** chạy tới cảm biến; ESP32 tự dừng băng sau 2200 ms. Kiện **loại** chạy qua và rơi xuống sọt lỗi ở cuối băng |
| 3. Chờ gắp | | Băng đứng yên chờ robot, hoặc chờ người nhấc kiện rồi bấm **Đã lấy kiện** |
| 4. Robot thả vào thùng | Cánh tay robot 6 trục | Gắp kiện, thả vào 1 trong 3 thùng theo vùng giao hàng của đơn |
| 5. Lưu lên web | Supabase | Mỗi kiện ghi 1 dòng vào `sorting_logs`; trigger trong database chuyển đơn sang `SORTED` |

Code gồm 3 phần, nằm cạnh nhau trong gói:

| Thư mục | Là gì | Tự chạy riêng được? |
|---|---|---|
| `Webcamandconveyor/too/MachineVision/` | Camera, nhận dạng, băng tải, chu trình tự động, gửi Supabase | Có |
| `robotarm-6-axis/` | Cánh tay robot: firmware, GUI điều khiển, động học, CAD | Có |
| `SortingStation/` | **Ứng dụng chính của trạm**: ghép 2 phần trên vào một cửa sổ, thêm digital twin toàn trạm và bộ tuần tự gắp – thả | Cần 2 thư mục kia nằm đúng chỗ |

**Không đổi tên hay di chuyển 3 thư mục này.** SortingStation tìm 2 thư mục còn lại theo đường dẫn tương đối ghi trong `SortingStation/config/station.yaml`.

## 2. Cài đặt lần đầu (Windows 10/11)

Cần: Python **3.12** (tích chọn "Add to PATH" khi cài), Git (không bắt buộc), khoảng 3 GB trống.

Mở PowerShell **tại thư mục gốc của gói** (thư mục chứa file này), rồi chạy lần lượt:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r robotarm-6-axis\requirements.txt
.\.venv\Scripts\python.exe -m pip install -e "Webcamandconveyor\too\MachineVision[dev,database]"
```

- `.venv` phải nằm ở thư mục gốc, vì `SortingStation\run_station.bat` gọi `..\.venv`.
- Lệnh cuối cài kèm thư viện Supabase (`database`) và pytest (`dev`).
- Cài xong, thử: `.\.venv\Scripts\python.exe -c "import cv2, PyQt6, pyvista, zxingcpp; print('ok')"`

## 3. Chạy lần đầu, không cần phần cứng

**Mở trạm:**

```powershell
SortingStation\run_station.bat
```

Không có camera, băng tải hay robot thì phần mềm vẫn mở được:
- Robot chạy chế độ **mô phỏng**, chỉ cử động trên mô hình 3D.
- Ô **Băng tải** báo "chưa cấu hình", ô **Camera** báo "mất kết nối".
- Hộp thoại "Supabase chưa sẵn sàng… chế độ kiểm tra cục bộ" là bình thường khi chưa có file `.env` (xem mục 5.4).

Đi một vòng các tab để làm quen:

| Tab | Dùng để |
|---|---|
| **Vận hành** | Màn hình chính khi chạy trạm: camera, nút chạy tự động, kết quả từng kiện, số liệu ca |
| **Mô hình 3D** | Digital twin lớn: xoay (chuột trái), dịch (chuột phải), zoom (con lăn) |
| **Băng tải & camera** | Chạy băng tải bằng tay, xem độ nét ảnh, lấy mẫu logo |
| **Robot** | GUI robot gốc: jog từng khớp, kết nối USB, lưu gốc |
| **Phân loại & tư thế** | Bảng tư thế gắp – thả, dạy tư thế, kiểm tra tầm với |

**Chạy test** để chắc môi trường đã đúng:

```powershell
cd SortingStation
..\.venv\Scripts\python.exe -m pytest -q
cd ..\Webcamandconveyor\too\MachineVision
..\..\..\.venv\Scripts\python.exe -m pytest -q
```

Kết quả mong đợi:
- SortingStation: 22 test đạt.
- MachineVision: các test đạt. Các test phát lại ảnh băng tải thật báo *skipped* vì bộ ảnh không có trong gói (mục 8).

## 4. Bản đồ code: muốn hiểu hoặc sửa X thì mở file nào

Đường dẫn MachineVision tính từ `Webcamandconveyor/too/MachineVision/src/machine_vision/`.

| Muốn hiểu / sửa | File |
|---|---|
| Khi nào camera dừng kiện (nằm trọn khung, bỏ qua vệt sáng, kiện đặt chéo) | `services/arrival.py` |
| Trình tự chạy tự động (dừng, kiểm tra, chuyển tới điểm gắp, đẩy kiện lỗi, chạy lùi) | `services/station_cycle.py`, nối với GUI ở `ui/auto_cycle.py` |
| Kiểm tra một kiện (chọn ảnh, nắn tem, QR, logo, tem rách) | `services/pipeline.py`, `readers/qr_reader.py`, `readers/logo_reader.py`, `services/label_integrity.py` |
| Quyết định Đạt / Loại / Cần xem lại | `services/classifier.py` |
| Tra đơn và gửi kết quả lên Supabase | `repositories/shipments.py`, `repositories/sorting_logs.py` |
| Lệnh UDP tới ESP32 băng tải | `controllers/conveyor_udp.py`; ESP32 giả lập cho test: `controllers/fake_esp32.py` |
| Giao diện (bố cục, màu, chữ) | `ui/main_window.py`, `ui/station_theme.py` |
| Firmware băng tải (Arduino) | `Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/conveyor_sensor.ino` |
| Ghép robot vào trạm, nút Dừng toàn trạm | `SortingStation/sorting_station/main_window.py` |
| Thứ tự gắp – thả, chọn thùng theo vùng | `SortingStation/sorting_station/sorting.py` và `config/station.yaml` |
| Động học robot (FK/IK) dùng trong trạm | `SortingStation/sorting_station/robot_model.py` |
| GUI robot gốc, firmware robot | `robotarm-6-axis/main.py`, `robotarm-6-axis/robotarmver2/` |

Nhật ký mọi thay đổi, kèm lý do và kết quả test: `logs/CHANGELOG.md` trong từng thư mục. Đây là cách nhanh nhất để hiểu vì sao code được viết như hiện tại.

## 5. Nối phần cứng

### 5.1. Mạng

| Thiết bị | IP | Cổng |
|---|---|---|
| ESP32 + W5500 băng tải | `192.168.2.100` | UDP 8120 (lệnh), 8121 (sự kiện) |
| Laptop (card Ethernet nối băng tải) | `192.168.2.10`, mask `255.255.255.0` | |
| Robot | **Chỉ nối USB**, Serial 115200 | |

Firmware robot hiện tại tắt Ethernet (`USE_W5500 0` trong `robotarmver2.ino`), vì 2 chân SPI của W5500 (GPIO10, GPIO11) đã dùng để bật bơm hút và van. Vì vậy robot **không nối LAN được**, kể cả khi GUI vẫn hiện nút kết nối LAN. Giữ `robot.connection: "usb"` trong `station.yaml`. Muốn dùng lại LAN phải dời bơm và van sang chân khác, đặt `USE_W5500 1`, rồi nạp lại firmware.

### 5.2. Băng tải

1. Nạp firmware **v2.1** bằng Arduino IDE: board *DOIT ESP32 DEVKIT V1*, core esp32 3.3.x, thư viện *Ethernet*. Các bước chi tiết: `firmware/conveyor_sensor/NAP_FIRMWARE.md`. Rút nguồn motor trước khi nạp.
2. Mở Serial Monitor ở tốc độ 115200: phải thấy `FW v2.1`.
3. Trong phần mềm, tab **Băng tải & camera**: nhấn **Kiểm tra kết nối**, rồi **Dừng** (đợi xác nhận), rồi thử **Chạy tiến** ở PWM thấp.

### 5.3. Camera và robot

- **Camera:** cắm webcam, rồi nhấn **Kết nối camera** ở trang Vận hành. Mỗi lần camera hoặc đèn bị xê dịch: lấy hết kiện khỏi băng, nhấn **Chụp nền trống**.
- **Robot:** nạp firmware `robotarm-6-axis/robotarmver2/robotarmver2.ino` bằng Arduino IDE:
  - Board *ESP32S3 Dev Module*, core esp32 3.3.x. USB CDC On Boot: Default, Flash 4 MB, PSRAM: Disabled.
  - Thư viện *TMCStepper* và *Ethernet*. File vẫn khai báo Ethernet nên vẫn cần thư viện này để biên dịch.
  - **Không nạp** các file `.ino` trong `robotarm-6-axis/tests/` hay `Changes/`. Đó là firmware thử từng động cơ hoặc bản cũ; firmware thử xung từng làm J4 tự quay khi nhận lệnh từ GUI.

  Sau đó vào tab **Robot**, kết nối **USB**, rồi **lưu gốc**. Chưa lưu gốc thì trạm không cho robot chạy chu trình. Lắp đặt lần đầu phải dạy tư thế gắp và thả ở tab **Phân loại & tư thế** (xem `SortingStation/README.md`, mục "Hiệu chuẩn trước khi chạy thật").

### 5.4. Gửi kết quả lên web (Supabase)

Tạo file `Webcamandconveyor/too/MachineVision/.env` (chép từ `.env.example`), gồm 2 dòng:
```
SUPABASE_URL=https://<project-id>.supabase.co
SUPABASE_KEY=<key máy trạm>
```
Xin URL và key từ người quản lý project Supabase của nhóm. **Không gửi file này qua nhóm chat, không đưa lên Git.** Hướng dẫn đầy đủ: `Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md`.

### 5.5. Chạy trạm thật

Làm theo `SortingStation/docs/HUONG_DAN_VAN_HANH.md`. Tài liệu này có từng bước vận hành, cách xử lý từng thông báo lỗi, và gợi ý khi quay video demo.

**An toàn:**
- Nút **Dừng toàn trạm** và nút **Dừng** trên phần mềm chỉ là gói tin mạng, không phải nút dừng khẩn. Luôn có nút dừng khẩn hoặc công tắc ngắt nguồn motor trong tầm tay khi chạy băng tải hay robot.
- Lăn chuột không làm đổi thanh trượt (để tránh jog robot ngoài ý muốn). Muốn đổi giá trị thì kéo thanh hoặc gõ số.

## 6. Những thông số hay phải chỉnh

| Thông số | File | Ý nghĩa |
|---|---|---|
| `station_cycle.speed: 40` | `MachineVision/config/default.yaml` | PWM băng tải khi chạy tự động (cố định) |
| `station_cycle.pick_stop_delay_ms: 2200` | như trên | Kiện dừng sớm trước điểm gắp thì tăng số này, dừng quá thì giảm. Không cần nạp lại firmware |
| `station_cycle.manual_pick_s: 0` | như trên | 0: không có robot thì chờ bấm **Đã lấy kiện** |
| `station_cycle.backup_max_s: 15` | như trên | Thời gian tối đa chạy lùi để đưa kiện bị cuốn qua camera về kiểm tra |
| `station_cycle.arrival.*` | như trên | Vùng camera xét kiện, ngưỡng phân biệt kiện với vệt sáng |
| `controller.host`, `controller.port` | như trên | Địa chỉ ESP32 băng tải |
| `supabase.enabled`, `classification.local_test_mode` | như trên | Bật hoặc tắt tra đơn và gửi web |
| `label_format: "A7"` | như trên | Khổ tem đang dùng (A7 hiện tại, hoặc A6) |
| `robot.connection: "usb"` | `SortingStation/config/station.yaml` | Cách nối robot. Giữ `usb`: firmware hiện tại không có LAN (mục 5.1) |
| `sorting.destination_map` | như trên | Sọt của đơn (1–5) thuộc thùng nào: Đồng bằng / Trung du / Lỗi |

Sửa xong thì đóng phần mềm rồi mở lại.

## 7. Quy trình khi sửa code

1. Đọc đoạn tương ứng trong `logs/CHANGELOG.md` để biết lý do code đang viết như vậy.
2. Sửa code.
3. Chạy test (mục 3). Nếu sửa phần camera dừng kiện hoặc chu trình, chạy thêm phát lại bản ghi thật (cần bộ ảnh, mục 8):
   ```powershell
   ..\..\..\.venv\Scripts\python.exe scripts\replay_station_runs.py dataset\station_runs --expect dataset\station_runs\manifest.json
   ```
4. Thử trên băng thật. Mỗi lần chạy tự động được ghi vào `MachineVision/logs/runs/<giờ chạy>/`. Có lỗi thì phát lại đúng lần đó để tìm nguyên nhân:
   ```powershell
   ..\..\..\.venv\Scripts\python.exe scripts\replay_station_runs.py logs\runs\<giờ chạy>
   ```
5. Ghi một mục vào `logs/CHANGELOG.md`: ngày, việc đã làm, file đã đổi, kết quả test.

## 8. Những thứ không có trong gói

| Thứ | Vì sao | Lấy ở đâu |
|---|---|---|
| `.env` (key Supabase) | Bảo mật | Người quản lý Supabase của nhóm |
| Ảnh kiện, ảnh tem, bộ ảnh `dataset/`, bản ghi chạy băng tải | Tem in họ tên, địa chỉ, số điện thoại người nhận | Xin trực tiếp nhóm (chép bằng ổ cứng, không đưa lên mạng) |
| `.venv` (thư viện Python) | Nặng, cài lại được | Mục 2 |
| File STEP lớn hơn 100 MB | Giới hạn GitHub | Bản nén `.step.zip` trong `robotarm-6-axis/assets/` |

## 9. Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `run_station.bat` đóng ngay | Chưa có `.venv` ở thư mục gốc, hoặc cài thiếu thư viện. Chạy lại mục 2 |
| `ModuleNotFoundError: supabase` | Chạy lại lệnh cài MachineVision có `[dev,database]` |
| Bấm Kiểm tra kết nối băng tải không thấy phản hồi | Sai IP card mạng, hoặc chưa nạp firmware v2.1. Kiểm tra mục 5.1 và Serial Monitor |
| Camera không dừng kiện nào | Camera hoặc đèn bị xê dịch: lấy hết kiện, nhấn **Chụp nền trống** |
| Báo "Ánh sáng khác hẳn lúc chụp ảnh nền" | Đèn bị tắt: bật lại đèn |
| Kiện tốt bị "Loại" vì "Waybill not found" | Mã vận đơn chưa có trong bảng `orders` trên Supabase |
| Ô Web báo "mất kết nối, n chờ gửi" | Mất mạng. Kết quả nằm chờ trong `captures/supabase_outbox.jsonl` và tự gửi khi có mạng. Đừng xóa file này |
| Mô hình 3D trống hoặc đen | Driver card đồ họa không hỗ trợ OpenGL; cập nhật driver |

## 10. Từ điển nhanh

| Từ | Nghĩa |
|---|---|
| PASS / REJECT / MANUAL_REVIEW | Đạt / Loại / Cần xem lại, kết luận cho từng kiện |
| PWM | Mức công suất cấp cho motor băng tải (1–255); trạm dùng 40 |
| Điểm gắp | Chỗ kiện dừng cho robot gắp, ngay sau cảm biến quang |
| Outbox | File chứa kết quả chưa gửi được lên web, tự gửi bù khi có mạng |
| Digital twin | Mô hình 3D của trạm chạy theo trạng thái thật |
| Lưu gốc | Ghi vị trí 0 của các khớp robot; bắt buộc trước khi chạy robot thật |
| Ảnh nền trống | Ảnh băng tải không có kiện; camera so với ảnh này để biết lúc nào có kiện |
| Chạy lùi | Băng chạy ngược để đưa kiện bị cuốn qua camera về kiểm tra |

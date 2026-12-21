<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

# Cánh tay robot 6 trục: động học và firmware

<p align="center">
  <img src="docs/media/robot_chu_trinh_gap_tha.gif" width="760" alt="Robot chạy một chu trình gắp thả, góc khớp tính bằng động học nghịch">
</p>
<p align="center"><i>Một chu trình gắp thả tính bằng động học nghịch. Đường xanh là vệt đầu hút, góc 6 khớp hiện ở góc trái.</i></p>

![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS-2E8B57)
![TMC2209](https://img.shields.io/badge/Driver-TMC2209-6A5ACD)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Kinematics](https://img.shields.io/badge/Kinematics-PoE%20%2B%20DLS-F59E0B)

Thư mục này chứa **bộ não chuyển động** của cánh tay robot in 3D:
- **Động học** (Python, chạy trên máy tính): đổi giữa "6 góc khớp" và "vị trí đầu hút".
- **Firmware** (C++, chạy trên ESP32-S3): đổi góc khớp thành xung cho 6 động cơ bước và tạo chuyển động mượt.

> **Thuộc** dự án [Trạm phân loại kiện hàng tự động](../README.vi.md). Các chi tiết in 3D của tay máy nằm ở [README cơ khí CAD](assets/README.vi.md); giao diện điều khiển robot đặt cạnh mã này (`main.py`).

## Mục lục
1. [Robot trong 30 giây](#1-robot-trong-30-giây)
2. [Động học](#2-động-học)
3. [Firmware và chuyển động](#3-firmware-và-chuyển-động)
4. [Nạp firmware và chạy thử](#4-nạp-firmware-và-chạy-thử)
5. [Cấu trúc thư mục](#5-cấu-trúc-thư-mục)
6. [Tài liệu chi tiết](#6-tài-liệu-chi-tiết)
7. [Giới hạn đã biết](#7-giới-hạn-đã-biết)

## 1. Robot trong 30 giây

| Khớp | Vai trò | Động cơ và truyền động | Bước/độ |
|---|---|---|---|
| J1 | Xoay đế | NEMA17 + hộp số 1:27 + đai ×3 | 360 |
| J2 | Vai | NEMA17 + 1:27 + đai ×4 (**khóa cứng ở 0°**) | 480 |
| J3 | Khuỷu | NEMA17 + 1:27 + đai ×3 | 360 |
| J4 | Xoay cẳng tay | 17HS13 + hộp số 5.18 | 46 |
| J5 | Gập cổ tay | 17PM + đai 2.5 | 22 |
| J6 | Xoay giác hút | 17HS3401 trực tiếp | 8.9 |

Đầu công tác là **giác hút chân không**: bơm và van điều khiển qua module L298N.

## 2. Động học

> **Người mới đọc trước:**
> - *Động học thuận (FK)*: biết 6 góc khớp, tính vị trí đầu hút.
> - *Động học nghịch (IK)*: biết điểm cần tới, tìm 6 góc khớp.

```mermaid
flowchart LR
    STEP[File CAD STEP] -->|src/cad/tinh_dong_hoc_tu_step.py| G[dong_hoc_step.py<br/>điểm + trục 6 khớp]
    G --> FK[FK: Product of Exponentials]
    G --> J[Jacobian 6×6]
    J --> IK[IK: Damped Least Squares<br/>ưu tiên 2 cấp khi khóa J2]
    FK --> TW[Digital twin 3D]
    IK --> CMD[6 góc khớp → firmware]
```

**Lấy hình học từ CAD.** Script đọc file lắp ráp STEP và tìm trục quay của từng khớp (ổ bi, puly, trục động cơ). Mỗi khớp được mô tả bằng một điểm và một hướng trục. Không phải đo tay.

| Tay máy nhìn ngang (điểm khớp lấy từ CAD) | Vùng đầu hút với tới khi khóa J2 |
|:---:|:---:|
| <img src="docs/huong_dan_dong_hoc/hinh_tu_the.png" width="400" alt="Điểm khớp ở tư thế 0 và HOME"> | <img src="docs/huong_dan_dong_hoc/hinh_vung_voi.png" width="430" alt="Các điểm với tới và độ nghiêng đầu hút"> |
| Xám: mọi góc bằng 0. Xanh: tư thế HOME `[0, 0, −10, 0, −10, 0]`, đầu hút (TCP) ở (267, 0, 118) mm. | Mỗi chấm là một điểm IK giải được; màu là độ nghiêng của giác hút so với phương thẳng đứng. Ngôi sao: điểm gắp và 3 thùng. |

**Động học thuận (PoE).**

$$T(q) = e^{[S_1]q_1}\,e^{[S_2]q_2}\cdots e^{[S_6]q_6}\,M$$

Mỗi thừa số là phép quay quanh trục khớp (công thức Rodrigues). M là tư thế đầu hút khi mọi góc bằng 0. Cùng các ma trận này dùng để vẽ digital twin, nên **mô hình 3D và tính toán luôn trùng nhau**.

**Động học nghịch (DLS).** Lặp `Δq = Jᵀ(JJᵀ + λ²I)⁻¹·e` với λ = 0.02 cho tới khi sai số nhỏ hơn 0.5 mm.
- Vì **J2 bị khóa** (đai J2 từng đứt), chỉ còn J1, J3, J4, J5 để định vị đầu hút.
- Thuật toán ưu tiên **vị trí đúng tuyệt đối**. Đầu hút gần thẳng đứng nhất có thể, nhưng được nghiêng tối đa 15° (chiếu vào không gian null của Jacobian vị trí).

| Điểm của trạm | Đích (mm) | Nghiệm J1, J3, J5 (°) | Nghiêng | Sai số FK(IK) |
|---|---|---|---|---|
| Gắp kiện | (250, 0, 87) | 0, −2.4, −4.6 | 5.2° | 0.000 mm |
| Thùng Đồng bằng | (100, 255, 140) | 68.6, −15.1, −14.5 | 2.3° | 0.000 mm |
| Thùng Lỗi | (220, 170, 150) | 37.7, −17.5, −15.9 | 1.5° | 0.000 mm |

**Vì sao không dùng DH + Pieper?** Nhóm có lập (xem `donghoc.py`). Nhưng robot in 3D có trục lệch nhau 7–12 mm, tư thế 0 của bảng DH lý tưởng đặt đầu hút dưới mặt đế, và J2 bị khóa nên Pieper không còn công thức đóng. Chi tiết trong [tài liệu động học](docs/Huong_dan_dong_hoc_robot_6_truc.pdf).

## 3. Firmware và chuyển động

<p align="center"><img src="docs/huong_dan_firmware/hinh_profile_hinh_thang.png" width="760" alt="Profile vận tốc hình thang của firmware"></p>

Đường đi của một lệnh, từ máy tính tới trục động cơ:

```mermaid
flowchart LR
    PC[PC gửi 6 góc<br/>gói 30 byte + CRC16] --> L[loop: kiểm CRC]
    L --> M["MotorTask 5 ms<br/>moveSynchronized()"]
    M --> P[ProfileTask 1 kHz<br/>vận tốc hình thang]
    P --> I[Ngắt timer 40 kHz<br/>phát xung STEP]
    I --> D[TMC2209 → động cơ]
```

| Tầng | Việc làm |
|---|---|
| `moveSynchronized()` | Khóa J2, kẹp J3 trong [−220°, 20°], đổi góc sang **bước tuyệt đối**, chọn tốc độ để 6 khớp về đích cùng lúc |
| `ProfileTask` | `v = min(v_max, √(2·a·d))`: tăng tốc đều, chạy đều, phanh đúng tại đích, nên không mất bước |
| `onStepTimer` | Bộ tích lũy pha (DDA) phát xung cho cả 6 khớp trong cùng một ngắt |
| TMC2209 (UART) | Dòng từng khớp, dòng giữ, vi bước, giám sát quá nhiệt và hở cuộn |

**Một timer tạo ra 6 tốc độ khác nhau (DDA).** Cứ 25 µs, ngắt cộng tốc độ của từng khớp vào một bộ đếm; bộ đếm tràn thì khớp đó nhận một xung STEP. Khớp chạy 5000 xung/s vì vậy phát xung sau mỗi 8 tick (200 µs), khớp chậm hơn thì thưa hơn. Tất cả dùng chung một timer 40 kHz.

<p align="center"><img src="docs/huong_dan_firmware/hinh_dda_xung.png" width="760" alt="Chân STEP khi chạy 5000 xung/s"></p>

<p align="center"><img src="docs/huong_dan_firmware/hinh_dong_bo_khop.png" width="700" alt="Các khớp chạy đồng bộ"></p>

## 4. Nạp firmware và chạy thử

1. Arduino IDE, chọn board **ESP32S3 Dev Module**, cài thư viện **TMCStepper**.
2. Mở `robotarmver2/robotarmver2.ino`, rồi Upload. Bản đã biên dịch sẵn nằm trong `robotarmver2/firmware_xuat/`.
3. Mở Serial Monitor (115200). Kiểm tra 6 driver báo `OK` và vi bước đúng `8/8/8/16/16/16`.
4. Đặt robot về **tư thế gốc**, mở GUI (`python main.py`), kết nối USB, bấm **Lưu Gốc**.
5. Thử từng khớp ±5°. Sai chiều thì gõ `$D <khớp> -1`, rồi `$S` để lưu.

> ⚠️ **An toàn:** luôn để tay gần công tắc nguồn 24 V. Không sửa `J2_HARD_LOCK`, `J2_CURRENT_MAX_MA`, `J3_MIN/MAX_DEG` nếu chưa đọc [tài liệu firmware](docs/Huong_dan_firmware_robot_6_truc.pdf).

Lệnh hiệu chỉnh qua Serial: `$P` (xem), `$K j tỉ_số`, `$D j ±1`, `$I j mA`, `$S` (lưu), `$R` (về mặc định), `?` (trạng thái driver).

## 5. Cấu trúc thư mục

| Đường dẫn | Nội dung | Mảng |
|---|---|---|
| `kinematics_poe.py` | FK PoE, Jacobian, IK DLS, IK khi khóa khớp | Động học |
| `dong_hoc_step.py` | Điểm + trục khớp (tự sinh từ CAD) | Động học |
| `donghoc.py` | Bảng DH, IK Pieper (tham khảo), giới hạn khớp, HOME | Động học |
| `robotarmver2/` | Firmware ESP32-S3 và các bản `.bin` đã biên dịch | Firmware |
| `tests/` | Sketch thử từng động cơ, `hieu_chinh_khop.py` | Firmware |
| `docs/` | Tài liệu động học và firmware (PDF + nguồn HTML) | Tài liệu |
| `assets/`, `src/cad/`, `Roboter.STEP` | Toàn bộ CAD in 3D | Cơ khí |
| `main.py`, `uis/`, `robot_simulation.py`, `communication.py` | GUI điều khiển, digital twin, giao tiếp USB | Giao diện |

## 6. Tài liệu chi tiết
- 📘 [Hướng dẫn động học cho người mới (PDF, 13 trang)](docs/Huong_dan_dong_hoc_robot_6_truc.pdf)
- 📗 [Hướng dẫn firmware, trọng tâm chuyển động (PDF, 14 trang)](docs/Huong_dan_firmware_robot_6_truc.pdf)
- 📝 [Nhật ký thay đổi](logs/CHANGELOG.md)

## 7. Giới hạn đã biết
- **Vòng hở:** không có encoder. Mất bước thì phần mềm không biết. Hướng phát triển: encoder AS5600/MT6701 hoặc động cơ servo bước.
- **J2 khóa:** vùng làm việc thu lại thành một dải. Đầu hút nghiêng tới 15° ở rìa.
- Tỉ số đai J1–J3 ước lượng từ CAD. Nên đếm răng hoặc chạy `tests/hieu_chinh_khop.py` để hiệu chỉnh.

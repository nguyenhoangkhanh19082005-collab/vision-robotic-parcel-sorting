<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

<h1 align="center">Trạm phân loại kiện hàng tự động<br><sub>Vision 2K · Băng tải ESP32 · Cánh tay robot 6 trục in 3D · Web theo dõi đơn</sub></h1>

<p align="center">
  <img src="docs/media/tram_digital_twin_chu_trinh.gif" width="900" alt="Digital twin toàn trạm chạy một chu trình phân loại">
</p>
<p align="center"><i>Phần mềm trạm chạy một chu trình: camera kiểm tra → băng tải đưa kiện tới điểm gắp → robot gắp thả vào thùng đúng vùng giao hàng → kết quả lưu lên web.</i></p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white">
  <img src="https://img.shields.io/badge/GUI-PyQt6%20%2B%20PyVista-41CD52?logo=qt&logoColor=white">
  <img src="https://img.shields.io/badge/Vision-OpenCV%20%2B%20ZXing-5C3EE8?logo=opencv&logoColor=white">
  <img src="https://img.shields.io/badge/Firmware-ESP32%20%2F%20ESP32--S3-E7352C?logo=espressif&logoColor=white">
  <img src="https://img.shields.io/badge/Web-Supabase-3FCF8E?logo=supabase&logoColor=white">
  <img src="https://img.shields.io/badge/CAD-STEP%20%2B%20in%203D-F97316">
  <img src="https://img.shields.io/badge/tests-200%2B%20passed-4FB985">
</p>

<p align="center">
  <a href="#-demo">Demo</a> ·
  <a href="#-hệ-thống-hoạt-động-thế-nào">Cách hoạt động</a> ·
  <a href="#-thành-viên-và-phân-công">Thành viên</a> ·
  <a href="#-cài-đặt-và-chạy">Cài đặt</a> ·
  <a href="#-tài-liệu">Tài liệu</a>
</p>

---

> 🚧 **Sắp hoàn thiện (12/2026):** Vision, phần mềm trạm, động học – firmware robot, điện – điện tử và database đã có đủ trong repo. Phần cơ khí – CAD (mô hình 3D, file in) đang được upload; ảnh động CAD và [README CAD](robotarm-6-axis/assets/README.vi.md) sẽ hiện khi upload xong.

## 📌 Giới thiệu

Ở các trung tâm chia chọn của sàn thương mại điện tử, mỗi ngày có hàng nghìn kiện cần đưa đúng tuyến giao. Nhóm xây dựng **một trạm phân loại thu nhỏ hoàn chỉnh**, từ cơ khí tới phần mềm:

1. **Nhìn:** webcam 2K đọc mã QR trên tem vận đơn, kiểm tra logo, tem rách và thùng móp méo.
2. **Vận chuyển:** băng tải do ESP32 điều khiển đưa kiện đạt tới đúng điểm gắp.
3. **Gắp thả:** cánh tay robot 6 trục **tự thiết kế và in 3D** gắp kiện, thả vào 1 trong 3 thùng: Đồng bằng, Trung du – miền núi, Lỗi.
4. **Ghi nhận:** kết quả từng kiện lưu lên database. Website hiển thị đơn đã được phân loại.

### Người mới? Đọc bảng này trước
| Thuật ngữ | Nghĩa trong dự án |
|---|---|
| **Digital twin** | Mô hình 3D trên máy tính chuyển động giống hệt robot và băng tải thật |
| **Động học thuận / nghịch** | Tính vị trí đầu hút từ góc khớp / tìm góc khớp để đầu hút tới một điểm |
| **Firmware** | Chương trình nạp vào vi điều khiển ESP32 để điều khiển động cơ |
| **UDP / USB Serial** | Hai kiểu "dây nói chuyện" giữa máy tính và mạch (qua mạng LAN / qua cáp USB) |
| **Supabase** | Dịch vụ database trên mạng (PostgreSQL) dùng chung giữa trạm và website |

## 🎬 Demo

<!-- DEMO VIDEO: kéo thả file .mp4 (< 10 MB) quay robot thật vào ô soạn thảo README trên github.com,
     GitHub sẽ tạo link dạng https://github.com/user-attachments/assets/... — dán link đó vào dòng ngay dưới đây. -->
> 📹 **Lần chạy thật trên băng tải** (cảnh camera + mô hình 3D phát lại): [xem video](Webcamandconveyor/too/MachineVision/docs/media/demo.mp4) · 🤖 **Video robot:** _(sẽ bổ sung)_

<p align="center"><img src="Webcamandconveyor/too/MachineVision/docs/media/demo_cycle.gif" width="820"></p>

| Vision kiểm tra kiện trên băng thật | Các bước kiểm tra một tem |
|---|---|
| <img src="docs/media/arrival_detection.gif" width="430"> | <img src="docs/media/inspection_steps.gif" width="430"> |
| **Robot gắp thả (động học nghịch)** | **Thiết kế CAD toàn trạm** |
| <img src="robotarm-6-axis/docs/media/robot_chu_trinh_gap_tha.gif" width="430"> | <img src="robotarm-6-axis/assets/media/cad_tram_xoay_360.gif" width="430"> |

<details>
<summary><b>Xem giao diện phần mềm (5 tab)</b></summary>

| Vận hành | Mô hình 3D |
|---|---|
| <img src="docs/media/gui_1_van_hanh.png"> | <img src="docs/media/gui_2_mo_hinh_3d.png"> |
| **Băng tải và camera** | **Robot** |
| <img src="docs/media/gui_3_bang_tai_camera.png"> | <img src="docs/media/gui_4_robot.png"> |
| **Phân loại và tư thế** | **Kiện lỗi vào thùng Lỗi** |
| <img src="docs/media/gui_5_phan_loai_tu_the.png"> | <img src="docs/media/tram_van_hanh_kien_loi.gif"> |

</details>

## ⚙️ Hệ thống hoạt động thế nào

```mermaid
flowchart LR
    A[Kiện đặt lên băng] --> B[Webcam 2K<br/>phát hiện kiện]
    B -->|dừng băng qua UDP| C[Kiểm tra: QR, logo,<br/>tem rách, móp méo]
    C -->|tra mã vận đơn| W[(Supabase)]
    C -->|Đạt| D[Băng tải tới cảm biến<br/>dừng ở điểm gắp]
    C -->|Lỗi| E[Thùng Lỗi]
    D --> F[Robot 6 trục gắp<br/>thả vào thùng theo vùng]
    F -->|ghi sorting_logs| W
    W -->|trigger| G[Website: đơn SORTED]
```

| Lớp | Công nghệ chính | Thư mục |
|---|---|---|
| Cơ khí | Robot in 3D, hộp số 1:27, đai GT2, gá camera | `robotarm-6-axis/assets/` |
| Điện tử | ESP32-S3 + 6× TMC2209, ESP32 + W5500 + BTS7960, cảm biến quang | `dien-dien-tu/` |
| Firmware | FreeRTOS, profile vận tốc hình thang, giao thức nhị phân CRC16 | `robotarm-6-axis/robotarmver2/`, `…/MachineVision/firmware/` |
| Động học | PoE từ CAD, IK Damped Least Squares, khóa khớp J2 | `robotarm-6-axis/kinematics_poe.py` |
| Vision | OpenCV, ZXing (QR), SIFT + RANSAC (logo), phát hiện hư hỏng | `Webcamandconveyor/too/MachineVision/` |
| Giao diện + điều phối | PyQt6, PyVista digital twin, bộ tuần tự gắp thả | `SortingStation/`, `robotarm-6-axis/main.py` |
| Web | Supabase, trigger SQL, website quản lý đơn | `web-server/` |

## 📊 Kết quả

| Hạng mục | Kết quả |
|---|---|
| Đọc QR trên kiện tốt (băng tải thật) | 100 % |
| Kiện lỗi (tem rách, QR mờ, QR in nhòe) | Tất cả bị loại đúng, rơi vào thùng Lỗi |
| Hai kiện sát nhau | Băng chạy lùi đưa kiện về kiểm tra lại: 3/3 đạt |
| Động học nghịch | 200/200 điểm thử hội tụ, sai số 0.000 mm trên mô hình |
| Ghi lên web | Trigger chuyển đơn sang `SORTED`, kiểm trên database thật |
| Kiểm thử tự động | Hơn 200 test (Vision, giao tiếp, mô hình robot, bộ tuần tự) |

## 👥 Thành viên và phân công

| | Thành viên | Phụ trách | Phần đóng góp chính |
|---|---|---|---|
| 🛠️ | **<Tên thành viên 1>** ([@github-1](https://github.com/)) | Cơ khí – CAD | Thiết kế, sửa và in 3D cánh tay, gá giác hút, lắp ráp toàn trạm → [README CAD](robotarm-6-axis/assets/README.vi.md) |
| 👁️ | **Nguyễn Hoàng Khánh** ([@nguyenhoangkhanh19082005-collab](https://github.com/nguyenhoangkhanh19082005-collab)) | Vision, giao diện, điều khiển băng tải | Pipeline Vision, GUI trạm hợp nhất + GUI robot, digital twin, firmware ESP32 băng tải và giao thức UDP, bộ tuần tự gắp thả → [README Vision](Webcamandconveyor/too/MachineVision/README.vi.md) · [README trạm](SortingStation/README.vi.md) |
| 🧮 | | Động học + firmware robot | Mô hình PoE lấy từ CAD, IK khi khóa khớp, firmware ESP32-S3 chuyển động, nạp và hiệu chỉnh robot → [README robot](robotarm-6-axis/README.vi.md) |
| ⚡ | | Điện – điện tử + web server | Sơ đồ đấu dây robot và băng tải, danh sách linh kiện, database Supabase, trigger và view → [README điện](dien-dien-tu/README.vi.md) · [README web](web-server/README.vi.md) |

Chủ repo đảm nhận thêm phần động học, firmware, điện – điện tử và server. Hướng dẫn upload phần CAD: [docs/MEMBER_UPLOAD_GUIDE.md](docs/MEMBER_UPLOAD_GUIDE.md).

## 📁 Cấu trúc repository

```text
.
├── robotarm-6-axis/                 Cánh tay robot
│   ├── assets/  src/cad/  research/   ← TV1: CAD, script sinh chi tiết, phân tích
│   ├── kinematics_poe.py  donghoc.py  ← TV2: động học
│   ├── robotarmver2/                  ← TV2: firmware ESP32-S3
│   ├── docs/                          ← TV2: tài liệu động học, firmware (PDF)
│   └── main.py  uis/  robot_simulation.py  ← TV4: GUI điều khiển robot + digital twin
├── Webcamandconveyor/too/MachineVision/
│   ├── src/machine_vision/            ← TV4: Vision + GUI
│   ├── firmware/                      ← TV4: firmware ESP32 điều khiển băng tải
│   └── hardware/                      ← TV3: sơ đồ mạch băng tải
├── SortingStation/                    ← TV4: phần mềm trạm hợp nhất
├── dien-dien-tu/                      ← TV3: sơ đồ mạch, linh kiện
├── web-server/                        ← TV3: website + database
└── docs/media/                        ← ảnh động, ảnh giao diện cho README
```

> Giữ nguyên cấu trúc này: `SortingStation` tìm 2 phần còn lại theo đường dẫn tương đối trong `SortingStation/config/station.yaml`.

## 🚀 Cài đặt và chạy

**Yêu cầu:** Windows 10/11, Python 3.12, Git. Phần cứng không bắt buộc: thiếu camera, robot hay băng tải thì phần mềm tự chạy chế độ mô phỏng.

```powershell
git clone https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git
cd vision-robotic-parcel-sorting
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r robotarm-6-axis\requirements.txt
.\.venv\Scripts\python.exe -m pip install -e "Webcamandconveyor\too\MachineVision[dev,database]"
```

| Việc | Lệnh (từ thư mục gốc repo) |
|---|---|
| Trạm hợp nhất (khuyên dùng) | `SortingStation\run_station.bat` |
| GUI robot riêng | `cd robotarm-6-axis` rồi `..\.venv\Scripts\python.exe main.py` |
| GUI Vision riêng | `Webcamandconveyor\too\MachineVision\run_vision_gui.bat` |
| Chạy test | `cd SortingStation` rồi `..\.venv\Scripts\python.exe -m pytest -q` |
| Quay lại ảnh động README | `..\.venv\Scripts\python.exe SortingStation\scripts\quay_gif_demo.py` |

Muốn ghi kết quả lên web: tạo `Webcamandconveyor\too\MachineVision\.env` từ `.env.example` (URL và key Supabase). Thiếu file này, phần mềm chạy ở chế độ thử cục bộ.

## 📚 Tài liệu

| Tài liệu | Dành cho |
|---|---|
| [Quy trình xây dựng Vision](Webcamandconveyor/too/MachineVision/docs/vi/QUY_TRINH_XAY_DUNG.md) | Từng bước thuật toán Vision, kèm hình từ băng tải thật |
| [Hướng dẫn cho người mới](HUONG_DAN_NGUOI_MOI.md) | Cài đặt, bản đồ code, cách sửa code |
| [Hướng dẫn vận hành trạm](SortingStation/docs/HUONG_DAN_VAN_HANH.md) | Chạy trạm thật từng bước |
| [Động học robot (PDF)](robotarm-6-axis/docs/Huong_dan_dong_hoc_robot_6_truc.pdf) | FK, IK, Jacobian, DH và PoE |
| [Firmware robot (PDF)](robotarm-6-axis/docs/Huong_dan_firmware_robot_6_truc.pdf) | Chuyển động, driver, giao tiếp |
| [Thiết kế CAD](robotarm-6-axis/assets/README.vi.md) | Quá trình thiết kế, file in 3D |
| [Điện – điện tử](dien-dien-tu/README.vi.md) · [Web](web-server/README.vi.md) | Sơ đồ chân, linh kiện, database |

## ⚠️ Giới hạn hiện tại
- Robot chạy **vòng hở** (không encoder): mất bước thì phải Lưu Gốc lại.
- Khớp vai J2 bị **khóa cứng** sau khi đai J2 đứt. Robot dùng 5 khớp, đầu hút nghiêng tối đa 15°.
- Ảnh tem thật có họ tên và số điện thoại nên **không đưa lên repo**. Các test phát lại sẽ tự bỏ qua khi thiếu dữ liệu.

## 🙏 Ghi công
Thiết kế cánh tay gốc `Roboter.STEP` và các thư viện mã nguồn mở được ghi trong [README CAD](robotarm-6-axis/assets/README.vi.md#7-nguồn-tham-khảo-và-ghi-công). Đồ án môn Nhập môn Cơ điện tử, 2026.

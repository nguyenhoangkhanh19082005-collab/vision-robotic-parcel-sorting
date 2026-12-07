<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

# Cơ khí và CAD: cánh tay robot in 3D và toàn trạm

<p align="center">
  <img src="media/cad_tram_xoay_360.gif" width="720" alt="Mô hình CAD toàn trạm quay 360 độ">
</p>
<p align="center"><i>Mô hình toàn trạm dựng từ CAD: robot 6 trục ở tư thế trưng bày (quay 50° về phía thùng, tay nâng cao), băng tải, gá camera, đèn ring, cảm biến, cụm bơm hút và 3 thùng phân loại.</i></p>

![STEP](https://img.shields.io/badge/CAD-STEP%20%7C%20STL-0A66C2)
![OpenCascade](https://img.shields.io/badge/Kernel-OpenCascade%20(OCP)-6B7280)
![3D print](https://img.shields.io/badge/In%203D-PLA%20%2F%20PETG-F97316)
![Parts](https://img.shields.io/badge/Lắp%20ráp%20trạm-267%20khối-10B981)

> **Phụ trách:** Thành viên 1 (cơ khí và CAD). Xem [README gốc](../../README.vi.md) để biết vai trò của cả nhóm.

Thư mục này chứa **toàn bộ thiết kế cơ khí**: chi tiết in 3D của cánh tay, các bản sửa để lắp động cơ hộp số, gá giác hút, mô hình toàn trạm và các file gửi đi in.

## Mục lục
1. [Người mới nên biết](#1-người-mới-nên-biết)
2. [Quá trình thiết kế](#2-quá-trình-thiết-kế)
3. [Hình ảnh](#3-hình-ảnh)
4. [Bản đồ thư mục](#4-bản-đồ-thư-mục)
5. [Mở file và in 3D](#5-mở-file-và-in-3d)
6. [Sinh lại file bằng script](#6-sinh-lại-file-bằng-script)
7. [Nguồn tham khảo và ghi công](#7-nguồn-tham-khảo-và-ghi-công)

## 1. Người mới nên biết
| Định dạng | Dùng để | Mở bằng |
|---|---|---|
| `.step` | Mô hình khối chính xác, sửa được | Fusion 360, SolidWorks, FreeCAD |
| `.stl` | Lưới tam giác, đưa vào phần mềm cắt lớp để in | Cura, PrusaSlicer, Bambu Studio |
| `.step.zip` | File STEP lớn (> 100 MB) đã nén để vừa giới hạn GitHub | Giải nén rồi mở như `.step` |
| `*_description/` (URDF) | Mô tả robot cho ROS / mô phỏng | RViz, PyBullet |

## 2. Quá trình thiết kế

```mermaid
flowchart LR
    A[Thiết kế gốc<br/>Roboter.STEP] --> B[Đổi J1–J3 sang<br/>động cơ hộp số 1:27]
    B --> C[Mặt bích + puly<br/>đai J2, J3]
    C --> D[Căng đai, ray trượt,<br/>guốc trượt]
    D --> E[Rút ngắn cẳng tay,<br/>đổi động cơ J4]
    E --> F[Gá giác hút dài]
    F --> G[Lắp ráp v3]
    G --> H[Lắp ráp toàn trạm]
```

| Bước | Thư mục | Vấn đề và cách giải quyết |
|---|---|---|
| Động cơ hộp số | `CAD_dong_co_1_27/` | NEMA17 không đủ mô-men cho vai và khuỷu. Thêm hộp số hành tinh 1:27, sửa bệ động cơ, thêm đế nâng J1 43 mm |
| Mặt bích | `CAD_mat_bich/`, `CAD_v2_dai_that_mat_bich/` | Puly trượt trên trục. Thêm mặt bích bắt vít vào khâu |
| Căng đai | `CAD_cang_dai_J2_J3*/`, `Ranh_truot_cang_dai/`, `Guoc_truot_dai/`, `CAD_vo_J2_cang_dai_giua_nhanh/` | Đai chùng gây mất bước. Thêm cơ cấu căng đai chỉnh được |
| Rút ngắn | `CAD_rut_ngan/`, `CAD_dong_co_J4_17PM/` | Giảm mô-men trọng lực lên vai bằng cách rút ngắn cẳng tay và bầu cổ tay |
| Giác hút | `CAD_giac_hut/`, `CAD_giac_hut_dai/` | Gá giác hút dài cho kiện cao, kiểm tra không va chạm |
| Bù trọng lực | `Mo_phong_bu_trong_luc_J2/` | Mô phỏng lò xo bù trọng lực cho vai |
| Thùng phân loại | `goc_quay_sot/` | 4 góc chữ L dán xuống tấm bìa để quây thành thùng |
| Toàn trạm | `CAD_tram_tong/` | Robot + băng tải + gá camera + cảm biến + bơm, có kiểm tra va chạm |

## 3. Hình ảnh

| Lắp ráp robot v3 | Toàn trạm |
|---|---|
| <img src="CAD_lap_rap_v3/anh_lap_rap_v3.png" width="380"> | <img src="CAD_tram_tong/tram_phan_loai_tong.png" width="380"> |
| **Gá giác hút dài** | **Mô phỏng bù trọng lực J2** |
| <img src="CAD_giac_hut_dai/so_sanh_ga_cu_va_ga_dai.png" width="380"> | <img src="Mo_phong_bu_trong_luc_J2/mo_phong_bu_trong_luc_J2.gif" width="380"> |

<!-- MEDIA: Thành viên 1 chèn thêm ảnh chụp robot thật sau khi in và lắp (ví dụ media/robot_that.jpg) -->

## 4. Bản đồ thư mục

| Đường dẫn | Nội dung |
|---|---|
| `../Roboter.STEP` | Lắp ráp gốc của cánh tay |
| `CAD_lap_rap_v3/` | **Lắp ráp robot cuối cùng** (`.step.zip`) |
| `CAD_tram_tong/` | **Lắp ráp toàn trạm** (`.step.zip`, 267 khối) |
| `Gui_xuong_in/` | Gói file STL đã xoay đúng hướng in, chia theo đợt A–F |
| `CAD/`, `ROBOTARM2_description/` | Mesh từng khâu dùng cho digital twin |
| `URDF/`, `Vinhne_description/` | Mô tả URDF cũ (tham khảo) |
| `../src/cad/` | Script Python (OpenCascade) sinh và sửa các chi tiết trên |
| `../research/` | Script phân tích CAD: liệt kê chi tiết, quét góc khớp, kiểm tra mô-men |
| `../reports/` | Ảnh và kết quả kiểm tra va chạm, mô-men |

## 5. Mở file và in 3D
1. Tải file `.step` hoặc `.stl` cần dùng (nút **Download raw file** trên GitHub).
2. Lắp ráp lớn thì tải file `.step.zip`, giải nén rồi mở bằng Fusion 360 hoặc FreeCAD.
3. Muốn in, lấy STL trong `Gui_xuong_in/` (đã xoay đúng hướng in). Gợi ý: PLA hoặc PETG, 0.2 mm, 30–40 % infill, 4 vách cho chi tiết chịu lực (bệ động cơ, mặt bích).

## 6. Sinh lại file bằng script
Mọi chi tiết sửa đổi đều sinh bằng code, nên lặp lại được:

```powershell
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_ga_giac_hut_J6_dai.py
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_goc_quay_sot.py 50 50
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_gif_robot_va_tram.py    # ảnh động README
```

Lắp ráp toàn trạm: chạy lần lượt `tram_step_1_doc_robot.py` → `tram_step_2_gan_khau.py` → `tram_step_3_xuat_tram.py` → `tram_step_4_render.py`.

## 7. Nguồn tham khảo và ghi công
- `Roboter.STEP`: thiết kế cánh tay gốc mã nguồn mở. <!-- Thành viên 1 điền link và tên tác giả gốc -->
- Gói URDF xuất bằng công cụ fusion2urdf, © 2018 Toshinori Kitamura, giấy phép MIT (xem `ROBOTARM2_description/LICENSE`).
- Mô hình webcam, đèn ring, cảm biến E18-D80NK, van AirTAC lấy từ thư viện CAD công khai. Nhóm chỉ đặt vào trạm, không sửa thiết kế.

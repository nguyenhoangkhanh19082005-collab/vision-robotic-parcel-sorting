<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

# Web server và cơ sở dữ liệu (Supabase)

![Supabase](https://img.shields.io/badge/Database-Supabase%20(PostgreSQL)-3FCF8E?logo=supabase&logoColor=white)
![SQL](https://img.shields.io/badge/Trigger-PL%2FpgSQL-336791?logo=postgresql&logoColor=white)

> **Phụ trách:** Thành viên 3 (điện – điện tử và web server). Xem [README gốc](../README.vi.md).

Web là nơi **đơn hàng được tạo, in tem có mã QR**, và là nơi người quản lý **theo dõi kiện đã được phân loại** vào thùng nào.

<!-- MEDIA: Thành viên 3 chèn ảnh động (GIF) thao tác trên web: tạo đơn → in tem A7 → trạm quét → đơn chuyển SORTED, ví dụ media/web_demo.gif -->

## 1. Web và trạm nối với nhau thế nào

```mermaid
sequenceDiagram
    participant W as Web (tạo đơn, in tem)
    participant DB as Supabase (PostgreSQL)
    participant T as Trạm phân loại (Python)
    W->>DB: INSERT orders (mã vận đơn, hub đích)
    Note over T: Webcam đọc QR trên tem
    T->>DB: SELECT orders theo mã vận đơn → biết thùng đích
    T->>DB: INSERT sorting_logs (PASS / REJECT, thùng, thời gian)
    DB->>DB: trigger trg_sorting_logs_apply → orders.status = SORTED
    W->>DB: đọc v_order_tracking → hiện trạng thái cho người dùng
```

Trạm **không gọi API của web**. Hai bên chỉ dùng chung database. Nhờ vậy web tạm ngừng thì trạm vẫn ghi được kết quả.

## 2. Thành phần trong database

| Đối tượng | Loại | Vai trò |
|---|---|---|
| `orders` | Bảng | Đơn hàng, hub đích (`destination_chute_id`), trạng thái |
| `sorting_logs` | Bảng | Mỗi lần trạm kiểm tra một kiện thêm một dòng |
| `sorting_logs_apply()` + `trg_sorting_logs_apply` | Hàm + trigger | Tự cập nhật đơn sang `SORTED` khi kiện đạt |
| `v_order_tracking` | View | Dòng thời gian của từng đơn |
| `v_chute_summary` | View | Thống kê số kiện theo thùng |
| `v_sorting_exceptions` | View | Kiện bị loại hoặc cần xem lại |

Script tạo các đối tượng trên: [`supabase_bo_sung_2026-11-10.sql`](../Webcamandconveyor/too/MachineVision/docs/supabase_bo_sung_2026-11-10.sql). Hướng dẫn đầy đủ: [`HUONG_DAN_UPLOAD_TRANG_THAI.md`](../Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md).

## 3. Mã nguồn website

<!-- Thành viên 3 chọn MỘT cách:
     (a) Chép mã nguồn web vào thư mục này (web-server/src/...). Nhớ KHÔNG đưa file .env, *.db.
     (b) Giữ repo web riêng và thêm liên kết:
         git submodule add <URL repo web> web-server/app
     Sau đó sửa mục này: công nghệ (FastAPI / Flask / ...), cách chạy, ảnh chụp các trang. -->

| Trang | Chức năng |
|---|---|
| _(điền)_ | Tạo đơn, in tem A7 có QR |
| _(điền)_ | Theo dõi trạng thái đơn |
| _(điền)_ | Thống kê theo thùng / kiện lỗi |

## 4. Bảo mật
- Không đưa `.env`, chuỗi kết nối database hay key `service_role` lên GitHub. Chỉ đưa `.env.example` với giá trị giả.
- Bật Row Level Security cho mọi bảng. Trạm dùng key `service_role`, đặt trong `.env` trên máy trạm.
- ID project Supabase trong tài liệu được thay bằng `<project-id>`.

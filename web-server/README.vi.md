<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

# Web server và cơ sở dữ liệu (Supabase)

<p align="center">
  <img src="https://img.shields.io/badge/Database-Supabase%20(PostgreSQL)-3FCF8E?logo=supabase&logoColor=white" alt="Supabase">
  <img src="https://img.shields.io/badge/Trigger-PL%2FpgSQL-336791?logo=postgresql&logoColor=white" alt="PL/pgSQL">
  <img src="https://img.shields.io/badge/Row%20Level%20Security-on-2E8B57" alt="RLS">
</p>

> **Thuộc** dự án [Trạm phân loại kiện hàng tự động](../README.vi.md). Trang này giải thích phần trực tuyến của dự án: đơn hàng từ đâu ra, và trạm báo lại kết quả xử lý từng kiện như thế nào.

## Mục lục
1. [Ý tưởng trong một hình](#1-ý-tưởng-trong-một-hình)
2. [Vòng đời một đơn hàng](#2-vòng-đời-một-đơn-hàng)
3. [Các bảng trong database](#3-các-bảng-trong-database)
4. [Từ hub giao hàng đến thùng của robot](#4-từ-hub-giao-hàng-đến-thùng-của-robot)
5. [View cho website](#5-view-cho-website)
6. [Tự dựng một bản riêng](#6-tự-dựng-một-bản-riêng)
7. [Bảo mật](#7-bảo-mật)

## 1. Ý tưởng trong một hình

Mọi kiện hàng đều bắt nguồn từ một cửa hàng online nhỏ: người bán đăng sản phẩm, người mua đặt hàng. Khi đơn sẵn sàng giao, cửa hàng in **tem vận đơn có mã QR**. Trạm phân loại đọc mã QR đó, tra đơn hàng, phân loại kiện rồi ghi kết quả ngược lại.

```mermaid
sequenceDiagram
    participant W as Website cửa hàng
    participant DB as Supabase (PostgreSQL)
    participant T as Trạm phân loại (Python)
    W->>DB: INSERT orders (mã vận đơn, hub đích, khổ tem)
    Note over W: In tem A7 có mã QR
    Note over T: Webcam đọc QR trên tem
    T->>DB: SELECT orders WHERE tracking_code = … → hub đích
    T->>DB: INSERT sorting_logs (PASS / REJECT, thùng, lý do)
    DB->>DB: trigger trg_sorting_logs_apply → orders.status = SORTED
    W->>DB: đọc v_order_tracking → hiện trạng thái cho người mua
```

> [!TIP]
> Trạm **không bao giờ gọi website**. Hai bên chỉ dùng chung database, nên khi website hay mạng internet gặp sự cố, trạm vẫn chạy và xếp hàng kết quả để gửi sau.

## 2. Vòng đời một đơn hàng

```mermaid
stateDiagram-v2
    direction LR
    [*] --> READY_TO_SHIP: người bán xác nhận,<br/>in tem
    READY_TO_SHIP --> ARRIVED_PHU_CHAN_HUB: nhập hub<br/>(website)
    ARRIVED_PHU_CHAN_HUB --> IN_SORTING: đưa lên băng tải<br/>(website)
    IN_SORTING --> SORTED: trạm ghi PASS<br/>(trigger tự đặt)
    IN_SORTING --> IN_SORTING: REJECT / MANUAL_REVIEW<br/>(giữ trạng thái, ghi lý do)
    SORTED --> [*]
```

Website đưa đơn qua các trạng thái đầu; trạm chỉ đặt trạng thái cuối cùng. Chỉ khi kiện **PASS** thì đơn mới sang `SORTED`. Kiện bị loại (tem rách, hộp móp, QR không đọc được) giữ nguyên trạng thái, lý do hiện trong `v_sorting_exceptions` để người kiểm tra lại.

## 3. Các bảng trong database

```mermaid
erDiagram
    users ||--o{ orders : "đặt"
    categories ||--o{ products : "gom nhóm"
    orders ||--|{ order_items : "gồm"
    orders ||--o{ sorting_logs : "được kiểm tra"

    users {
        int id PK
        varchar username
        varchar role "buyer / seller"
        varchar shop_name
    }
    products {
        int id PK
        int category_id FK
        varchar name
        float price
        int weight_g
        int stock
    }
    orders {
        int id PK
        varchar order_code
        varchar tracking_code "nội dung mã QR"
        varchar recipient_province
        varchar destination_hub
        int destination_chute_id "hub 0-5"
        varchar status
        varchar label_size "A6 / A7 / A8"
        timestamp sorted_at
    }
    order_items {
        int id PK
        int order_id FK
        varchar product_name
        int quantity
    }
    sorting_logs {
        int id PK
        int order_id FK
        varchar tracking_code
        int chute_id
        varchar decision "PASS / REJECT / MANUAL_REVIEW"
        text reason
        bool qr_ok
        bool logo_ok
        bool damage_detected
        text_array damage_types
        uuid inspection_uuid "duy nhất: không ghi trùng"
        varchar station_id
    }
```

| Bảng | Ai ghi | Vai trò |
|---|---|---|
| `users`, `categories`, `products` | Website | Tài khoản cửa hàng (người mua, người bán) và danh mục sản phẩm |
| `orders`, `order_items` | Website | Mỗi đơn một dòng, mỗi món hàng một dòng; `tracking_code` là nội dung mã QR |
| `sorting_logs` | **Trạm** | Mỗi kiện được kiểm tra một dòng, kèm kết quả vision (QR, logo, hư hỏng) |

Mỗi lần kiểm tra có một `inspection_uuid`. Nếu trạm mất mạng rồi gửi lại, khóa duy nhất này chặn việc một kiện bị ghi hai lần.

## 4. Từ hub giao hàng đến thùng của robot

Mỗi đơn được định tuyến tới một trong sáu hub giao hàng. Trạm chỉ có ba thùng, nên các hub được gom theo vùng trong [`SortingStation/config/station.yaml`](../SortingStation/config/station.yaml):

| `destination_chute_id` | Hub (in trên tem) | Thùng của robot |
|:---:|---|---|
| 1 | HN Central SOC – Hà Nội | 🟦 Đồng bằng |
| 3 | HP-QN Hub – Hải Phòng, Quảng Ninh | 🟦 Đồng bằng |
| 5 | ND-TH Hub – Nam Định, Thanh Hóa | 🟦 Đồng bằng |
| 2 | BN-BG Hub – Bắc Ninh, Bắc Giang, Lạng Sơn | 🟩 Trung du & miền núi |
| 4 | TN-PT Hub – Thái Nguyên, Phú Thọ | 🟩 Trung du & miền núi |
| 0 | Tỉnh không hợp lệ | 🟥 Lỗi |

Hub không có trong bảng này luôn vào thùng **Lỗi**: trạm không bao giờ đoán vùng giao hàng.

## 5. View cho website

Website không cần tự nối bảng; ba view chỉ đọc trả sẵn kết quả.

| View | Hiển thị | Trang thường dùng |
|---|---|---|
| `v_order_tracking` | Từng đơn kèm lần kiểm tra gần nhất: quyết định, lý do, thùng dự kiến và thùng thực tế | Tra cứu đơn cho người mua |
| `v_chute_summary` | Số đơn và số kiện đã phân loại theo từng hub | Bảng điều khiển của quản lý |
| `v_sorting_exceptions` | Kiện bị loại hoặc cần xem lại, kèm lý do | Danh sách ngoại lệ cho nhân viên |

Ví dụ: liệt kê 10 kiện bị loại gần nhất.

```sql
select created_at, tracking_code, reason, damage_types
from v_sorting_exceptions
order by created_at desc
limit 10;
```

## 6. Tự dựng một bản riêng

1. Tạo project miễn phí trên [supabase.com](https://supabase.com).
2. Tạo các bảng cửa hàng (`users`, `categories`, `products`, `orders`, `order_items`, `sorting_logs`) với các cột như sơ đồ trên.
3. Mở **SQL Editor**, chạy [`supabase_bo_sung_2026-11-10.sql`](../Webcamandconveyor/too/MachineVision/docs/supabase_bo_sung_2026-11-10.sql). Phần A thêm cột kiểm tra, index, trigger và view; phần B bật Row Level Security.
4. Trên máy trạm, chép `Webcamandconveyor/too/MachineVision/.env.example` thành `.env`, điền URL project và key.
5. Chạy trạm: mỗi kiện được kiểm tra sẽ hiện trong `sorting_logs`, đơn đạt chuyển sang `SORTED`.

Không có file `.env` thì trạm chạy **chế độ thử cục bộ** và bỏ qua bước gửi.

Hướng dẫn chi tiết từng bước: [`HUONG_DAN_UPLOAD_TRANG_THAI.md`](../Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md).

## 7. Bảo mật

- Không đưa `.env`, chuỗi kết nối database hay key `service_role` lên GitHub. Repo chỉ có `.env.example` với giá trị giả.
- Mọi bảng đều bật Row Level Security. Trạm ghi bằng key `service_role` đặt trong `.env` trên máy trạm; hàm trigger đã bị thu quyền `EXECUTE` khỏi các vai trò công khai.
- Dữ liệu đơn thật (tên, số điện thoại, địa chỉ) không bao giờ nằm trong repo này, và ID project Supabase trong tài liệu được thay bằng `<project-id>`.

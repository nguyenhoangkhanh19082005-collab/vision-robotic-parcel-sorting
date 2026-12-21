<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# Web Server & Database (Supabase)

<p align="center">
  <img src="https://img.shields.io/badge/Database-Supabase%20(PostgreSQL)-3FCF8E?logo=supabase&logoColor=white" alt="Supabase">
  <img src="https://img.shields.io/badge/Trigger-PL%2FpgSQL-336791?logo=postgresql&logoColor=white" alt="PL/pgSQL">
  <img src="https://img.shields.io/badge/Row%20Level%20Security-on-2E8B57" alt="RLS">
</p>

> **Part of** the [Automated Parcel Sorting Station](../README.md). This page explains the online side of the project: where orders come from, and how the station reports what it did with each parcel.

## Table of contents
1. [The idea in one picture](#1-the-idea-in-one-picture)
2. [Life of an order](#2-life-of-an-order)
3. [Database tables](#3-database-tables)
4. [From delivery hub to robot bin](#4-from-delivery-hub-to-robot-bin)
5. [Views for the website](#5-views-for-the-website)
6. [Set up your own copy](#6-set-up-your-own-copy)
7. [Security](#7-security)

## 1. The idea in one picture

A small online shop (sellers list products, buyers place orders) is the source of every parcel. When an order is ready to ship, the shop prints a **shipping label with a QR code**. The sorting station reads that QR code, looks the order up, sorts the parcel and writes the result back.

```mermaid
sequenceDiagram
    participant W as Shop website
    participant DB as Supabase (PostgreSQL)
    participant T as Sorting station (Python)
    W->>DB: INSERT orders (tracking code, destination hub, label size)
    Note over W: Print the A7 label with the QR code
    Note over T: Webcam reads the QR on the label
    T->>DB: SELECT orders WHERE tracking_code = … → destination hub
    T->>DB: INSERT sorting_logs (PASS / REJECT, bin, reasons)
    DB->>DB: trigger trg_sorting_logs_apply → orders.status = SORTED
    W->>DB: read v_order_tracking → show the status to the buyer
```

> [!TIP]
> The station **never calls the website**. Both only share the database, so the station keeps working (and queues its results offline) even when the website or the internet is down.

## 2. Life of an order

```mermaid
stateDiagram-v2
    direction LR
    [*] --> READY_TO_SHIP: seller confirms,<br/>label printed
    READY_TO_SHIP --> ARRIVED_PHU_CHAN_HUB: hub check-in<br/>(website)
    ARRIVED_PHU_CHAN_HUB --> IN_SORTING: sent to the belt<br/>(website)
    IN_SORTING --> SORTED: station logs PASS<br/>(set by the trigger)
    IN_SORTING --> IN_SORTING: REJECT / MANUAL_REVIEW<br/>(status kept, reason logged)
    SORTED --> [*]
```

The website moves an order through the first states; the station only ever sets the last one. Only a **PASS** moves an order to `SORTED`. A rejected parcel (torn label, damaged box, unreadable QR) keeps its status, and the reason is visible in `v_sorting_exceptions` so a person can check it.

## 3. Database tables

```mermaid
erDiagram
    users ||--o{ orders : places
    categories ||--o{ products : groups
    orders ||--|{ order_items : contains
    orders ||--o{ sorting_logs : "inspected as"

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
        varchar tracking_code "printed in the QR"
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
        uuid inspection_uuid "unique: no duplicate uploads"
        varchar station_id
    }
```

| Table | Written by | Purpose |
|---|---|---|
| `users`, `categories`, `products` | Website | Shop accounts (buyers and sellers) and the product catalogue |
| `orders`, `order_items` | Website | One row per order and per ordered item; `tracking_code` is what the QR encodes |
| `sorting_logs` | **Station** | One row per inspected parcel, with the vision results (QR, logo, damage) |

Every inspection carries an `inspection_uuid`. If the station loses its connection and retries an upload, the unique key stops the same parcel being logged twice.

## 4. From delivery hub to robot bin

Each order is routed to one of six delivery hubs. The station has three bins, so hubs are grouped by region in [`SortingStation/config/station.yaml`](../SortingStation/config/station.yaml):

| `destination_chute_id` | Hub (on the label) | Robot bin |
|:---:|---|---|
| 1 | HN Central SOC – Hanoi | 🟦 Red River Delta |
| 3 | HP-QN Hub – Hai Phong, Quang Ninh | 🟦 Red River Delta |
| 5 | ND-TH Hub – Nam Dinh, Thanh Hoa | 🟦 Red River Delta |
| 2 | BN-BG Hub – Bac Ninh, Bac Giang, Lang Son | 🟩 Midlands & Mountains |
| 4 | TN-PT Hub – Thai Nguyen, Phu Tho | 🟩 Midlands & Mountains |
| 0 | Invalid province | 🟥 Reject |

A hub that is missing from this table always goes to **Reject**: the station never guesses a delivery region.

## 5. Views for the website

The website does not need to join tables itself; three read-only views give it ready-made answers.

| View | Shows | Typical page |
|---|---|---|
| `v_order_tracking` | Each order with its latest inspection: decision, reason, planned vs. actual bin | Order tracking for buyers |
| `v_chute_summary` | Number of orders and sorted parcels per hub | Manager dashboard |
| `v_sorting_exceptions` | Parcels that were rejected or need review, with reasons | Exception list for staff |

Example: list the last ten rejected parcels.

```sql
select created_at, tracking_code, reason, damage_types
from v_sorting_exceptions
order by created_at desc
limit 10;
```

## 6. Set up your own copy

1. Create a free project on [supabase.com](https://supabase.com).
2. Create the shop tables (`users`, `categories`, `products`, `orders`, `order_items`, `sorting_logs`) with the columns shown above.
3. Open **SQL Editor** and run [`supabase_bo_sung_2026-11-10.sql`](../Webcamandconveyor/too/MachineVision/docs/supabase_bo_sung_2026-11-10.sql). Part A adds the inspection columns, indexes, trigger and views; part B turns on Row Level Security.
4. On the station PC, copy `Webcamandconveyor/too/MachineVision/.env.example` to `.env` and fill in the project URL and key.
5. Start the station: each inspected parcel now appears in `sorting_logs`, and passed orders switch to `SORTED`.

Without a `.env` file the station runs in **local test mode** and simply skips the upload.

Step-by-step guide: [`HUONG_DAN_UPLOAD_TRANG_THAI.md`](../Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md) *(Vietnamese)*.

## 7. Security

- Never commit `.env`, database connection strings or the `service_role` key. Only `.env.example` with dummy values is in the repository.
- Row Level Security is on for every table. The station writes with the `service_role` key kept in its local `.env`; the trigger function has its `EXECUTE` permission revoked from public roles.
- Real order data (names, phone numbers, addresses) is never stored in this repository, and the Supabase project ID in the docs is replaced by `<project-id>`.

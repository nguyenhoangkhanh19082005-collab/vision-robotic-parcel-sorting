<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# Web Server & Database (Supabase)

<p align="center">
  <img src="https://img.shields.io/badge/Database-Supabase%20(PostgreSQL)-3FCF8E?logo=supabase&logoColor=white" alt="Supabase">
  <img src="https://img.shields.io/badge/Trigger-PL%2FpgSQL-336791?logo=postgresql&logoColor=white" alt="PL/pgSQL">
</p>

> **Owner:** Member 3 (electronics & server). See the [main README](../README.md).

The web app is where **orders are created and QR shipping labels are printed**, and where managers **track which bin each parcel was sorted into**.

<!-- MEDIA: Member 3 – add a GIF of the web app: create order → print A7 label → station scans → order becomes SORTED, e.g. media/web_demo.gif -->

## 1. How the web app and the station connect

```mermaid
sequenceDiagram
    participant W as Web app (orders, labels)
    participant DB as Supabase (PostgreSQL)
    participant T as Sorting station (Python)
    W->>DB: INSERT orders (waybill, destination hub)
    Note over T: Webcam reads the QR on the label
    T->>DB: SELECT orders by waybill → destination bin
    T->>DB: INSERT sorting_logs (PASS / REJECT, bin, time)
    DB->>DB: trigger trg_sorting_logs_apply → orders.status = SORTED
    W->>DB: read v_order_tracking → show status to users
```

The station **does not call the web API**; both sides only share the database, so the station keeps logging even if the website is down.

## 2. Database objects

| Object | Type | Purpose |
|---|---|---|
| `orders` | Table | Orders, destination hub (`destination_chute_id`), status |
| `sorting_logs` | Table | One row per parcel inspected by the station |
| `sorting_logs_apply()` + `trg_sorting_logs_apply` | Function + trigger | Sets the order to `SORTED` when the parcel passes |
| `v_order_tracking` | View | Timeline of every order |
| `v_chute_summary` | View | Parcel counts per bin |
| `v_sorting_exceptions` | View | Rejected or review-needed parcels |

Creation script: [`supabase_bo_sung_2026-11-10.sql`](../Webcamandconveyor/too/MachineVision/docs/supabase_bo_sung_2026-11-10.sql). Full guide: [`HUONG_DAN_UPLOAD_TRANG_THAI.md`](../Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md) *(Vietnamese)*.

## 3. Website source code

<!-- Member 3: choose ONE option
     (a) copy the website source into this folder (web-server/src/...) – NEVER commit .env or *.db;
     (b) keep the web app in its own repository and link it:
         git submodule add <web repo URL> web-server/app
     Then complete this section: tech stack (FastAPI / Flask / ...), how to run, screenshots. -->

| Page | Function |
|---|---|
| _(to fill)_ | Create orders, print A7 labels with QR |
| _(to fill)_ | Order tracking |
| _(to fill)_ | Statistics per bin / rejected parcels |

## 4. Security
- Never commit `.env`, database connection strings or the `service_role` key. Commit only `.env.example` with dummy values.
- Enable Row Level Security on every table. The station uses the `service_role` key from its local `.env`.
- The Supabase project ID in the docs is replaced by `<project-id>`.

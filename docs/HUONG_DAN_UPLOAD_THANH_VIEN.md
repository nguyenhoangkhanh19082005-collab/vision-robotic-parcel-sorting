# Hướng dẫn upload phần của từng thành viên (dành cho AI Agent)

> **Cách dùng:** thành viên mở AI Agent của mình (Claude Code, Cursor, Copilot Agent…) trong một thư mục trống, dán **toàn bộ file này** vào khung chat, rồi gõ thêm một dòng:
> `Tôi là TV1` (hoặc `TV2`, `TV3`). Tên GitHub của tôi: `<username>`. Email GitHub: `<email>`. Tên hiển thị: `<Họ và tên>`.
>
> Agent làm theo đúng các bước dưới đây. Thành viên chỉ cần xác nhận khi agent hỏi.

---

## 0. Bối cảnh (agent đọc trước)

- Repo: **https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting** (public, nhánh `main`). Chủ repo: Nguyễn Hoàng Khánh.
- Đây là repo chung của nhóm 4 người. Mục tiêu: **mỗi thành viên tự commit phần mình bằng tài khoản GitHub của chính họ**, để trang *Contributors* ghi đúng công từng người.
- Bản mới nhất phần của từng người nằm sẵn trên **nhánh tạm** `upload/…` của repo. Agent **lấy file từ nhánh đó về và commit lên `main`** dưới tên thành viên. **Không merge** nhánh tạm: merge sẽ mang commit của người khác, thành viên không được tính công.

| Mã | Thành viên | Phụ trách | Nhánh tạm chứa phần cần upload | Số file |
|---|---|---|---|---|
| TV1 | _(thành viên 1)_ | Cơ khí – CAD | `upload/tv1-co-khi-cad` | 333 |
| TV2 | _(thành viên 2)_ | Động học + firmware robot | `upload/tv2-dong-hoc-firmware` | 59 |
| TV3 | _(thành viên 3)_ | Điện – điện tử + server | `upload/tv3-dien-dien-tu-server` | 6 (+ phần tự bổ sung) |
| TV4 | Nguyễn Hoàng Khánh | Vision, giao diện, điều khiển băng tải | đã có trên `main` | — |

Các thành viên upload theo thứ tự nào cũng được, vì các phần không trùng file nhau.

## 1. Quy tắc bắt buộc

1. Commit bằng **danh tính của thành viên** (tên + email đã xác minh trên GitHub), **không** dùng danh tính của agent hay của người khác.
2. **Không** thêm dòng `Co-Authored-By`, `Generated with …` hay tên AI vào commit message. Repo muốn trang Contributors chỉ có tên các thành viên.
3. **Không** `git push --force`, không `git merge` nhánh `upload/*`, không xóa hay sửa file của thành viên khác, không xóa nhánh.
4. **Không** đưa lên `.env`, mật khẩu, key, chuỗi kết nối database, file `*.db`, thư mục `.venv`, file > 100 MB.
5. Trước mỗi lệnh `git push`, in tóm tắt (số file, các commit) và **hỏi thành viên xác nhận**.

## 2. Kiểm tra điều kiện

```bash
git --version                 # cần Git ≥ 2.25 (để có git restore --pathspec-from-file)
git ls-remote https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git HEAD
```

- Chưa có Git: hướng dẫn thành viên cài từ https://git-scm.com rồi chạy lại.
- Thành viên phải **đã chấp nhận lời mời collaborator** (email "invited you to collaborate" hoặc https://github.com/notifications). Chưa có lời mời thì dừng lại, nhắn chủ repo mời.
- Đăng nhập để push: dùng `gh auth login` (GitHub CLI) hoặc Git Credential Manager. Lần push đầu sẽ mở trình duyệt để đăng nhập. **Agent không hỏi và không nhập mật khẩu hay token**: thành viên tự đăng nhập.

## 3. Lấy repo và đặt danh tính

```bash
git clone https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git
cd vision-robotic-parcel-sorting
git config user.name  "<Họ và tên thành viên>"
git config user.email "<email đã xác minh trên GitHub>"
git fetch origin
```

> Repo khoảng 500 MB (có file CAD), clone có thể mất vài phút. Nếu đã clone từ trước: `git checkout main && git pull --ff-only`.
> Email phải trùng một email trong GitHub → Settings → Emails, nếu không commit sẽ **không** được tính vào Contributors. Muốn giấu email thật thì dùng địa chỉ `<id>+<username>@users.noreply.github.com` ở trang đó.

## 4. Lấy file phần của mình từ nhánh tạm

Đặt biến theo mã thành viên (ví dụ TV2):

```bash
BR=origin/upload/tv2-dong-hoc-firmware      # TV1: origin/upload/tv1-co-khi-cad | TV3: origin/upload/tv3-dien-dien-tu-server
git diff -z --name-only --diff-filter=A --output=.git/upload_files.txt $(git merge-base origin/main $BR) $BR
git restore --source=$BR --worktree --pathspec-from-file=.git/upload_files.txt --pathspec-file-nul
git status --short -uall | wc -l            # phải bằng số file ở bảng mục 0
```

PowerShell (Windows): `$BR = "origin/upload/tv2-dong-hoc-firmware"`, thay `$(git merge-base origin/main $BR)` bằng `(git merge-base origin/main $BR)`, đếm file bằng `(git status --short -uall | Measure-Object -Line).Lines`, và thay `grep` ở mục 7 bằng `Select-String`. Danh sách file được ghi bằng `--output` nên PowerShell không làm hỏng ký tự.

Danh sách chỉ gồm **file nhánh tạm thêm mới**, nên không đụng tới file của người khác dù `main` đã thay đổi.

## 5. Commit theo từng nhóm

Chạy lần lượt từng nhóm của mình: `git add <các đường dẫn>` rồi `git commit -m "<message>"`. Nhóm nào không có gì để commit (`nothing to commit`) thì bỏ qua.

### TV1 – Cơ khí – CAD
| # | `git add` | Commit message |
|---|---|---|
| 1 | `robotarm-6-axis/Roboter.STEP robotarm-6-axis/assets/CAD robotarm-6-axis/assets/ROBOTARM2_description robotarm-6-axis/assets/URDF robotarm-6-axis/assets/Vinhne_description` | `CAD: lap rap goc Roboter.STEP, mesh tung khau va URDF` |
| 2 | `robotarm-6-axis/assets/CAD_dong_co_1_27 robotarm-6-axis/assets/CAD_mat_bich robotarm-6-axis/assets/CAD_v2_dai_that_mat_bich robotarm-6-axis/assets/CAD_cang_dai_J2_J3 robotarm-6-axis/assets/CAD_cang_dai_J2_J3_v2 robotarm-6-axis/assets/CAD_vo_J2_cang_dai_giua_nhanh robotarm-6-axis/assets/Ranh_truot_cang_dai robotarm-6-axis/assets/Guoc_truot_dai robotarm-6-axis/assets/CAD_rut_ngan robotarm-6-axis/assets/CAD_dong_co_J4_17PM robotarm-6-axis/assets/Mo_phong_bu_trong_luc_J2` | `CAD: sua doi lap dong co hop so 1:27, mat bich, cang dai, rut ngan cang tay` |
| 3 | `robotarm-6-axis/assets/CAD_giac_hut robotarm-6-axis/assets/CAD_giac_hut_dai robotarm-6-axis/assets/CAD_lap_rap_v3 robotarm-6-axis/assets/Gui_xuong_in robotarm-6-axis/assets/goc_quay_sot` | `CAD: ga giac hut, lap rap robot v3, file gui in 3D` |
| 4 | `robotarm-6-axis/assets/CAD_tram_tong SortingStation/assets/station_equipment Webcamandconveyor/too/MachineVision/assets/station_twin` | `CAD: lap rap toan tram va mo hinh thiet bi` |
| 5 | `robotarm-6-axis/src robotarm-6-axis/research robotarm-6-axis/reports robotarm-6-axis/Changes` | `CAD: script sinh chi tiet, phan tich va kiem tra va cham` |
| 6 | `robotarm-6-axis/assets/README.md robotarm-6-axis/assets/media` | `Docs: README co khi - CAD va anh dong tram 360 do` |

### TV2 – Động học + firmware robot
| # | `git add` | Commit message |
|---|---|---|
| 1 | `robotarm-6-axis/kinematics_poe.py robotarm-6-axis/dong_hoc_step.py robotarm-6-axis/donghoc.py robotarm-6-axis/trajectory.py robotarm-6-axis/gcode_parser.py robotarm-6-axis/src robotarm-6-axis/reports SortingStation/sorting_station/robot_model.py SortingStation/tests/test_robot_model.py` | `Dong hoc: mo hinh PoE tu CAD, IK Damped Least Squares, bang DH tham khao` |
| 2 | `robotarm-6-axis/robotarmver2` | `Firmware: ESP32-S3 dieu khien 6 khop, profile van toc hinh thang, TMC2209` |
| 3 | `robotarm-6-axis/tests` | `Tests: sketch thu tung dong co va hieu chinh khop` |
| 4 | `robotarm-6-axis/docs robotarm-6-axis/README.md robotarm-6-axis/Changes` | `Docs: tai lieu dong hoc, firmware va README robot` |

### TV3 – Điện – điện tử + server
| # | `git add` | Commit message |
|---|---|---|
| 1 | `dien-dien-tu Webcamandconveyor/too/MachineVision/hardware` | `Dien tu: so do mach, bang chan ESP32 va danh sach linh kien` |
| 2 | `web-server Webcamandconveyor/too/MachineVision/docs` | `Server: database Supabase, trigger, view va README web` |

Quy trình mục 4–5 đã được chạy thử trên bản clone: sau khi commit, các file trên `main` trùng từng byte với nhánh tạm.

Sau cùng, gom phần còn sót (nếu có) rồi kiểm tra:

```bash
git add --pathspec-from-file=.git/upload_files.txt --pathspec-file-nul
git commit -m "<TVx>: bo sung file con lai"      # chỉ khi còn file chưa commit
git status --short                               # phải trống
git log --oneline origin/main..HEAD              # các commit của mình
git log --format='%an <%ae>' origin/main..HEAD | sort -u   # chỉ có 1 dòng: tên + email thành viên
```

## 6. Ghi tên mình vào README chính

Mở `README.md` ở thư mục gốc, mục **👥 Thành viên và phân công**. Chỉ sửa **dòng của mình**: thay `<Tên thành viên N>` bằng họ tên, `@github-N` bằng username, và link `https://github.com/` bằng `https://github.com/<username>`. Không sửa dòng của người khác.

```bash
git add README.md
git commit -m "README: them thong tin <TVx>"
```

## 7. Kiểm tra an toàn, rồi push

```bash
git diff --name-only origin/main..HEAD | grep -iE '(^|/)\.env|\.db$|\.venv|secret|password' || echo "OK: khong co file nhay cam"
git push origin HEAD:main
```

- Bị từ chối (`rejected … fetch first`): người khác vừa push. Chạy `git pull --rebase origin main` rồi `git push origin HEAD:main`. Rebase vẫn giữ tên tác giả của mình.
- Báo lỗi file > 100 MB: dừng lại, báo chủ repo. Không tự xóa file của nhóm.

## 8. Xác nhận

1. Mở https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting/commits/main: các commit hiện tên và ảnh đại diện của thành viên.
2. Trang Contributors (`/graphs/contributors`) có thể mất từ vài phút tới vài giờ mới cập nhật.
3. Báo cho thành viên: số commit đã push, link commit, và các việc bổ sung còn lại (mục 9).

## 9. Phần nên bổ sung thêm (mỗi việc một commit riêng)

| Mã | Việc | Chỗ trong repo |
|---|---|---|
| TV1 | Ảnh chụp robot thật sau khi in và lắp; tên và link tác giả thiết kế gốc `Roboter.STEP` | `robotarm-6-axis/assets/media/`, các dòng `<!-- MEDIA -->` / `<!-- Thành viên 1 … -->` trong `robotarm-6-axis/assets/README.md` |
| TV2 | Video robot thật chạy chu trình (kéo thả mp4 < 10 MB vào README trên github.com) | `robotarm-6-axis/README.md` |
| TV3 | Sơ đồ nguyên lý mạch robot (EasyEDA → Export PNG), ảnh mạch thật; **mã nguồn website** (không kèm `.env`, `*.db`) hoặc `git submodule add <URL repo web> web-server/app`; GIF thao tác web | `dien-dien-tu/media/`, `web-server/`, các ô *(điền)* và dòng `<!-- MEDIA -->` |

---

### Dành cho chủ repo (Khánh)
1. Settings → Collaborators → **Add people**: mời username của TV1, TV2, TV3, quyền *Write*.
2. Gửi file này cho 3 thành viên.
3. Khi cả 3 đã push xong:
   - xóa dòng `🚧 Đang hoàn thiện` trong `README.md`;
   - xóa 3 nhánh tạm: `git push origin --delete upload/tv1-co-khi-cad upload/tv2-dong-hoc-firmware upload/tv3-dien-dien-tu-server`;
   - kiểm tra trang Contributors.

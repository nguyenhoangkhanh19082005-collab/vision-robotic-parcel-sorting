# Member upload guide (for AI coding agents)

> 🇻🇳 **Cho thành viên:** mở AI Agent của bạn (Claude Code, Cursor, Copilot Agent…) trong một thư mục trống, dán **toàn bộ file này** vào khung chat, rồi thêm một dòng:
> `I am TV1`. `GitHub username: <username>`. `GitHub email: <email>`. `Display name: <Họ và tên>`.
> Agent sẽ làm hết; bạn chỉ cần đăng nhập GitHub khi được hỏi và xác nhận trước khi push.

---

## 0. Context (agent: read first)

- Repository: **https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting** (public, branch `main`). Owner: Nguyễn Hoàng Khánh.
- This is the shared repository of a four-person student team. Goal: **each member commits their own part with their own GitHub account**, so the *Contributors* page credits everyone correctly.
- The latest version of each member's part is waiting on a **staging branch** `upload/…`. The agent **copies those files onto `main` and commits them under the member's identity**. **Never merge** a staging branch: a merge would bring the owner's commit, and the member would get no credit.

| Code | Member | Area | Staging branch | Files |
|---|---|---|---|---|
| TV1 | _(member 1)_ | Mechanical design – CAD | `upload/tv1-co-khi-cad` | 334 |
| TV4 | Nguyễn Hoàng Khánh | Vision, GUI & conveyor control, robot kinematics & firmware, electronics & server | already on `main` | — |

> **Dec 2026:** the TV2 and TV3 parts were uploaded by the owner (only TV1 is still to come). If you are asked to upload TV2 or TV3, stop: those files are already on `main`.

Members can upload in any order: the parts do not share files.

## 1. Rules (mandatory)

1. Commit with the **member's identity** (name + an email verified on their GitHub account), never the agent's or someone else's.
2. **Do not** add `Co-Authored-By`, `Generated with …` or any AI name to commit messages: the team wants only human members on the Contributors page.
3. **No** `git push --force`, no `git merge` of `upload/*`, never delete or edit other members' files, never delete branches.
4. **Never** commit `.env`, passwords, API keys, database connection strings, `*.db` files, `.venv`, or files larger than 100 MB.
5. Before every `git push`, print a summary (file count, commits) and **ask the member to confirm**.

## 2. Prerequisites

```bash
git --version   # Git >= 2.25 is required (git restore --pathspec-from-file)
git ls-remote https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git HEAD
```

- Git missing: ask the member to install it from https://git-scm.com and retry.
- The member must have **accepted the collaborator invitation** (email "invited you to collaborate" or https://github.com/notifications). No invitation yet: stop and ask them to contact the owner.
- Authentication for push: `gh auth login` (GitHub CLI) or Git Credential Manager; the first push opens a browser sign-in. **The agent never asks for or types passwords or tokens**: the member signs in themselves.

## 3. Clone and set the identity

```bash
git clone https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git
cd vision-robotic-parcel-sorting
git config user.name  "<member display name>"
git config user.email "<email verified on GitHub>"
git fetch origin
```

> The repository is about 500 MB (CAD files), so cloning can take a few minutes. Already cloned: `git checkout main && git pull --ff-only`.
> The email must match one listed under GitHub → Settings → Emails, otherwise the commits are **not** counted on Contributors. To keep the real email private, use the `<id>+<username>@users.noreply.github.com` address shown on that page.

## 4. Bring your files over from the staging branch

Set the staging branch:

```bash
BR=origin/upload/tv1-co-khi-cad
git diff -z --name-only --diff-filter=A --output=.git/upload_files.txt $(git merge-base origin/main $BR) $BR
git restore --source=$BR --worktree --pathspec-from-file=.git/upload_files.txt --pathspec-file-nul
git status --short -uall | wc -l         # must equal the file count in the table of section 0
```

PowerShell (Windows): `$BR = "origin/upload/tv1-co-khi-cad"`, replace `$(git merge-base origin/main $BR)` with `(git merge-base origin/main $BR)`, count files with `(git status --short -uall | Measure-Object -Line).Lines`, and use `Select-String` instead of `grep` in section 7. The file list is written with `--output`, so PowerShell cannot corrupt it.

The list contains **only the files added by the staging branch**, so other members' files are never touched even if `main` has moved on.

## 5. Commit in topic groups

For each group of your code: `git add <paths>` then `git commit -m "<message>"`. Skip a group that says `nothing to commit`.

### TV1 – Mechanical design – CAD
| # | `git add` | Commit message |
|---|---|---|
| 1 | `robotarm-6-axis/Roboter.STEP robotarm-6-axis/assets/CAD robotarm-6-axis/assets/ROBOTARM2_description robotarm-6-axis/assets/URDF robotarm-6-axis/assets/Vinhne_description` | `cad: add base arm assembly, link meshes and URDF` |
| 2 | `robotarm-6-axis/assets/CAD_dong_co_1_27 robotarm-6-axis/assets/CAD_mat_bich robotarm-6-axis/assets/CAD_v2_dai_that_mat_bich robotarm-6-axis/assets/CAD_cang_dai_J2_J3 robotarm-6-axis/assets/CAD_cang_dai_J2_J3_v2 robotarm-6-axis/assets/CAD_vo_J2_cang_dai_giua_nhanh robotarm-6-axis/assets/Ranh_truot_cang_dai robotarm-6-axis/assets/Guoc_truot_dai robotarm-6-axis/assets/CAD_rut_ngan robotarm-6-axis/assets/CAD_dong_co_J4_17PM robotarm-6-axis/assets/Mo_phong_bu_trong_luc_J2` | `cad: geared-motor mounts, pulley flanges, belt tensioners, shortened forearm` |
| 3 | `robotarm-6-axis/assets/CAD_giac_hut robotarm-6-axis/assets/CAD_giac_hut_dai robotarm-6-axis/assets/CAD_lap_rap_v3 robotarm-6-axis/assets/Gui_xuong_in robotarm-6-axis/assets/goc_quay_sot` | `cad: vacuum gripper mount, robot assembly v3 and print-ready files` |
| 4 | `robotarm-6-axis/assets/CAD_tram_tong SortingStation/assets/station_equipment Webcamandconveyor/too/MachineVision/assets/station_twin` | `cad: full-station assembly and equipment models` |
| 5 | `robotarm-6-axis/src robotarm-6-axis/research robotarm-6-axis/reports robotarm-6-axis/Changes` | `cad: part generator scripts, CAD analysis and collision checks` |
| 6 | `robotarm-6-axis/assets/README.md robotarm-6-axis/assets/README.vi.md robotarm-6-axis/assets/media` | `docs: mechanical design README and 360° station animation` |

Finally, sweep up anything left and verify:

```bash
git add --pathspec-from-file=.git/upload_files.txt --pathspec-file-nul
git commit -m "<tvX>: add remaining files"           # only if something is still staged
git status --short                                   # must be empty
git log --oneline origin/main..HEAD                  # your commits
git log --format='%an <%ae>' origin/main..HEAD | sort -u   # exactly one line: the member
```

Sections 4–5 were dry-run on a clone: after committing, the files on `main` are byte-identical to the staging branch.

## 6. Add your name to the main README

Open `README.md` at the repository root, section **👥 Team**. Edit **only your own row**: replace `<Member N>` with your name, `@github-N` with your username and `https://github.com/` with `https://github.com/<username>`. Do the same row in `README.vi.md` (section *Thành viên và phân công*). Do not touch other rows.

```bash
git add README.md README.vi.md
git commit -m "docs: add <tvX> to the team table"
```

## 7. Safety check, then push

```bash
git diff --name-only origin/main..HEAD | grep -iE '(^|/)\.env|\.db$|\.venv|secret|password' || echo "OK: no sensitive files"
git push origin HEAD:main
```

- Rejected (`fetch first`): someone pushed in the meantime. Run `git pull --rebase origin main` and push again; rebasing keeps the member as author.
- "File exceeds 100 MB": stop and report to the owner. Never delete team files to work around it.

## 8. Confirm

1. Open https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting/commits/main – the commits show the member's name and avatar.
2. The Contributors graph (`/graphs/contributors`) can take minutes to hours to refresh.
3. Report back: number of commits pushed, commit links, and the follow-up items in section 9.

## 9. Recommended follow-ups (one commit each)

| Code | Task | Where |
|---|---|---|
| TV1 | Photos of the real printed and assembled robot; name and link of the original `Roboter.STEP` author | `robotarm-6-axis/assets/media/`, the `<!-- MEDIA -->` / `<!-- Member 1 … -->` markers in `robotarm-6-axis/assets/README.md` |

---

### For the repository owner
1. Settings → Collaborators → **Add people**: invite TV1 with *Write* access.
2. Send this file to TV1.
3. When TV1 has pushed:
   - remove the "Almost complete" note from `README.md` and the 🚧 line from `README.vi.md`;
   - delete the staging branches: `git push origin --delete upload/tv1-co-khi-cad`;
   - check the Contributors page.

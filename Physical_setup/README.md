# Physical setup – Raspberry Pi 5

This folder contains the code that runs on the Raspberry Pi 5 on the rotating camera platform (two cameras + stepper motor).

The Pi only has this folder checked out from the repository (sparse checkout). Code is edited, run and pushed **directly on the Pi**.

---

## 1. Pi details

| | |
|---|---|
| Hostname | `Rob7` |
| User | `rob7` |
| IP address | `192.168.1.101` (on the group router) |
| OS | Raspberry Pi OS Lite (64-bit, Debian Trixie) |
| Repo location on the Pi | `/home/rob7/Robotteknologi-7.-semester` |

The password is shared within the group – it is **not** stored in the repo.

If the IP has changed, find `Rob7` in the router's DHCP client list (router admin page = the "Default Gateway" shown by `ipconfig` on Windows).

---

## 2. Connect via SSH (Windows)

Your PC must be on the same network (the group router).

Open **PowerShell** and run:

```powershell
ssh rob7@192.168.1.101
```

- First time: type `yes` to accept the fingerprint.
- Type the password (nothing is shown while typing – that's normal).

### Optional: log in without a password

Run once in PowerShell on your own PC:

```powershell
ssh-keygen -t ed25519
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh rob7@192.168.1.101 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
```

Press Enter at all `ssh-keygen` questions. After this, `ssh` and VS Code connect without asking for the password.

### Copy files from the Pi to your PC

Run in PowerShell on your PC (not inside the SSH session):

```powershell
scp rob7@192.168.1.101:~/cam0.jpg .
```

The file ends up in the folder PowerShell is in (usually `C:\Users\<you>`).

---

## 3. Edit code with VS Code (recommended)

1. Install **VS Code** and the extension **Remote - SSH** (Microsoft).
2. `F1` → **Remote-SSH: Connect to Host…** → `rob7@192.168.1.101` → choose **Linux**.
3. Enter the password when the box appears at the **top center** of the window (it may ask 2–3 times; the Pi closes the connection if you wait more than ~2 minutes).
4. **File → Open Folder** → `/home/rob7/Robotteknologi-7.-semester`.
5. Install the **Python** extension when VS Code offers "Install in SSH".

The terminal in VS Code (`` Ctrl+` ``) is a terminal on the Pi.

If the connection hangs on "Opening Remote…", check *View → Output → Remote - SSH*. To reset a broken install, run `rm -rf ~/.vscode-server` on the Pi and connect again.

---

## 4. Python environment

The virtual environment lives in this folder and is **not** committed.

```bash
cd ~/Robotteknologi-7.-semester/Physical_setup
python3 -m venv --system-site-packages .venv    # only the first time
source .venv/bin/activate                        # every new terminal
pip install -r requirements.txt                  # if the file exists
```

`--system-site-packages` is required so the venv can see `picamera2`, which is installed via `apt`.

When you add a new package, update the requirements file:

```bash
pip freeze > requirements.txt
```

---

## 5. Git workflow on the Pi

The Pi is already authenticated with GitHub (SSH key on the `MazzMT` account) and the repo is cloned with sparse checkout, so only `Physical_setup/` and the top-level files exist on disk.

### Every time you start working

```bash
cd ~/Robotteknologi-7.-semester
git pull
```

### When you want to save your work

```bash
git status                       # check what changed
git add Physical_setup/          # ONLY stage this folder
git commit -m "Short description of the change"
git push
```

You can also use the **Source Control** tab in VS Code (`Ctrl+Shift+G`).

### Rules – read these

- **Only stage `Physical_setup/`.** Avoid `git add .` / `git add -A`.
- **Do not delete** the top-level files (`README.md`, `docker-compose.yml`, `.gitignore`, …) even though they aren't needed on the Pi. Git would see this as a deletion and could remove them from the repo for everyone.
- **Never run `git submodule update`.** `PX4-Autopilot` is a submodule of several GB and is intentionally left empty on the Pi.
- **Don't commit** images, videos or the `.venv/` folder. Make sure the repo's `.gitignore` contains:
  ```
  Physical_setup/.venv/
  Physical_setup/captures/
  ```
- Always `git pull` before you start, so you don't end up with conflicts.
- If git says your push was rejected, run `git pull` first, then `git push` again.

### Commit as yourself (if you're not MazzMT)

The Pi's git identity is set to MazzMT. If you commit from the Pi, set your own name for that commit:

```bash
git -c user.name="YourGitHubName" -c user.email="you@student.aau.dk" commit -m "..."
```

(Pushing still goes through the MazzMT SSH key, but the commit author will be you.)

### Checking out more folders

If the Pi needs another folder from the repo:

```bash
git sparse-checkout add path/to/folder
git sparse-checkout list         # show what's checked out
```

---

## 6. Cameras – quick test

```bash
rpicam-hello --list-cameras                 # should list camera 0 and 1
rpicam-still --camera 0 -o cam0.jpg
rpicam-still --camera 1 -o cam1.jpg
```

---

## 7. Shutting down – important

**Never just pull the power.** It corrupts the SD card.

```bash
sudo shutdown now
```

Wait until the green LED stops flashing before unplugging.

If `apt` ever says *"dpkg was interrupted"*, run:

```bash
sudo dpkg --configure -a
```

---

## 8. Setting up the Pi from scratch (reference)

1. Flash **Raspberry Pi OS Lite (64-bit)** with the latest **Raspberry Pi Imager**.
2. In the customisation step set: hostname `Rob7`, user `rob7` (lowercase), Wi-Fi + country `DK`, and **Enable SSH → password authentication**.
3. Boot, find the IP in the router, `ssh rob7@<ip>`.
4. `sudo apt update && sudo apt full-upgrade -y && sudo reboot`
5. `sudo apt install -y git`, set `git config --global user.name/user.email`.
6. `ssh-keygen -t ed25519`, add `~/.ssh/id_ed25519.pub` at github.com/settings/keys, test with `ssh -T git@github.com`.
7. Sparse clone:
   ```bash
   git clone --filter=blob:none --sparse git@github.com:Andr465m/Robotteknologi-7.-semester.git
   cd Robotteknologi-7.-semester
   git sparse-checkout set Physical_setup
   ```
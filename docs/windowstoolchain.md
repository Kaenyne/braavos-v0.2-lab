```markdown
# Windows Development Environment Setup

This project uses a **VS Code Dev Container** with **WSL 2** and **Docker Desktop** to provide a consistent Linux-based Verilog development environment on Windows. All required tools are pre-installed inside the container, so you do not need to install or configure them manually on Windows.

---

## 1. Prerequisites & Initial Setup

### Step 1: Install WSL 2 with Ubuntu
Open **PowerShell as Administrator** and run:
```powershell
wsl --install -d Ubuntu

```

Restart your computer if prompted, then launch **Ubuntu** from the Start menu to complete your first-time Linux username and password setup.

### Step 2: Install Docker Desktop

1. Download and install [Docker Desktop for Windows](https://www.docker.com/products/docker-desktop/).
2. During installation (or in settings), ensure the **WSL 2 backend** is enabled.
3. Open Docker Desktop and go to **Settings → Resources → WSL Integration**, then toggle integration **On** for **Ubuntu**.

### Step 3: Install VS Code & Extensions

1. Download and install [Visual Studio Code](https://code.visualstudio.com/).
2. Open VS Code and install the following official Microsoft extensions:
* **WSL** (`ms-vscode-remote.remote-wsl`)
* **Dev Containers** (`ms-vscode-remote.remote-containers`)



---

## 2. Clone the Repository & Launch the Container

1. Open your **Ubuntu (WSL)** terminal and run:
```bash
mkdir -p ~/Projects
cd ~/Projects
git clone <REPOSITORY_URL>
cd <REPOSITORY_NAME>

```


> **Note:** Replace `<REPOSITORY_URL>` and `<REPOSITORY_NAME>` with the team's repository details.
> **Important:** Always clone the repository inside the WSL Linux filesystem (such as `~/Projects`), **not** under `/mnt/c`. Running Docker volumes from the Windows filesystem significantly slows down builds and file operations.


2. Open the project in VS Code directly from the Ubuntu terminal:
```bash
code .

```


3. In VS Code, open the Command Palette (`Ctrl+Shift+P`) and select:
```text
Dev Containers: Reopen in Container

```


4. Wait for the container to build and start. **The first launch may take several minutes** while the container image downloads and initializes.

---

## 3. Verify the Environment

Once inside the container, open the VS Code integrated terminal (`Ctrl+``) and verify that the toolchain is available:

```bash
which iverilog
which verilator
which cocotb-config

```

Each command should output a valid file path inside the container.

### Run the Testbench

Verify that simulations run cleanly:

```bash
cd test
make clean && make
python -m cocotb_tools.check_results results.xml

```

A successful run will report passing tests with zero failures.

---

## 4. Daily Workflow

After completing the one-time setup above, your daily workflow is:

1. Start **Docker Desktop**.
2. Open your **Ubuntu** terminal, navigate to `~/Projects/<REPOSITORY_NAME>`, and run `code .` (or open the recent workspace directly in VS Code).
3. If prompted, click **Reopen in Container** (or run `Dev Containers: Reopen in Container` via `Ctrl+Shift+P`).
4. Edit, test, and commit your changes as usual.

**To disconnect:** Simply close the VS Code window. Your files remain saved inside your WSL filesystem, and the container can be reopened anytime.

> **Warning:** **Do not install Verilog, Python, or ASIC toolchains directly on Windows.** Keep all development inside the Dev Container so the entire team uses the exact same tool versions.

```

```
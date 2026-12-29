# Prerequisites & Setup

1. **Environment:** Install ROS 2 (Humble), `rosdep`, `just` (command runner), `direnv` (env manager), and `python3.10-venv`.
2. **Authorize Environment:** Run `direnv allow` in the project root to initialize the Python virtual environment and source ROS 2.
3. **Initialize:** Run `just setup` to clone submodules and install all ROS 2 (system) and Python (pip) dependencies.
4. **Simulator:** Run `just download-fsds` to fetch the FSDS binary.
5. **Build:** Run `just build` to compile the workspace.


### Environment Tools Installation Instruction

Before setting up the workspace, ensure you have the following tools installed:

#### 1. Just (Command Runner)
`just` is used to automate builds, simulation, and deployment tasks.
- **Install (Pre-compiled Binary):**
  ```bash
  curl --proto '=https' --tlsv1.2 -sSf https://just.systems/install.sh | sudo bash -s -- --to /usr/local/bin
  ```

#### 2. Direnv & Python Virtual Environment
`direnv` automatically creates the Python 3.10 virtual environment (via `.envrc`) and sources the ROS 2 environment and workspace whenever you enter the project directory.
- **Install:** `python3.10-venv` is required so `direnv` can create the virtual environment with `ensurepip`/`pip`.
  ```bash
  sudo apt install direnv python3.10-venv
  ```
- **Shell Hook:** Add the following to your `~/.bashrc` (or `~/.zshrc`):
  ```bash
  eval "$(direnv hook bash)"
  ```
- **Authorize:** Once installed, run `direnv allow` in the project root to enable automatic sourcing.
  - *Troubleshooting:* If `direnv allow` failed before `python3.10-venv` was installed, delete the incomplete `.direnv` folder and reload:
    ```bash
    rm -rf .direnv && direnv reload
    ```

#### 3. ROS 2 & Rosdep
This project is built using ROS 2 Humble Hawksbill.
- **Install ROS 2:** Follow the [official ROS 2 Humble installation guide](https://docs.ros.org/en/humble/Installation.html).
- **Initialize Rosdep:** `rosdep` is used to manage system dependencies.
  ```bash
  sudo apt install python3-rosdep
  sudo rosdep init
  rosdep update
  ```

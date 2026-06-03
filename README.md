# TransforMARS

Please find out more details in our paper: ["TransforMARS: Fault-Tolerant Self-Reconfiguration for Arbitrarily Shaped Modular Aerial Robot Systems"](https://arxiv.org/abs/2509.14025)

Video:

Bilibili: https://www.bilibili.com/video/BV1P4Vh6AEaL/

## How to Run

### 1. Set up and activate the environment

```bash
unzip -o .venv.zip
```

#### Windows (PowerShell)

```powershell
.\.venv\.venv\Scripts\Activate.ps1
```

#### Windows (CMD)

```cmd
.venv\.venv\Scripts\activate.bat
```

#### Linux / macOS (bash/zsh)

```bash
source .venv/.venv/bin/activate
```

---

### 2. Run the program
Choose the **CASE** in `config.py`.  
You can modify it directly in **line 5 of `main.py`**:

```python
CASE = "3x2_2f"
```

Available options:
- `"heart"`
- `"3x2_2f"`
- `"3x3_2f"`
- `"3x3_hollow_2f"`

More demos are coming soon...
```bash
python main.py
```

---

### 3. Check the results

- The results will be written to the output file.  
- An example output file is included in the repository for reference.


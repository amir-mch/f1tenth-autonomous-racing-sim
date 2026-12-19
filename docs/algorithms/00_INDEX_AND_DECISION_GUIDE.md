# ۰۰ — راهنمای جامع و ماتریس تصمیم الگوریتم‌های F1TENTH

این پایگاه دانش مجموعه کامل الگوریتم‌های تاییدشده مسابقه خودران **F1TENTH** را برای سه بخش مسابقه‌ای تیم شما (**Time-Trial**، **سرعت + مانع**، و **Head-to-Head**) با در نظر گرفتن سنسورهای استاندارد ۱:۱۰ و دو گزینه سخت‌افزاری (**Jetson Nano 4GB Maxwell** در برابر **Jetson Orin Nano**) جمع‌آوری و تحلیل کرده است.

### سیاست شفافیت شواهد در تمام مستندات
* `[Verified-Paper]` — مستخرج مستقیم از مقاله داوری‌شده یا arXiv (با ذکر سخت‌افزار واقعی تست).
* `[Verified-Repo]` — مستخرج مستقیم از مخزن GitHub یا کد منبع معتبر.
* `[Engineering-Estimate]` — برآورد مهندسی بر پایه پیچیدگی الگوریتم و مشخصات سخت‌افزاری Nano 4GB / Orin Nano.

---

## ۱. فهرست پرونده‌های تخصصی

| پرونده | موضوع | لینک |
| :--- | :--- | :--- |
| **۰۱** | الگوریتم‌های واکنشی و بدون نقشه (`Wall Following`, `FTG`, `Disparity Extender`, `VFH/APF`, `AEB/CBF`) | [01_REACTIVE_MAPLESS.md](./01_REACTIVE_MAPLESS.md) |
| **۰۲** | نقشه‌برداری و مکان‌یابی (`SLAM Toolbox`, `Cartographer`, `Hector/GMapping`, `MIT Particle Filter / range_libc`, `EKF`) | [02_SLAM_AND_LOCALIZATION.md](./02_SLAM_AND_LOCALIZATION.md) |
| **۰۳** | برنامه‌ریزی سراسری، محلی، موانع و سبقت (`TUM Min-Curvature/Time`, `Frenet Lattice`, `Spliner`, `Graph Planner`, `RRT*`, `DATMO/L-Shape`) | [03_PLANNING_AND_OVERTAKING.md](./03_PLANNING_AND_OVERTAKING.md) |
| **۰۴** | کنترل و تعقیب مسیر (`Pure Pursuit`, `Stanley`, `LQR`, `MAP`, `MPCC`, `MPPI`) | [04_CONTROL_AND_TRACKING.md](./04_CONTROL_AND_TRACKING.md) |
| **۰۵** | یادگیری تقویتی و یادگیری ماشین (`PPO/SAC/DQN`, `TAL`, `Residual RL`, `Dreamer World Models`, `DAgger`, `Sim-to-Real`) | [05_LEARNING_AND_RL.md](./05_LEARNING_AND_RL.md) |
| **۰۶** | کالبدشکافی استک‌های قهرمان مسابقات F1TENTH Grand Prix (`ForzaETH`, `TU Wien`, `UPenn`, `TUM`) | [06_COMPETITION_STACKS_BENCHMARK.md](./06_COMPETITION_STACKS_BENCHMARK.md) |
| **۰۷** | پل پیاده‌سازی در `/home/amir/F1-10` (مقیاس `sim_2d` vs `Webots`، تاپیک‌ها، استقرار Nano vs Orin و نقشه راه) | [07_IMPLEMENTATION_BRIDGE_F1_10.md](./07_IMPLEMENTATION_BRIDGE_F1_10.md) |

---

## ۲. واژه‌نامه دوزبانه کلیدی

| اصطلاح انگلیسی | معادل و توضیح کوتاه |
| :--- | :--- |
| **Raceline / Apex** | خط بهینه مسابقه که با بیشترین شعاع گردش از داخل پیچ عبور می‌کند. |
| **Frenet Frame `(s, d)`** | دستگاه مختصات هم‌راستا با مسیر مرجع (`s`: طول طی‌شده، `d`: انحراف جانبی). |
| **Lookahead Distance `L_d`** | فاصله نقطه هدف در جلوی خودرو برای کنترلرهای تعقیب مسیر. |
| **iTTC / AEB** | زمان لحظه‌ای تا برخورد / سیستم ترمز اضطراری خودکار. |
| **Understeer / Oversteer** | کم‌فرمانی (سر خوردن محور جلو به بیرون پیچ) / بیش‌فرمانی (چرخش عقب). |
| **DATMO** | تشخیص و تعقیب اشیاء متحرک (مخصوص ردیابی رقیب در Head-to-Head). |
| **LUT (Lookup Table)** | جدول پیش‌محاسبه‌شده آفلاین برای جستجوی `O(1)` روی برد ضعیف. |

---

## ۳. درخت تصمیم انتخاب معماری (بر اساس بخش مسابقه و دسترسی به نقشه)

```mermaid
flowchart TD
    START["Race Mode & Map Availability"] --> MAPQ{"Is Pre-Race Mapping Allowed?"}
    MAPQ -->|"No (Unknown Track)"| MAPLESS["Use Disparity Extender + FTG + AEB (iTTC)"]
    MAPQ -->|"Yes (Mapped Track)"| LOC["Run SLAM Toolbox (Practice) -> range_libc PF + EKF (Race)"]
    LOC --> MODE{"Which Competition Mode?"}
    MODE -->|"Mode 1: Solo Speed"| M1["TUM Min-Curvature Raceline + MAP (or Pure Pursuit)"]
    MODE -->|"Mode 2: Speed + Obstacles"| M2["Raceline + LiDAR Clustering + Spliner/Frenet + AEB"]
    MODE -->|"Mode 3: Head-to-Head"| HW{"Target Compute Board?"}
    HW -->|"Jetson Nano 4GB (Maxwell)"| M3N["Map Masking + EKF Tracker + ForzaETH Spliner + MAP + AEB"]
    HW -->|"Jetson Orin Nano"| M3O["Predictive Spliner + MAP OR GPU-Accelerated MPPI + AEB"]
```

---

## ۴. معیار ارزیابی دوگانه سخت‌افزاری (Jetson Nano 4GB vs. Orin Nano)

* **`Tier A (Native / Low-Risk)`:** اجرای روان با نرخ ≥ 40–100 Hz، مصرف کم CPU/RAM و بدون ریسک Jitter.
* **`Tier B (Viable with C++/Tuning)`:** قابل اجرا در صورت پیاده‌سازی بهینه C++، وکتوریزه‌کردن یا محدود کردن پارامترها.
* **`Tier C (Avoid on this Hardware)`:** گلوگاه شدید CPU/GPU/RAM یا ناسازگاری نرم‌افزاری؛ در نرخ مسابقه ناپایدار است.

---

## ۵. ماتریس جامع مقایسه تمام الگوریتم‌ها

| خانواده | الگوریتم | نیاز به نقشه | Mode 1 (سرعت) | Mode 2 (مانع) | Mode 3 (H2H) | Nano 4GB | Orin Nano | دلیل اصلی شکست در واقعیت |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **Reactive** | `PID Wall Following` | خیر | ضعیف | ضعیف | خیر | **Tier A** | **Tier A** | Overshoot در تقاطع و پیچ تند |
| **Reactive** | `Follow-the-Gap (FTG)` | خیر | متوسط | خوب | متوسط | **Tier A** | **Tier A** | گیر کردن گوشه شاسی در پیچ / Weaving |
| **Reactive** | `Disparity Extender` | خیر | خوب | بسیار خوب | متوسط | **Tier A** | **Tier A** | نویز تک‌پرتو لیزر و بستن کاذب مسیر |
| **Reactive** | `VFH / APF` | خیر | ضعیف | متوسط | خیر | **Tier A** | **Tier A** | Local Minima و نوسان در راهرو باریک |
| **Safety** | `AEB (iTTC)` | خیر | نگهبان | حیاتی | حیاتی | **Tier A** | **Tier A** | ترمز کاذب در پیچ بدون درنظرگرفتن $\delta$ |
| **SLAM** | `SLAM Toolbox` | — | نقشه‌برداری | نقشه‌برداری | نقشه‌برداری | **Tier B** | **Tier A** | عقب‌ماندن صف اسکن در سرعت بالا |
| **SLAM** | `Cartographer` | — | نقشه‌برداری | نقشه‌برداری | نقشه‌برداری | **Tier C/B** | **Tier A/B** | اشباع CPU روی Nano 4GB |
| **SLAM** | `Hector SLAM` | — | خیر | خیر | خیر | **Tier A** (ناپایدار) | **Tier A** (ناپایدار) | گم‌شدن در پیچ تند بدون Odometry |
| **Localiz.** | `MIT PF (range_libc CDDT)` | بله | عالی | خوب | خوب | **Tier B** | **Tier A** | رانش طولی در مستقیم‌های بدون عارضه |
| **Localiz.** | `EKF (Odom + IMU + PF)` | بله | عالی | عالی | عالی | **Tier A** | **Tier A** | خطای کالیبراسیون سنسور / نبود IMU |
| **Global** | `TUM Min-Curvature (Offline)` | بله | عالی | عالی | عالی | **Tier A** (آفلاین) | **Tier A** (آفلاین) | خروج از پیست اگر $\mu$ اشتباه تخمین زده شود |
| **Local** | `Frenet Lattice` | بله | — | بسیار خوب | خوب | **Tier B** (C++ LUT) | **Tier A** | هزینه چک برخورد و نوسان Switching |
| **Local** | `ForzaETH Spliner` | بله | — | عالی | عالی | **Tier A/B** | **Tier A** | خطای تشخیص رقیب / Localization |
| **Local** | `Predictive Spliner (GP)` | بله | — | عالی | عالی | **Tier B** | **Tier A** | رفتار غیرقابل پیش‌بینی رقیب |
| **Local** | `RRT / RRT*` | خیر/بله | ضعیف | متوسط | خیر | **Tier B/C** | **Tier B** | مسیر تیز غیرهولونومیک و تاخیر متغیر |
| **Control** | `Pure Pursuit (Adaptive)` | بله | خوب | خوب | خوب | **Tier A** | **Tier A** | Corner Cutting و Understeer در سرعت مرزی |
| **Control** | `Stanley` | بله | متوسط | متوسط | ضعیف | **Tier A** | **Tier A** | حساسیت به نویز Localization در سرعت بالا |
| **Control** | `MAP (ForzaETH)` | بله | عالی | عالی | عالی | **Tier A** | **Tier A** | تغییر ضریب اصطکاک کف پیست نسبت به LUT |
| **Control** | `MPCC (NMPC)` | بله | عالی (تیوری) | خوب | خوب | **Tier C** | **Tier A/B** | Solver Timeout / تاخیر Actuator |
| **Control** | `MPPI (GPU Sampling)` | بله | عالی | عالی | عالی | **Tier C** | **Tier A** | نیازمند GPU Ampere و CUDA مدرن |
| **RL** | `End-to-End RL (PPO/DQN)` | خیر | متوسط | ضعیف | ضعیف | **Tier B** (ONNX) | **Tier A** | Sim-to-Real Gap و فرمان Bang-Bang |
| **RL** | `TAL / Residual RL` | بله | خوب | متوسط | متوسط | **Tier B** | **Tier A** | نیاز به Domain Randomization دقیق |
| **RL** | `Dreamer (World Model)` | خیر | خوب | متوسط | ضعیف | **Tier C** | **Tier B** | سنگینی مدل و لرزش فرمان |

---

## ۶. سه استک پیشنهادی نهایی برای تیم

### ۱. استک پایه سریع و مطمئن (Starter / Unknown Track) — مناسب برای هر دو برد
* **کاربرد:** روز اول تست ماشین واقعی + پیست‌هایی که امکان Mapping قبلی ندارند.
* **ترکیب:** `UNC Disparity Extender` (با پارامترهای نرمال‌شده) + `AEB (iTTC قوسی)` در نقش Safety Mux.
* **مزیت:** در چند روز در `sim_2d` آماده می‌شود، بدون نیاز به نقشه یا Localization در هر ۳ بخش خودران حرکت می‌کند.

### ۲. استک متعادل و بهینه برای **Jetson Nano 4GB (Maxwell)** (بهترین گزینه در صورت انتخاب Nano)
* **کاربرد:** رقابت جدی در هر ۳ بخش روی برد محدود `Nano 4GB` (با هسته C++17 برای گلوگاه‌ها).
* **ترکیب:**
  * **Mapping (قبل مسابقه):** `SLAM Toolbox` (در دور آرام) → تولید `raceline.csv` آفلاین با `TUM Minimum-Curvature`.
  * **Localization:** `MIT Particle Filter` (`range_libc` حالت `cddt` روی CPU) + `EKF` (VESC Odom + IMU).
  * **Obstacle & Overtaking:** `Map Masking + LiDAR Clustering + Kalman Tracker` + `ForzaETH Spliner`.
  * **Control & Safety:** کنترلر **`MAP`** (با LUT تایر آفلاین) + نگهبان **`AEB`**.

### ۳. استک قهرمانی سطح اول برای **Jetson Orin Nano** (در صورت انتخاب Orin Nano)
* **کاربرد:** بیشینه‌سازی شانس قهرمانی در Time-Trial و Head-to-Head با استفاده از GPU Ampere.
* **ترکیب (دو مسیر برگزیده مسابقات اخیر):**
  * **مسیر الف (الگوی ForzaETH):** `Cartographer/SynPF` + `TUM Min-Curvature` + `Predictive Spliner (GP)` + کنترلر `MAP` (یا `C++ ACADOS MPCC`).
  * **مسیر ب (الگوی قهرمان IV 2026 UPenn):** `range_libc PF` + `Opponent Kalman Tracker` + **`GPU-Accelerated MPPI`** (مشابه `opp_aware_mppi_f1tenth`) + `AEB`.

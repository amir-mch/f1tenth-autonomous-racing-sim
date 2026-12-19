# ۰۴ — الگوریتم‌های کنترل و تعقیب مسیر (Control & Trajectory Tracking)

وظیفه کنترلر دریافت مسیر هدف (Raceline یا Local Spline) و وضعیت فعلی خودرو `(x, y, yaw, v)` و تولید فرمان دقیق (`steering_angle`, `speed`) با نرخ بالا (≥ 40–100 Hz) است.

---

## ۱. Pure Pursuit و Adaptive Lookahead Pure Pursuit

### ۱.۱ مکانیزم و ایده اصلی
**Pure Pursuit** یک کنترلر هندسی کلاسیک و پراستفاده‌ترین کنترلر پایه در F1TENTH است `[Verified-Paper]` `[Verified-Repo]`. یک نقطه هدف روی مسیر در فاصله جلوتر $L_d$ (Lookahead Distance) انتخاب شده و زاویه فرمان برای کشیدن کمان دایره‌ای که از محور عقب تا آن نقطه عبور کند محاسبه می‌شود:

```math
\delta = \arctan\left(\frac{2 L \sin(\alpha)}{L_d}\right)
```

که در آن $L$ فاصله محوری خودرو (`wheelbase`) و $\alpha$ زاویه نقطه هدف نسبت به محور جلو ربات است. در نسخه **Adaptive Lookahead**، مقدار $L_d$ به صورت خطی یا غیرخطی با سرعت افزایش می‌یابد ($L_d = k_v v + L_{\min}$) تا در سرعت بالا پایدار و در پیچ کند تیز باشد `[Verified-Repo]`.

```mermaid
flowchart LR
    POSE["Localized Pose (x, y, yaw, v)"] --> LD["Adaptive Lookahead L_d(v)"]
    PATH["Target Waypoints"] --> PT["Find Lookahead Point"]
    LD --> PT
    PT --> PP["Compute Curvature & Steer delta"]
    PP --> CMD["AckermannDriveStamped"]
```

### ۱.۲ تناسب با بخش‌های مسابقه
| بخش مسابقه | وضعیت | توضیح |
| :--- | :--- | :--- |
| **Time-Trial (انفرادی سرعت)** | خوب | تا حدود ۶۰–۷۵٪ حداکثر سرعت چسبندگی بسیار مطمئن و سریع است. |
| **سرعت + مانع** | خوب | به راحتی مسیرهای جایگزین تولیدشده توسط Spliner یا Frenet را دنبال می‌کند. |
| **Head-to-Head** | خوب | در ترکیب با Spliner (مانند استک پایه ForzaETH) عملکرد مسابقه‌ای اثبات‌شده دارد. |

### ۱.۳ دلایل موفقیت و شکست
* **موفقیت:** فقط چند خط کد، تقریباً هیچ هزینه CPU ندارد، در برابر نویز خفیف Localization مقاوم است، و رفتار آن کاملاً قابل پیش‌بینی است.
* **دلایل شکست در سرعت‌های مرزی (Limit Handling):**
  1. **Corner Cutting:** با بزرگ شدن $L_d$ در سرعت بالا، خودرو پیچ را می‌برد و به دیواره داخلی نزدیک می‌شود.
  2. **نادیده گرفتن دینامیک تایر (Understeer/Oversteer):** Pure Pursuit فرض می‌کند چرخ‌ها بدون لغزش جانبی (Zero Slip Angle) حرکت می‌کنند. در سرعت بالا روی پیست واقعی، خودرو دچار کم‌فرمانی می‌شود و از خط مسابقه به بیرون پرتاب می‌شود `[Verified-Paper]`.

### ۱.۴ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه / مصرف** | 100+ Hz، مصرف CPU < 3% (حتی در Python) | 100+ Hz، ناچیز | `[Engineering-Estimate]` |
| **حکم نهایی (Verdict)** | **Tier A: Native / Low-Risk** | **Tier A: Native / Low-Risk** | `[Engineering-Estimate]` |

* **مخازن مرجع:** `f1tenth-dev/pure_pursuit`، `f1tenth/ESweek2021_educationclassA3` `[Verified-Repo]`.

---

## ۲. Stanley Controller

### ۲.۱ مکانیزم و ایده اصلی
برخلاف Pure Pursuit که به محور عقب نگاه می‌کند، **Stanley** (معروف از تیم استنفورد در چالش DARPA) کنترل را روی **محور جلو** تعریف کرده و همزمان خطای زاویه ($\psi_e$) و خطای عرضی ($e_{ct}$) را اصلاح می‌کند `[Verified-Paper]`:

```math
\delta = \psi_e + \arctan\left(\frac{k \cdot e_{ct}}{v + k_{\text{soft}}}\right)
```

### ۲.۲ مقایسه با Pure Pursuit در F1TENTH
* **مزایا:** در سرعت‌های پایین تا متوسط خطای عرضی کمتری دارد و مثل Pure Pursuit در پیچ‌ها Corner Cutting شدید ندارد.
* **دلایل شکست در F1TENTH:** به خطای Localization بسیار حساس‌تر است (چون از خطای لحظه‌ای روی محور جلو استفاده می‌کند نه یک نقطه میانگین در جلو) و در سرعت‌های بالا یا تغییر ناگهانی مسیر (مثل شروع مانور سبقت Spliner) فرمان‌های تند و نوسانی صادر می‌کند `[Engineering-Estimate]`.
* **حکم سخت‌افزاری:** **Tier A** روی هر دو برد (از نظر محاسباتی بسیار سبک).

---

## ۳. LQR / LTV-LQR (کنترلر بهینه خطی-درجه دوم)

### ۳.۱ مکانیزم و ایده اصلی
**LQR** سیستم را حول مسیر مرجع با مدل سینماتیک یا دینامیک دوچرخه‌ای (Dynamic Bicycle Model) خطی‌سازی می‌کند و با حل معادله ریکاتی (Riccati Equation) ماتریس بهره بهینه $K$ را برای کمینه‌کردن تابع هزینه خطای عرضی، خطای زاویه و تلاش فرمان ($u^T R u$) محاسبه می‌کند `[Verified-Paper]`.

### ۳.۲ نقاط قوت و ضعف در دنیای واقعی
* **قوت:** فرمان‌دهی بسیار نرم‌تر از Pure Pursuit/Stanley در مستقیم‌ها و پیچ‌های پرسرعت؛ در نظر گرفتن نرخ تغییر فرمان و زاویه لغزش (در مدل دینامیک).
* **ضعف:** مدل خطی در پیچ‌های تند با لغزش غیرخطی تایر دقت خود را از دست می‌دهد و نیاز به تخمین پارامترهای تایر (Cornering Stiffness $C_{\alpha f}, C_{\alpha r}$) دارد `[Engineering-Estimate]`.
* **حکم سخت‌افزاری:** اگر بهره $K$ به صورت آفلاین یا در نرخ پایین‌تر (یا جدول بر اساس سرعت) محاسبه شود، اجرای آنلاین روی **Nano 4GB** در سطح **Tier A** و با حل ریکاتی آنلاین در C++ در سطح **Tier B** است (`Orin Nano`: **Tier A**) `[Engineering-Estimate]`.

---

## ۴. MAP — Model- and Acceleration-based Pursuit (ForzaETH)

### ۴.۱ مکانیزم و ایده اصلی
کنترلر **MAP** (توسعه‌یافته توسط Jonathan Becker و تیم ForzaETH، منتشرشده در ICRA) پل میان سادگی Pure Pursuit و دقت دینامیکی کنترلرهای غیرخطی است `[Verified-Paper]` `[Verified-Repo]`:
1. ابتدا مانند Pure Pursuit شتاب جانبی مورد نیاز $a_{\text{lat}}$ برای رسیدن به نقطه Lookahead را محاسبه می‌کند.
2. سپس به جای فرمول هندسی خام، از یک **جدول جستجوی دو بعدی (Lookup Table - LUT)** که **آفلاین** بر اساس منحنی غیرخطی تایر (Pacejka Magic Formula) و سرعت خودرو ساخته شده استفاده می‌کند تا زاویه فرمان واقعی که آن شتاب جانبی را در پیست ایجاد می‌کند برگرداند!

```mermaid
flowchart LR
    POSE["Pose & Speed v"] --> ALAT["Compute Required Lateral Accel a_lat"]
    PATH["Raceline / Spline"] --> ALAT
    ALAT --> LUT["2D Tire/Pacejka Lookup Table (Precomputed Offline)"]
    LUT --> STEER["Slip-Compensated Steering Angle delta"]
```

### ۴.۲ چرا در مسابقات F1TENTH قهرمان می‌شود؟
* **حل مشکل Understeer بدون سنگینی MPC:** تقریباً با همان سرعت محاسباتی Pure Pursuit ($O(1)$ جستجو در جدول!) رفتار غیرخطی تایر را در سرعت‌های مرزی جبران می‌کند `[Verified-Paper]`.
* **بهترین گزینه برای Jetson Nano 4GB:** چون بخش سنگین برازش مدل تایر آفلاین انجام می‌شود، روی برد ضعیف با نرخ 50–100 Hz اجرا می‌شود `[Engineering-Estimate]`.

### ۴.۳ دلایل شکست
* **وابستگی به کالیبراسیون اصطکاک پیست:** اگر جدول LUT برای پیست با اصطکاک بالا (مثلاً موکت) ساخته شود و در روز مسابقه کف سالن لغزنده‌تر باشد، شتاب جانبی واقعی کمتر از انتظار است و ربات دچار Understeer می‌شود؛ بنابراین نیاز به تنظیم ضریب اصطکاک یا سیستم شناسایی سریع پیش از مسابقه دارد `[Engineering-Estimate]`.

### ۴.۴ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه (Loop Rate)** | 50–100 Hz | 100+ Hz | `[Engineering-Estimate]` |
| **مصرف RAM / CPU** | ناچیز (< 5% 1 Core، LUT چند مگابایت) | ناچیز | `[Engineering-Estimate]` |
| **حکم نهایی (Verdict)** | **Tier A: Native / Low-Risk (بهترین گزینه مسابقه‌ای Nano)** | **Tier A: Native / Low-Risk** | `[Engineering-Estimate]` |

* **مخزن مرجع:** `ForzaETH/race_stack` (`controller/map_controller`) `[Verified-Repo]`.

---

## ۵. MPC / NMPC / MPCC (Model Predictive Contouring Control)

### ۵.۱ مکانیزم و ایده اصلی
**MPCC** برخلاف کنترلرهای تعقیب نقطه زمانی، در هر گام یک مسأله بهینه‌سازی افق محدود (مثلاً $N = 15\text{--}30$ گام آینده) را حل می‌کند تا همزمان:
1. **خطای کانتور (Contouring Error):** فاصله عمودی از خط مرجع را کمینه کند.
2. **پیشروی (Progress / Lag):** مسافت طی‌شده روی پیست را بیشینه کند `[Verified-Paper]`.
3. محدودیت‌های فیزیکی مرز پیست، اصطکاک تایر (Friction Ellipse) و محدودیت فرمان را به عنوان قید سخت (Hard/Soft Constraints) رعایت کند.

### ۵.۲ دلایل موفقیت و شکست
* **موفقیت:** از نظر تئوری و در بنچمارک‌های شبیه‌ساز (`arXiv:2402.18558`)، سریع‌ترین زمان دور را ثبت می‌کند چون خودش Apex را با توجه به حد فیزیکی تایر و ترمز تنظیم می‌کند `[Verified-Paper]`.
* **دلایل شکست در دنیای واقعی و Jetson Nano:**
  1. **تاخیر حل‌گر و Jitter:** حل NMPC با ابزارهایی مثل `ACADOS` یا `CasADi/IPOPT` در Python یا بدون تیونینگ دقیق C++ ممکن است در لحظات شلوغ از سقف زمانی (مثلاً 20 ms برای 50 Hz) عبور کند و باعث **Solver Timeout / Infeasibility** شود `[Engineering-Estimate]`.
  2. **حساسیت شدید به خطای مدل و تاخیر Actuator:** اگر تاخیر سروو فرمان و VESC در مدل پیش‌بینی لحاظ نشود، خودرو دچار نوسان شدید (Spin) می‌شود.
  3. **فشار CPU روی Nano 4GB:** در حالی که MPCC با C++ (`ACADOS` + HPIPM) روی Intel NUC یا Orin Nano به راحتی 40–100 Hz می‌زند، روی Jetson Nano 4GB همزمان با Localization و Planning هسته‌های CPU را تحت فشار قرار می‌دهد و ریسک افت نرخ حلقه دارد `[Engineering-Estimate]`.

### ۵.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه (C++ ACADOS)** | 20–40 Hz (با افق کوتاه $N \le 15$، ریسک Jitter) | 50–100 Hz | `[Engineering-Estimate]` |
| **نرخ حلقه (Python CasADi)** | < 10 Hz (**غیرقابل استفاده**) | 15–30 Hz | `[Engineering-Estimate]` |
| **حکم نهایی (Verdict)** | **Tier C (یا Tier B بسیار محدود با C++ ACADOS)** | **Tier A/B (با C++ ACADOS)** | `[Engineering-Estimate]` |

---

## ۶. MPPI (Model Predictive Path Integral Control)

### ۶.۱ مکانیزم و ایده اصلی
**MPPI** یک کنترلر پیش‌بین مبتنی بر نمونه‌برداری (Sampling-based MPC) است که به جای حل معادلات گرادیانی (که در حضور موانع و رقیب غیرمحدب و سخت می‌شوند)، **هزاران مسیر تصادفی را به صورت موازی روی GPU** شبیه‌سازی می‌کند، هزینه هر کدام (زمان، برخورد با دیوار، برخورد با رقیب) را حساب کرده و میانگین وزن‌دار فرمان بهینه را خروجی می‌دهد `[Verified-Repo]`. تیم UPenn در مسابقه **IV 2026 Detroit** با MPPI مقام اول را کسب کرد `[Verified-Paper]`.

### ۶.۲ چرا برای Orin Nano عالی و برای Nano 4GB محدود است؟
* **Jetson Orin Nano:** دارای GPU معماری Ampere با Tensor Cores است و پیاده‌سازی‌هایی مثل `cedrichld/opp_aware_mppi_f1tenth` مستقیماً روی **Jetson Orin Nano** برای سبقت‌گیری پرسرعت تست و تایید شده‌اند `[Verified-Repo]`.
* **Jetson Nano 4GB (Maxwell):** معماری قدیمی Maxwell فقط 128 هسته دارد، از CUDA مدرن (CUDA 11/12 مورد نیاز `JAX`/`PyTorch` جدید) پشتیبانی نمی‌کند (روی CUDA 10.2 قفل است) و پهنای باند حافظه محدودی دارد؛ بنابراین اجرای MPPI سنگین با هزاران نمونه روی Nano 4GB در نرخ 40+ Hz بسیار دشوار است (`Tier C`) `[Engineering-Estimate]`.

---

## جمع‌بندی منابع این پرونده
* `f1tenth-dev/pure_pursuit`: https://github.com/f1tenth-dev/pure_pursuit `[Verified-Repo]`
* `ForzaETH/race_stack` (MAP Controller): https://github.com/ForzaETH/race_stack `[Verified-Repo]`
* `cedrichld/opp_aware_mppi_f1tenth` (MPPI on Orin Nano): https://github.com/cedrichld/opp_aware_mppi_f1tenth `[Verified-Repo]`
* Evans et al. (2024) (`arXiv:2402.18558`): https://arxiv.org/abs/2402.18558 `[Verified-Paper]`
* Becker et al., *Model- and Acceleration-based Pursuit Controller for High-Performance Autonomous Racing* (ICRA) `[Verified-Paper]`

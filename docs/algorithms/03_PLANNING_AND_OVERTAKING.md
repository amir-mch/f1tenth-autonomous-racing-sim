# ۰۳ — برنامه‌ریزی مسیر سراسری، محلی و سبقت‌گیری (Planning & Overtaking)

در معماری مسابقه‌ای کلاسیک، برنامه‌ریزی به دو لایه تقسیم می‌شود:
1. **برنامه‌ریزی سراسری (Global Planning):** محاسبه سریع‌ترین خط مسابقه (`Raceline`) و پروفیل سرعت روی نقشه کل پیست (معمولاً **آفلاین روی لپ‌تاپ** پیش از مسابقه).
2. **برنامه‌ریزی محلی و سبقت (Local Planning & Overtaking):** انحراف ایمن و سریع از Raceline برای عبور از موانع استاتیک/دینامیک و خودروی رقیب در **زمان واقعی روی برد ربات**.

---

## بخش اول: برنامه‌ریزی سراسری (Global Raceline Optimization)

### ۱. TUM Global Racetrajectory Optimization (`Minimum-Curvature` vs. `Minimum-Time`)

#### ۱.۱ مکانیزم و ایده اصلی
ابزار متن‌باز `TUMFTM/global_racetrajectory_optimization` استاندارد جهانی محاسبه خط مسابقه در F1TENTH است `[Verified-Repo]`:
* **Shortest Path:** کوتاه‌ترین مسیر هندسی را محاسبه می‌کند (مناسب پیچ‌های کند یا شروع؛ معمولاً کندتر از خط بهینه است).
* **Minimum-Curvature (حداقل انحنا):** یک مسأله **Quadratic Program (QP)** حل می‌کند تا مجموع مجذور انحنای مسیر ($\int \kappa^2 ds$) را در عرض پیست کمینه کند `[Verified-Paper]`. این کار باعث می‌شود ربات مسیر **Outside–In–Outside (Apex)** را بگیرد و با بیشترین شعاع گردش ممکن، بیشترین سرعت مجاز در پیچ را داشته باشد. سپس یک حل‌گر Forward-Backward با محدودیت اصطکاک ($a_{\text{lat}} \le \mu g$) و شتاب/ترمز پروفیل سرعت را روی مسیر سوار می‌کند.
* **Minimum-Time (کمینه زمان):** یک مسأله بهینه‌سازی غیرخطی (**OCP با CasADi + IPOPT**) با مدل دینامیکی دوچرخه‌ای/چهارچرخه‌ای، انتقال وزن و محدودیت‌های پیشرانه حل می‌کند تا زمان کل دور کمینه شود `[Verified-Repo]`.

```mermaid
flowchart LR
    MAP["Track Map & Centerline"] --> OPT["Offline TUM Optimizer (Laptop)"]
    OPT -->|"QP (ms-sec)"| MC["Minimum-Curvature + FB Speed Profile"]
    OPT -->|"OCP CasADi/IPOPT (min)"| MT["Minimum-Time Trajectory"]
    MC --> CSV["raceline.csv (x, y, psi, kappa, v_ref)"]
    MT --> CSV
    CSV --> ONBOARD["Loaded Onboard in O(1)"]
```

#### ۱.۲ دلایل موفقیت و شکست
* **موفقیت:** `Minimum-Curvature` در چند ثانیه روی لپ‌تاپ حل می‌شود، نیاز به پارامترهای پیچیده تایر ندارد، و بسیار نزدیک به خط بهینه واقعی است `[Verified-Paper]`.
* **شکست `Minimum-Time` در دنیای واقعی:** به شدت به کالیبراسیون دقیق پارامترهای دینامیکی ($\mu$، سختی تایر، مرکز جرم) حساس است؛ کوچک‌ترین خطا در تخمین ضریب اصطکاک پیست باعث می‌شود ماشین در سرعت پیشنهادی به بیرون پیچ سر بخورد (`Understeer` یا `Spin`) `[Engineering-Estimate]`.
* **نکته کلیدی درباره سخت‌افزار:** چون این بهینه‌سازی **آفلاین روی لپ‌تاپ** انجام می‌شود و فقط فایل `CSV` روی ربات لود می‌شود، هیچ باری روی Jetson Nano ندارد! (اما اگر پیست قابل Mapping قبلی نباشد، استفاده مستقیم ندارد).

#### ۱.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری (اجرای آنلاین فایل خروجی)
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **اجرای آفلاین (لپ‌تاپ)** | روی لپ‌تاپ تیم اجرا می‌شود | روی لپ‌تاپ تیم اجرا می‌شود | `[Verified-Repo]` |
| **بار آنلاین روی برد** | **Tier A** (فقط خواندن آرایه CSV در حافظه) | **Tier A** | `[Engineering-Estimate]` |

* **مخزن مرجع:** `TUMFTM/global_racetrajectory_optimization` `[Verified-Repo]`.

---

## بخش دوم: برنامه‌ریزی محلی، عبور از مانع و سبقت (Local Planning)

### ۲. Frenet-Frame Lattice / Polynomial Sampling

#### ۲.۱ مکانیزم و ایده اصلی
مسیر ربات از مختصات دکارتی `(x, y)` به **دستگاه فرنه (Frenet Frame)** منتقل می‌شود:
* محور $s$: مسافت طی‌شده در امتداد خط مرجع (Centerline یا Raceline).
* محور $d$: انحراف جانبی از خط مرجع (چپ/راست تا مرزهای پیست).

برنامه‌ریز در هر چرخه، مجموعه‌ای از چندجمله‌ای‌های درجه ۴ یا ۵ (Quintic/Quartic Polynomials) را برای $d(s)$ به سمت نقاط هدف مختلف در افق پیش رو تولید می‌کند، مسیرهای برخوردی با موانع/دیواره‌ها و مسیرهای با انحنای بیش‌ازحد را حذف می‌کند، و کم‌هزینه‌ترین مسیر (بر اساس فاصله از Raceline، نرمی، و ایمنی) را انتخاب می‌کند `[Verified-Paper]`.

#### ۲.۲ تناسب با بخش‌های مسابقه
* **انفرادی + مانع:** بسیار خوب — انحراف نرم و بازگشت سریع به Raceline.
* **Head-to-Head:** خوب — با افزودن هزینه فاصله زمانی/مکانی تا رقیب، مسیر سبقت چپ یا راست را انتخاب می‌کند.

#### ۲.۳ دلایل شکست (شبیه‌ساز در برابر دنیای واقعی و سخت‌افزار)
* **انفجار هزینه چک برخورد (Collision Checking):** اگر ۵۰ مسیر نمونه در ۱۰ نقطه تست شوند (۵۰۰ نقطه در هر فریم با فرکانس 20 Hz)، چک کردن برخورد روی Occupancy Grid در Python روی Jetson Nano CPU را اشباع می‌کند `[Engineering-Estimate]`. باید با `C++` یا **Distance Transform LUT** (محاسبه فاصله تا دیوار با پیچیدگی $O(1)$) پیاده‌سازی شود.
* **ناپایداری Switching بین مسیرها:** اگر هزینه مسیر چپ و راست تقریباً برابر شود، برنامه‌ریز بین چپ و راست نوسان می‌کند (Oscillation). نیاز به هیسترزیس زمانی دارد.

#### ۲.۴ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه (Loop Rate)** | 15–30 Hz (با C++ و Distance LUT) | 40–60+ Hz | `[Engineering-Estimate]` |
| **حکم نهایی (Verdict)** | **Tier B: Viable with C++/LUT** | **Tier A: Native / Low-Risk** | `[Engineering-Estimate]` |

---

### ۳. Spliner و Predictive Spliner (ForzaETH)

#### ۳.۱ مکانیزم و ایده اصلی
**Spliner** و نسخه پیشرفته آن **Predictive Spliner** توسط تیم **ForzaETH** برای سبقت‌گیری پرسرعت طراحی شده است `[Verified-Paper]` `[Verified-Repo]`:
* **Spliner پایه:** به جای نمونه‌برداری سنگین از ده‌ها مسیر، فقط هنگام نیاز (وجود مانع یا رقیب روی مسیر)، یک Cubic Spline نرم در مختصات Frenet به سمت نقطه اوج کنار مانع (Apex کنار رقیب) و سپس بازگشت به Raceline می‌سازد.
* **Predictive Spliner:** از **Gaussian Process (GP) Regression** برای یادگیری و پیش‌بینی مسیر آینده خودروی رقیب استفاده می‌کند تا قبل از رسیدن به پیچ، بهترین پنجره زمانی و طرف سبقت را انتخاب کند `[Verified-Paper]`.
* در نتایج منتشرشده ForzaETH، این روش امکان سبقت‌گیری ایمن در سرعت‌هایی تا حدود **۸۳٪ حد فیزیکی خودرو** را فراهم کرده است `[Verified-Paper]`.

```mermaid
flowchart LR
    OPP["Opponent Tracker (x, y, v)"] --> GP["GP Trajectory Predictor"]
    RACE["Global Raceline (s, d=0)"] --> SP["Frenet Cubic Spline Generator"]
    GP --> SP
    MAP["Track Bounds (d_min, d_max)"] --> SP
    SP --> LOCAL["Local Overtaking Waypoints"]
```

#### ۳.۲ دلایل شکست و محدودیت‌ها
* وابسته به **تشخیص دقیق رقیب** و **Localization خوب** (`< 5–10 cm`). اگر ردیاب رقیب به خاطر نویز LiDAR رقیب را گم کند یا با دیوار اشتباه بگیرد، اسپلاین اشتباه تولید می‌شود.
* در `Predictive Spliner`، اگر رقیب رفتار غیرمنتظره (مثلاً دفاع ناگهانی یا ترمز غیرعادی) داشته باشد که با داده‌های GP هم‌خوانی نداشته باشد، پیش‌بینی خطا دارد و لایه Fallback (مثل AEB یا Spline واکنشی) باید وارد عمل شود `[Engineering-Estimate]`.

#### ۳.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **Spliner ساده (بدون GP)** | **Tier A/B** (فوق‌العاده سبک، 30–50 Hz حتی با NumPy) | **Tier A** | `[Engineering-Estimate]` |
| **Predictive Spliner (با GP)** | **Tier B** (بسته به تعداد نقاط GP و C++/Python) | **Tier A** | `[Engineering-Estimate]` |

* **مخزن مرجع:** `ForzaETH/race_stack` (`planners/spliner`, `planners/predictive_spliner`) `[Verified-Repo]`.

---

### ۴. TUM Graph-Based Local Planner (Stahl et al.)

* **مکانیزم:** ساخت یک گراف چندلایه (Multilayer Graph) از گره‌های فضایی در امتداد پیست که در لایه‌های مختلف تصمیمات گسسته (مانند «ماندن در خط»، «سبقت از چپ»، «سبقت از راست») را با هزینه‌های دینامیکی و برخورد ترکیب کرده و کوتاه‌ترین مسیر امن را با جستجوی گراف پیدا می‌کند `[Verified-Paper]` `[Verified-Repo]`.
* **نقاط قوت و ضعف:** بسیار ساختارمند برای Head-to-Head، اما ساخت و به‌روزرسانی گراف چندلایه نسبت به Spliner سنگین‌تر است و اصلی‌ترین کاربرد آن در خودروهای بزرگ‌تر یا بردهای قوی‌تر (NUC/Orin) بوده است `[Verified-Paper]`.
* **حکم سخت‌افزاری:** روی **Jetson Nano 4GB** در سطح **Tier B/C** (سنگین اگر بازساخت گراف آنلاین باشد) و روی **Orin Nano** در سطح **Tier A/B** `[Engineering-Estimate]`.
* **مخزن مرجع:** `TUMFTM/GraphBasedLocalTrajectoryPlanner` `[Verified-Repo]`.

---

### ۵. RRT / RRT* و Hybrid A*

* **RRT / RRT*:** در محیط‌های دارای موانع پیچیده و غیرقابل پیش‌بینی (Lab 6 در F1TENTH: `f1tenth/f1tenth_lab6_template`) به عنوان برنامه‌ریز محلی استفاده می‌شود `[Verified-Repo]`.
  * **چرا در مسابقه واقعی شکست می‌خورد:** خروجی تصادفی (Random) و پرش‌دار دارد، در سرعت بالا همگرا نمی‌شود (Latency غیرقابل پیش‌بینی دارد)، و مسیرهای تیز غیرهولونومیک می‌سازد مگر اینکه با Spline هموارسازی شود `[Verified-Paper]`.
  * **سخت‌افزاری:** روی Nano 4GB به دلیل زمان متغیر جستجو در سطح **Tier B/C** (مناسب سرعت پایین/مانع، نامناسب برای سرعت مسابقه).
* **Hybrid A*:** جستجوی گراف با در نظر گرفتن مدل سینماتیک Ackermann (امکان حرکت رو به جلو و دنده‌عقب). در مسابقه سرعت بالا کند است، اما بهترین ابزار برای **مانور بازیابی (Recovery)** در صورت گیر افتادن جلوی مانع یا چرخش خودرو است `[Engineering-Estimate]`.

---

## بخش سوم: تشخیص و تعقیب رقیب (Opponent Detection & Tracking)

در بخش **Head-to-Head**، بزرگ‌ترین چالش قبل از برنامه‌ریزی سبقت، تشخیص رقیب روی اسکن `2D LiDAR` است:

### ۶. Clustering + Map Masking + L-Shape Fitting + EKF (DATMO)

#### ۶.۱ مکانیزم گام‌به‌گام
1. **حذف پس‌زمینه نقشه (Map Masking):** با دانستن موقعیت خودمان (از Localization)، نقاط LiDAR که روی دیوارهای ثابت نقشه می‌افتند حذف می‌شوند تا فقط نقاط «جدید» (موانع یا رقیب) باقی بمانند `[Verified-Repo]`.
2. **خوشه‌بندی (Clustering):** گروه‌بندی نقاط باقی‌مانده بر اساس فاصله اقلیدسی (مثل DBSCAN یا Breakpoint Detector) و فیلتر کردن خوشه‌ها بر اساس اندازه واقعی ماشین F1TENTH (~0.3 × 0.5 متر).
3. **L-Shape Fitting:** چون LiDAR دوبعدی از یک ماشین مستطیلی معمولاً یک گوشه (شکل L) یا یک ضلع می‌بیند، برازش L-Shape جهت (Heading) و مرکز دقیق رقیب را تخمین می‌زند `[Verified-Paper]`.
4. **Kalman Filter / EKF (DATMO):** موقعیت و سرعت نسبی رقیب را در زمان دنبال کرده و در فریم‌های لحظه‌ای از پرش یا گم‌شدن جلوگیری می‌کند `[Verified-Paper]`.

#### ۶.۲ دلایل شکست در دنیای واقعی
* **Occlusion (سایه‌اندازی):** در پیچ‌ها یا پشت رقیب، فقط چند پرتو به سپر عقب می‌خورد و L-Shape جهت را اشتباه حدس می‌زند.
* **خطای Localization خودی:** اگر Localization ما فقط `15 cm` خطا داشته باشد، Map Masking دیوار پیست را به عنوان یک رقیب متحرک تشخیص می‌دهد (False Positive فاجعه‌بار)! `[Engineering-Estimate]`
* **راه‌حل Mapless (بدون نقشه):** اگر نقشه ندارید، Map Masking ممکن نیست؛ باید از **Segment-to-Segment Motion** (مقایسه خوشه‌های متحرک نسبت به Odometry) یا **دوربین + YOLO/TinyCenterSpeed** استفاده کرد.

#### ۶.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری
| روش تشخیص رقیب | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **LiDAR Clustering + Map Masking + EKF** | **Tier A/B** (~5–10 ms در C++/NumPy بهینه) | **Tier A** | `[Engineering-Estimate]` |
| **Vision (Tiny YOLO / CenterSpeed روی دوربین)** | **Tier C** بدون TensorRT؛ **Tier B** با TensorRT FP32 محدود | **Tier A** (با TensorRT/CUDA) | `[Engineering-Estimate]` |

---

## جمع‌بندی منابع این پرونده
* `TUMFTM/global_racetrajectory_optimization`: https://github.com/TUMFTM/global_racetrajectory_optimization `[Verified-Repo]`
* `TUMFTM/GraphBasedLocalTrajectoryPlanner`: https://github.com/TUMFTM/GraphBasedLocalTrajectoryPlanner `[Verified-Repo]`
* `ForzaETH/race_stack`: https://github.com/ForzaETH/race_stack `[Verified-Repo]`
* `f1tenth/f1tenth_lab6_template`: https://github.com/f1tenth/f1tenth_lab6_template `[Verified-Repo]`
* ForzaETH Paper (`arXiv:2403.11784`): https://arxiv.org/abs/2403.11784 `[Verified-Paper]`
* Evans et al. (2024) (`arXiv:2402.18558`): https://arxiv.org/abs/2402.18558 `[Verified-Paper]`

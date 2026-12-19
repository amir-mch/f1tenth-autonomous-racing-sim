# ۰۲ — الگوریتم‌های نقشه‌برداری و مکان‌یابی (SLAM & Localization)

هر الگوریتم مبتنی بر خط مسابقه (`Raceline`) یا پیش‌بینی رقیب برای کارکرد صحیح به دو خروجی نیاز دارد:
1. **ساخت نقشه پیست (`Occupancy Grid Map`)** در مرحله تمرین یا دور اول.
2. **تخمین لحظه‌ای موقعیت ربات `(x, y, yaw)`** با خطای زیر `5–10 cm` و نرخ بالا (≥ 20–40 Hz) در حین مسابقه `[Verified-Paper]`.

> **نکته حیاتی:** اگر Localization در یک پیچ سریع دچار پرش یا گم‌شدگی شود، بهترین کنترلر جهان (حتی MPCC یا MAP) ربات را مستقیماً به دیواره می‌کوبد.

---

## ۱. روش‌های SLAM دوبعدی (ساخت نقشه و Pose-Graph)

### ۱.۱ SLAM Toolbox
* **مکانیزم:** Pose-Graph SLAM مدرن در اکوسیستم ROS 2 که اسکن‌های متوالی LiDAR را با Odometry ترکیب کرده و با تشخیص Loop Closure، خطای انباشته نقشه را در مقیاس کل پیست اصلاح می‌کند `[Verified-Paper]`. قابلیت **Lifelong Mapping / Localization Mode** نیز دارد.
* **تناسب با مسابقه:** استاندارد اصلی برای **ساخت نقشه پیست قبل از مسابقه** در ROS 2. برای مسابقه سرعت بالا، معمولاً یک بار در دور آرام با `SLAM Toolbox` نقشه ساخته و ذخیره می‌شود و در دور مسابقه به جای SLAM، از `Particle Filter` سبک‌تر استفاده می‌شود.
* **دلایل موفقیت:** دقت بسیار خوب در Loop Closure، پایداری در ROS 2، و قابلیت ذخیره/بارگذاری آسان نقشه (`map_saver`).
* **دلایل شکست:** در پیچ‌های تند بدون Odometry دقیق یا در نرخ‌های بالای سرعت (> 6–8 m/s) روی CPU ضعیف ممکن است صف پیام‌های اسکن عقب بیفتد و نقشه «شبح‌دار» (Ghosting) شود `[Engineering-Estimate]`.

### ۱.۲ Google Cartographer
* **مکانیزم:** Graph-based SLAM مبتنی بر ساخت **Submap** و تطبیق اسکن با روش Branch-and-Bound برای Loop Closure `[Verified-Paper]`.
* **کاربرد مسابقه‌ای:** تیم **ForzaETH** از `Cartographer` (یا ترکیب آن با EKF/SynPF) استفاده کرده است `[Verified-Repo]`.
* **دلایل موفقیت:** دقیق‌ترین نقشه و کمترین Drift در پیست‌های پیچیده، مخصوصاً زمانی که با IMU و Wheel Odometry ترکیب شود.
* **دلایل شکست روی Jetson Nano:** مصرف CPU و RAM آن بالا است؛ با تنظیمات پیش‌فرض روی Jetson Nano 4GB هسته‌های CPU را اشباع می‌کند و باعث تاخیر (Lag) در کل سیستم می‌شود. استفاده از آن روی Nano 4GB فقط با محدود کردن شدید پنجره جستجوی Loop Closure و کاهش رزولوشن Submap ممکن است `[Engineering-Estimate]`.

### ۱.۳ Hector SLAM و GMapping
* **Hector SLAM:** تطبیق اسکن Gauss-Newton **بدون نیاز به Odometry** و بدون Loop Closure `[Verified-Paper]`. روی Jetson Nano بسیار سبک است، اما در پیچ‌های تند و لرزش‌های شاسی F1TENTH به سرعت Tracking را از دست می‌دهد و نقشه را خراب می‌کند `[Verified-Paper]`. **برای مسابقه توصیه نمی‌شود.**
* **GMapping:** فیلتر ذره‌ای Rao-Blackwellized (RBPF). به Odometry خوب وابسته است، Loop Closure گراف‌محور ندارد، و با کاهش تعداد ذرات برای سبک شدن روی Jetson Nano کیفیت نقشه به شدت افت می‌کند `[Engineering-Estimate]`.

### مقایسه روش‌های SLAM روی سخت‌افزار دوگانه
| الگوریتم | نیاز به Odom/IMU | کیفیت نقشه | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **SLAM Toolbox** | توصیه‌شده | بسیار خوب | **Tier B** (مناسب نقشه‌برداری دور آرام) | **Tier A** | `[Engineering-Estimate]` |
| **Google Cartographer** | اختیاری (با Odom+IMU عالی) | عالی | **Tier C / Tier B سخت** (نیازمند تیون شدید Lua) | **Tier A / B** | `[Engineering-Estimate]` |
| **Hector SLAM** | ندارد | ضعیف در سرعت | **Tier A (سبک)** — اما **ناپایدار در پیچ تند** | **Tier A** (ناپایدار) | `[Verified-Paper]` |
| **GMapping** | الزامی | متوسط | **Tier B** | **Tier A** | `[Engineering-Estimate]` |

---

## ۲. MIT Particle Filter با `range_libc` (مکان‌یابی مسابقه‌ای)

### ۲.۱ مکانیزم و ایده اصلی
**Monte Carlo Localization (MCL / Particle Filter)** پس از در دست داشتن نقشه ثابت پیست (`.pgm` / `.png`)، مجموعه‌ای از $N$ ذره (فرضیه مکان `(x, y, yaw)`) را توزیع می‌کند:
1. **Motion Update:** ذرات بر اساس داده‌های Odometry (`/odom`) جابه‌جا می‌شوند.
2. **Sensor Update:** برای هر ذره، شبیه‌سازی Ray-Casting روی نقشه انجام شده و با اسکن واقعی LiDAR مقایسه می‌شود تا وزن ذرات محاسبه گردد.
3. **Resampling:** ذرات با وزن بالا تکثیر و ذرات پرت حذف می‌شوند.

راز سرعت بالای پیاده‌سازی MIT/F1TENTH در کتابخانه **`range_libc`** (توسعه‌یافته توسط Corey Walsh و Sertac Karaman) است که به جای Ray-Casting سنتی، از الگوریتم‌های پیش‌محاسبه‌شده مثل **CDDT (Compressed Directional Distance Transform)** یا **Ray Marching (RMGPU)** استفاده می‌کند `[Verified-Repo]`.

```mermaid
flowchart LR
    O["Odometry (/odom)"] --> M["Motion Model Update"]
    MAP["Static Track Map"] --> RL["range_libc (CDDT / RM / GPU)"]
    SCAN["LaserScan (/scan)"] --> S["Sensor Likelihood Weighting"]
    M --> S
    RL --> S
    S --> R["Resampling & Weighted Pose (/pf/pose/odom)"]
```

### ۲.۲ تناسب با بخش‌های مسابقه
| بخش مسابقه | وضعیت | توضیح |
| :--- | :--- | :--- |
| **Time-Trial (انفرادی سرعت)** | عالی (استاندارد طلایی) | مکان‌یابی با خطای چند سانتی‌متر و نرخ 40+ Hz روی نقشه ثابت. |
| **سرعت + مانع** | خوب | تا زمانی که موانع کل دید LiDAR را نپوشانند، با مدل خطای کوتاه‌مدت (Short/Random Beam) مقاوم می‌ماند. |
| **Head-to-Head** | خوب (با فیلتر) | خودروی رقیب بخشی از پرتوها را مسدود می‌کند؛ باید وزن‌دهی اسکن طوری تنظیم شود که پرتوهای برخوردی به رقیب باعث جهش ذرات نشوند. |

### ۲.۳ سنسورها و پیش‌نیازها
* **پیش‌نیازها:** نقشه ثابت پیست (Static Map)، `2D LiDAR` (`/scan`) و `Odometry` (`/odom` از VESC).

### ۲.۴ دلایل موفقیت
* با استفاده از `range_libc` (به‌خصوص حالت `cddt` یا `pcddt` روی CPU و `rmgpu` روی GPU)، نرخ به‌روزرسانی به **40–100 Hz** می‌رسد که برای کنترلرهای سرعت بالا ضروری است `[Verified-Repo]` `[Verified-Paper]`.
* برخلاف Scan Matching محلی، در صورت پرش کوچک قادر به بازیابی موقعیت است.

### ۲۵ دلایل شکست (شبیه‌ساز در برابر دنیای واقعی و سخت‌افزار)
* **راهروهای یکنواخت و بدون عارضه (Featureless Corridors):** در مستقیم‌های طولانی با دو دیوار موازی صاف، LiDAR اطلاعات طولی کافی ندارد و ذرات در امتداد مسیر پخش می‌شوند (Longitudinal Drift). با تکیه بیشتر به Wheel Odometry در کوتاه‌مدت کنترل می‌شود `[Engineering-Estimate]`.
* **خطای بیش‌ازحد Odometry هنگام لغزش چرخ (Wheel Slip):** در ترمز شدید یا چرخش چرخ‌ها، Odometry VESC خطا می‌دهد؛ اگر نویز مدل حرکت (Motion Model Noise) خیلی کوچک تنظیم شود، کل ذرات از موقعیت واقعی جا می‌مانند (Particle Deprivation).
* **موانع بزرگ یا تغییرات محیطی نسبت به نقشه:** اگر در روز مسابقه بنرها یا موانع بزرگ کنار پیست تغییر کرده باشند، Likelihood ذرات به هم می‌ریزد.
* **محدودیت CUDA/Python روی Jetson Nano:** نسخه کلاسیک `range_libc` برای کامپایل بخش `rmgpu` وابسته به CUDA/Cython قدیمی است؛ روی Nano 4GB حالت `cddt` روی CPU (تک/چندهسته‌ای C++) معمولاً بی‌دردسرتر و پایدارتر است `[Engineering-Estimate]`.

### ۲.۶ کارت امکان‌سنجی دوگانه سخت‌افزاری (Jetson Nano 4GB vs. Orin Nano)
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه (Loop Rate)** | 30–50 Hz (با `range_libc` CDDT و ~500–1000 ذره) | 60–100+ Hz (تا 2000+ ذره یا GPU) | `[Engineering-Estimate]` |
| **مصرف RAM / CPU** | ~150–300 MB RAM (جدول پیش‌محاسبه CDDT)، 1–2 Core | ناچیز (~10–20% 1 Core) | `[Engineering-Estimate]` |
| **نیاز به C++ / GPU** | هسته C++/Cython `range_libc` الزامی است | C++ یا GPU | `[Verified-Repo]` |
| **تفکیک Offline / Online** | جدول Distance Transform یک بار در شروع لود می‌شود | جدول یک بار لود می‌شود | `[Verified-Repo]` |
| **حکم نهایی (Verdict)** | **Tier B: Viable with C++/Tuning (CDDT)** | **Tier A: Native / Low-Risk** | `[Engineering-Estimate]` |

### ۲.۷ مسیر شخصی‌سازی در `/home/amir/F1-10`
* **مخازن مرجع:** `f1tenth/particle_filter` و `CoreyWalker/range_libc` `[Verified-Repo]`.
* **نکته در این ریپو:** در `sim_2d` موقعیت دقیق (`/ego_racecar/odom`) به صورت Ground Truth در دسترس است، اما برای تست واقعی استک قبل از انتقال به ربات فیزیکی، باید `particle_filter` را روی `/scan` و `/odom` نویزدار آزمایش کرد.

---

## ۳. هم‌جوشی سنسورها: EKF / UKF (`robot_localization`) و SynPF

### ۳.۱ مکانیزم و ایده اصلی
* **EKF/UKF (`robot_localization`):** داده‌های سرعت خطی از Wheel Odometry (VESC)، نرخ زاویه‌ای $\dot{\psi}$ و شتاب از `IMU`، و خروجی نرخ‌پایین‌تر Localization لیزری (مثل Cartographer یا Particle Filter) را ترکیب می‌کند تا یک تخمین پیوسته، بدون پرش و با نرخ بالا (50–100 Hz) تولید کند.
* **SynPF (ForzaETH):** در استک ForzaETH برای کاهش تاخیر مکان‌یابی از ترکیب هوشمندانه Odometry/IMU و Particle Filter بهینه استفاده شده است `[Verified-Repo]`.

### ۳.۲ چرا حیاتی است؟
* LiDAR معمولاً نرخ `10–40 Hz` دارد، اما کنترلرها برای نرمی فرمان به نرخ `50–100 Hz` نیاز دارند.
* هنگام لغزش تایر، چرخ‌ها می‌چرخند ولی سرعت واقعی خودرو تغییر کرده است؛ `IMU` خطای زاویه‌ای چرخ را جبران می‌کند.

### ۳.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **نرخ حلقه / مصرف** | 50–100 Hz، مصرف CPU < 5% (فیلتر خطی 2D سبک است) | 100+ Hz، ناچیز | `[Engineering-Estimate]` |
| **حکم نهایی (Verdict)** | **Tier A: Native / Low-Risk** | **Tier A: Native / Low-Risk** | `[Engineering-Estimate]` |

### ۳.۴ شکاف فعلی در `/home/amir/F1-10`
* در [ros2_f1tenth_bridge.py](file:///home/amir/F1-10/scripts/ros2_f1tenth_bridge.py) و [f1tenth_controller.py](file:///home/amir/F1-10/controllers/f1tenth_controller/f1tenth_controller.py) در حال حاضر فقط `/scan`، `/odom` و `/camera/image_raw` منتشر می‌شوند و تاپیک `/imu/data` وجود ندارد. برای پیاده‌سازی EKF واقعی در شبیه‌ساز Webots باید داده‌های `Gyro` و `InertialUnit` به `/imu/data` متصل شوند.

---

## جمع‌بندی منابع این پرونده
* `f1tenth/particle_filter`: https://github.com/f1tenth/particle_filter `[Verified-Repo]`
* `CoreyWalker/range_libc`: https://github.com/CoreyWalker/range_libc `[Verified-Repo]`
* `ForzaETH/race_stack`: https://github.com/ForzaETH/race_stack `[Verified-Repo]`
* ForzaETH Paper (arXiv:2403.11784): https://arxiv.org/abs/2403.11784 `[Verified-Paper]`
* Evans et al. (2024), *Unifying F1TENTH Autonomous Racing*: https://arxiv.org/abs/2402.18558 `[Verified-Paper]`

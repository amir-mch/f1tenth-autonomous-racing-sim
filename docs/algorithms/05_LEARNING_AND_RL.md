# ۰۵ — الگوریتم‌های یادگیری تقویتی و یادگیری ماشین (Learning & RL)

در مقالات پژوهشی F1TENTH، یادگیری تقویتی (RL) سهم بسیار بزرگی دارد، اما در **مسابقات فیزیکی F1TENTH Grand Prix** تا امروز بسیار کمتر از روش‌های کلاسیک (مثل ForzaETH یا UPenn MPPI) برنده شده‌اند `[Verified-Paper]`. این پرونده دقیقاً توضیح می‌دهد هر خانواده یادگیری چگونه کار می‌کند، چه زمانی موفق می‌شود، و چرا در انتقال به ربات واقعی شکست می‌خورد.

---

## ۱. End-to-End Deep RL (PPO / SAC / TD3 / DQN)

### ۱.۱ مکانیزم و ایده اصلی
یک شبکه عصبی (معمولاً MLP برای پرتوهای downsampleشده LiDAR، یا CNN 1D) مستقیماً بردار اسکن `/scan` و سرعت فعلی را می‌گیرد و فرمان `(steering, speed)` را خروجی می‌دهد:
* **روش‌های پیوسته:** `PPO`، `SAC`، `TD3` روی `f1tenth_gym` `[Verified-Paper]`.
* **روش گسسته و تعمیم بین پیست‌ها:** کار **Michael Bosello** (*"Train in Austria, Race in Montecarlo"*, CCNC) نشان داد با `DQN` روی LiDAR خام می‌توان بدون بازآموزی روی پیست‌های جدید نیز حرکت کرد `[Verified-Paper]`.

```mermaid
flowchart LR
    SCAN["Downsampled LaserScan (e.g. 108 beams)"] --> NN["Policy Network (MLP / 1D-CNN)"]
    VEL["Velocity / Prev Action"] --> NN
    NN --> ACT["Steer & Speed (or Residual Delta)"]
    ACT --> SAFE["Optional Safety Filter (AEB / CBF)"]
```

### ۱.۲ دلایل شکست در دنیای واقعی (Sim-to-Real Gap)
1. **تغییر اصطکاک تایر (Friction Shift):** سیاست RL در شبیه‌ساز `f1tenth_gym` روی یک ضریب اصطکاک ثابت $\mu$ آموزش می‌بیند؛ روی کف واقعی پیست مسابقه، لغزش متفاوت باعث خروج از پیست می‌شود `[Verified-Paper]`.
2. **لرزش Bang-Bang در فرمان:** سیاست‌های RL خالص بدون جریمه نرخ تغییرات فرمان (Action Smoothness) تمایل به تغییر سریع و ناگهانی فرمان چپ/راست دارند که به سروو آسیب می‌زند و باعث ناپایداری می‌شود `[Verified-Paper]`.
3. **نداشتن ضمانت ایمنی و دشواری بازآموزی روز مسابقه:** اگر در روز مسابقه پیست تغییر کند یا موانع جدید بگذارند، تیم زمان و امکان بازآموزی میلیون‌ها گام روی ربات واقعی را ندارد `[Engineering-Estimate]`.
4. **محدودیت سرعت ترمزگیری:** همان‌طور که **Evans et al.** نشان دادند، RL خالص در یادگیری پروفیل سرعت بهینه (ترمز سنگین قبل از پیچ تند) ضعیف عمل می‌کند `[Verified-Paper]`.

### ۱.۳ کارت امکان‌سنجی دوگانه سخت‌افزاری (اجرای Inference شبکه)
| معیار | Jetson Nano 4GB (Maxwell) | Jetson Orin Nano | برچسب |
| :--- | :--- | :--- | :--- |
| **Inference (MLP کوچک 2×256)** | **Tier A/B** (2–8 ms با ONNX/TensorRT FP32 یا C++) | **Tier A** (< 1 ms) | `[Engineering-Estimate]` |
| **PyTorch خام در Python** | **Tier C** (سنگین، مصرف RAM بالا، Jitter) | **Tier B** | `[Engineering-Estimate]` |
| **آمادگی مسابقه‌ای (Real)** | ضعیف بدون لایه ایمنی | متوسط با لایه ایمنی | `[Verified-Paper]` |

---

## ۲. Trajectory-Aided RL (TAL) و Residual RL

### ۲.۱ مکانیزم و ایده اصلی
برای حل شکست‌های End-to-End RL، دو رویکرد ترکیبی بسیار موفق‌تر ظاهر شده‌اند:
* **Trajectory-Aided Learning (Evans et al., IEEE RA-L):** تابع پاداش RL با یک خط مرجع بهینه (Raceline) هدایت می‌شود تا عامل یاد بگیرد قبل از پیچ‌ها ترمز بگیرد و Apex را رعایت کند `[Verified-Paper]`.
* **Residual RL:** یک کنترلر کلاسیک مطمئن (مثل `Pure Pursuit` یا `MAP`) فرمان پایه $u_{\text{base}}$ را می‌دهد و شبکه RL فقط یک اصلاح کوچک $\Delta u$ روی آن اعمال می‌کند تا لغزش غیرمدل‌شده تایر را جبران کند `[Verified-Paper]`.

### ۲.۲ نقاط قوت و ضعف
* **قوت:** همگرایی سریع‌تر، رفتار ایمن‌تر در دنیای واقعی، و حفظ ساختار پایه کنترلر کلاسیک.
* **ضعف:** همچنان نیازمند آموزش در شبیه‌ساز نزدیک به واقعیت (Domain Randomization) است و در Head-to-Head نیازمند ورودی‌های رقیب است.
* **حکم سخت‌افزاری:** برای Inference روی Nano 4GB (با ONNX/C++) در سطح **Tier B** و روی Orin Nano در سطح **Tier A** `[Engineering-Estimate]`.

---

## ۳. Model-Based RL (World Models / Latent Imagination)

### ۳.۱ مکانیزم و ایده اصلی
کار **Axel Brunnbauer et al.** (*"Latent Imagination Facilitates Zero-Shot Transfer in Autonomous Racing"*, ICRA) از معماری **Dreamer (World Model)** استفاده می‌کند: عامل یک مدل پویا از محیط در فضای نهان (Latent Space) یاد می‌گیرد و سیاست کنترل را در «تخیل» همان مدل آموزش می‌دهد `[Verified-Paper]`.

### ۳.۲ نقاط قوت و ضعف
* **قوت:** بهره‌وری نمونه (Sample Efficiency) بسیار بالا و انتقال Zero-Shot قابل توجه از شبیه‌ساز به ربات واقعی `[Verified-Paper]`.
* **ضعف:** اجرای شبکه World Model (RSSM + Encoder + Actor) در زمان واقعی سنگین‌تر از MLP ساده است و همچنان در کنترل واقعی گاهی رفتار Bang-Bang نشان داد `[Verified-Paper]`.
* **حکم سخت‌افزاری:** روی **Jetson Nano 4GB** در سطح **Tier C** (حافظه کم و Maxwell بدون Tensor Cores) و روی **Orin Nano** در سطح **Tier B** `[Engineering-Estimate]`.

---

## ۴. Imitation Learning (DAgger) و یادگیری مدل تایر (GP-MPC / Pacejka)

### ۴.۱ Imitation Learning / Behavioral Cloning / DAgger
* **مکانیزم:** یادگیری تقلیدی از خروجی یک متخصص (مثلاً راننده انسانی یا کنترلر `MPC` سنگین) تا یک شبکه سبک بتواند رفتار `MPC` را با تاخیر کمتر تقلید کند `[Verified-Paper]`. همچنین برای سبقت‌گیری با RNN روی داده‌های MPC (`JZ76/Training-Overtaking-Algorithm`, ICAC) استفاده شده است `[Verified-Repo]`.
* **چرا Behavioral Cloning ساده شکست می‌خورد:** به محض اینکه ربات کمی از مسیر متخصص خارج شود (Distribution Shift)، حالت‌های جدید را ندیده و به دیوار می‌خورد. الگوریتم **DAgger** با برچسب‌گذاری اصلاحی در حالت‌های خطا این مشکل را کاهش می‌دهد.

### ۴.۲ یادگیری مدل تایر و دینامیک (کاربردی‌ترین نوع ML در مسابقه!)
به جای جایگزینی کل استک با شبکه عصبی، موفق‌ترین تیم‌ها از یادگیری ماشین فقط برای **شناسایی سیستم (System Identification)** استفاده می‌کنند:
* برازش منحنی Pacejka برای جدول `MAP` (ForzaETH) `[Verified-Paper]`.
* استفاده از **Gaussian Process (GP)** برای پیش‌بینی مسیر رقیب (`Predictive Spliner`) `[Verified-Paper]` یا اصلاح خطای مدل در `GP-MPC`.
* **مزیت بزرگ:** ایمنی و قابل‌تحلیل‌بودن استک کلاسیک حفظ می‌شود، در حالی که دقت دینامیکی بالا می‌رود.

---

## جمع‌بندی منابع این پرونده
* Evans et al. (2024), *Unifying F1TENTH Autonomous Racing* (`arXiv:2402.18558`): https://arxiv.org/abs/2402.18558 `[Verified-Paper]`
* Evans et al., *High-speed Autonomous Racing using Trajectory-aided Deep Reinforcement Learning* (IEEE RA-L) `[Verified-Paper]`
* Brunnbauer et al., *Latent Imagination Facilitates Zero-Shot Transfer in Autonomous Racing* (ICRA) `[Verified-Paper]`
* Bosello et al., *Train in Austria, Race in Montecarlo: Generalized RL for Cross-Track F1tenth LIDAR-Based Races* (CCNC) `[Verified-Paper]`
* `JZ76/Training-Overtaking-Algorithm`: https://github.com/JZ76/Training-Overtaking-Algorithm `[Verified-Repo]`

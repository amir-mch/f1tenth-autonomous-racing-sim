# ۰۶ — کالبدشکافی استک‌های قهرمان مسابقات F1TENTH Grand Prix

این پرونده استک‌های واقعی تیم‌های برتر مسابقات بین‌المللی **F1TENTH Autonomous Grand Prix** (که اکنون در سری RoboRacer نیز ادامه دارد) را بررسی می‌کند.

> **نکته حیاتی (Negative Evidence):** هیچ‌کدام از تیم‌های قهرمان اخیر، استک کامل و سنگین خود را روی **Jetson Nano 4GB (نسل قدیم Maxwell)** اجرا نکرده‌اند؛ آن‌ها عمدتاً از **Intel NUC** یا **Jetson Xavier/Orin** استفاده کرده‌اند `[Verified-Paper]` `[Verified-Repo]`. بنابراین در پایان هر تیم، دقیقاً مشخص شده کدام بخش از استک آن‌ها به Jetson Nano 4GB منتقل می‌شود و کدام بخش فقط برای Orin Nano مناسب است.

---

## ۱. ForzaETH (ETH Zürich) — استک `race_stack`

* **افتخارات تاییدشده:** مقام اول F1TENTH GP Germany 2022 (Lausitzring)، مقام اول ۱۱امین F1TENTH GP London (ICRA 2023)، و مقام اول ۲۵امین رقابت Roboracer (IV 2025) `[Verified-Paper]` `[Verified-Repo]`.
* **سخت‌افزار واقعی استفاده‌شده:** **Intel NUC 10 (Core i7-10710U)** یا Jetson Xavier NX / Orin NX، لیزر `Hokuyo UST-10LX`، کنترلر موتور `VESC` با `IMU` داخلی (و شتاب‌دهنده اختیاری Coral USB TPU برای مدل‌های بینایی مثل TinyCenterSpeed در حدود 8.5 ms) `[Verified-Paper]`.
* **معماری کامل استک:**
  1. **Localization:** ترکیب `Cartographer` / `SynPF` و Odometry/IMU `[Verified-Repo]`.
  2. **Global Planning (Offline):** بهینه‌سازی `Minimum-Curvature` (مبتنی بر TUM) `[Verified-Repo]`.
  3. **Opponent Detection & Prediction:** `Map Masking` + خوشه‌بندی LiDAR + `Kalman Filter` + پیش‌بینی مسیر با **Gaussian Process (`Predictive Spliner`)** `[Verified-Paper]`.
  4. **Local Planning:** `Spliner` در مختصات Frenet برای سبقت سریع `[Verified-Repo]`.
  5. **Control:** کنترلر **`MAP` (Model- and Acceleration-based Pursuit)** با جدول LUT آفلاین تایر در فرکانس بالا `[Verified-Paper]`.
* **چرا برنده شد؟** ترکیب هوشمندانه: سادگی و سرعت `MAP` (بدون سربار سنگین NMPC)، سبقت پیش‌بینانه در فضای Frenet، و آزمایش دقیق روی ماشین واقعی به جای پیچیدگی بی‌مورد.
* **قابلیت انتقال به سخت‌افزار شما:**
  * **روی Jetson Nano 4GB:** ماژول‌های `Global Min-Curvature (Offline)` + `MAP Controller` + `Spliner` + `LiDAR Clustering` کاملاً قابل اجرا هستند (`Tier A/B`)؛ فقط باید به جای Cartographer سنگین از `MIT Particle Filter (CDDT)` + `EKF` سبک استفاده کرد `[Engineering-Estimate]`.
  * **روی Jetson Orin Nano:** کل استک `ForzaETH/race_stack` قابل اجراست (`Tier A`) `[Engineering-Estimate]`.

---

## ۲. TU Wien (`Scuderia Segfault` / `TU fast TU furious`)

* **افتخارات تاییدشده:** مقام اول ۸امین GP (۲۰۲۰)، مقام اول ۹امین GP پراگ (IROS 2021)، مقام سوم ۱۰امین GP فیلادلفیا (ICRA 2022)، و مقام دوم ۱۱امین GP لندن (ICRA 2023) `[Verified-Paper]`.
* **ویژگی‌های استک:** تمرکز بسیار قوی بر استراتژی‌های دو-لایه ترکیبی (خط مسابقه بهینه + مانورهای واکنشی سریع در مواجهه با موانع/رقیب، و استفاده از ترکیب کنترلرهای هندسی/بهینه با کالیبراسیون دقیق پیست و آزمایش‌های پرسرعت میدانی).
* **درس کلیدی:** پایداری در تغییر شرایط پیست و پرهیز از شکست‌های تک‌نقطه‌ای (Single Point of Failure) رمز چند سال متوالی روی سکو ماندن این تیم بوده است `[Engineering-Estimate]`.

---

## ۳. UPenn (`UPenn Autonomous Racing` / mLab)

* **افتخارات تاییدشده:** مقام اول ۱۲امین GP سن‌آنتونیو (۲۰۲۳) با استراتژی نقشه‌برداری داده‌محور و خط مسابقه بهینه؛ و مقام اول **IV 2026 Detroit** با کنترلر **MPPI** `[Verified-Paper]`.
* **ابزارهای مرجع ارائه‌شده به جامعه:** `f1tenth/particle_filter` (به همراه `range_libc`)، `f1tenth/f1tenth_planning`، `f1tenth/f1tenth_coursekit` `[Verified-Repo]`.
* **درس کلیدی برای انتخاب برد:**
  * استک کلاسیک `Particle Filter + Raceline + Pure Pursuit/LQR` آن‌ها کاملاً روی **Jetson Nano 4GB** می‌چرخد (`Tier A/B`).
  * استک جدید **GPU-Accelerated MPPI** (و پروژه‌هایی مثل `opp_aware_mppi_f1tenth` که مستقیم روی **Jetson Orin Nano** تست شده) نیازمند توان GPU موازی و CUDA مدرن است که **فقط در صورت انتخاب Jetson Orin Nano** گزینه عملی تیم خواهد بود `[Verified-Repo]` `[Engineering-Estimate]`.

---

## ۴. TUM (TU Munich — `TUMFTM`)

* **نقش در اکوسیستم:** اگرچه تمرکز اصلی مسابقات تیم TUM روی خودروهای تمام‌سایز (Roborace و Indy Autonomous Challenge) بوده، اما ابزارهای متن‌باز آن‌ها ستون فقرات برنامه‌ریزی F1TENTH هستند `[Verified-Paper]` `[Verified-Repo]`:
  * `TUMFTM/global_racetrajectory_optimization` (استاندارد محاسبه Raceline)
  * `TUMFTM/GraphBasedLocalTrajectoryPlanner` (مبنای برنامه‌ریزی گراف چندلایه)
* **درس کلیدی:** محاسبه آفلاین Raceline با ابزارهای TUM تقریباً توسط تمام تیم‌های برتر F1TENTH (از جمله ForzaETH) استفاده می‌شود `[Verified-Repo]`.

---

## ۵. نقشه تطبیق سخت‌افزار تیم‌های واقعی با گزینه‌های تیم شما

| تیم / استک مرجع | سخت‌افزار اصلی مرجع | بخش قابل انتقال به Jetson Nano 4GB | بخش مناسب برای Jetson Orin Nano |
| :--- | :--- | :--- | :--- |
| **ForzaETH (`race_stack`)** | Intel NUC 10 (i7) / Xavier NX `[Verified-Paper]` | `MAP` + `Spliner` + `Min-Curvature` + `EKF` | کل استک + `Cartographer` + `Predictive Spliner` + Vision |
| **UPenn Classic** | Jetson TX2 / NX / Orin `[Verified-Repo]` | `range_libc PF (CDDT)` + `Pure Pursuit` + `Disparity Extender` | کل استک با نرخ 100 Hz |
| **UPenn / RoboRacer MPPI** | Jetson Orin Nano / NX `[Verified-Repo]` | **غیرقابل اجرا در نرخ مسابقه (`Tier C`)** | کل استک `MPPI` روی GPU (`Tier A`) |
| **TUM Toolchain** | Laptop (Offline) / NUC `[Verified-Repo]` | خروجی آفلاین `raceline.csv` (`Tier A`) | `raceline.csv` + حل‌گرهای محلی سریعتر |

---

## جمع‌بندی منابع این پرونده
* `ForzaETH/race_stack`: https://github.com/ForzaETH/race_stack `[Verified-Repo]`
* ForzaETH Paper (`arXiv:2403.11784`): https://arxiv.org/abs/2403.11784 `[Verified-Paper]`
* `TUMFTM/global_racetrajectory_optimization`: https://github.com/TUMFTM/global_racetrajectory_optimization `[Verified-Repo]`
* `TUMFTM/GraphBasedLocalTrajectoryPlanner`: https://github.com/TUMFTM/GraphBasedLocalTrajectoryPlanner `[Verified-Repo]`
* `cedrichld/opp_aware_mppi_f1tenth`: https://github.com/cedrichld/opp_aware_mppi_f1tenth `[Verified-Repo]`
* `f1tenth/particle_filter`: https://github.com/f1tenth/particle_filter `[Verified-Repo]`

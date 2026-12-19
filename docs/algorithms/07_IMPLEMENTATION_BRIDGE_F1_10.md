# ۰۷ — پل پیاده‌سازی در مخزن `/home/amir/F1-10` و واقعیت استقرار روی سخت‌افزار

این پرونده تمام یافته‌های پژوهشی پرونده‌های `01` تا `06` را مستقیماً به ساختار واقعی مخزن `/home/amir/F1-10` و دو سناریوی سخت‌افزاری (**Jetson Nano 4GB Maxwell** در برابر **Jetson Orin Nano**) متصل می‌کند.

---

## ۱. قرارداد Sim-to-Real در مخزن فعلی (`sim_2d` در برابر Webots 3D)

بررسی فایل‌های [README.md](file:///home/amir/F1-10/README.md)، [sim.yaml](file:///home/amir/F1-10/sim_2d/src/f1tenth_gym_ros/config/sim.yaml)، [ros2_f1tenth_bridge.py](file:///home/amir/F1-10/scripts/ros2_f1tenth_bridge.py) و [f1tenth_controller.py](file:///home/amir/F1-10/controllers/f1tenth_controller/f1tenth_controller.py) سه تفاوت معماری حیاتی را نشان می‌دهد که قبل از کدنویسی باید مدیریت شوند:

### ۱.۱ تفاوت مقیاس (Scale Mismatch)
| ویژگی | شبیه‌ساز 2D (`sim_2d`) و ربات واقعی ۱:۱۰ | شبیه‌ساز 3D Webots (`f1tenth_circuit.wbt`) | تاثیر بر الگوریتم |
| :--- | :--- | :--- | :--- |
| **مقیاس پیست و خودرو** | ۱:۱۰ (`wheelbase ≈ 0.33 m`، `width ≈ 0.31 m`) | ۱:۱ تمام‌سایز (پیست ۱.۵۵ کیلومتر، عرض ۶ متر، BMW X5) | پارامترهای `L_d`، شعاع حباب `FTG`، حاشیه `Disparity Extender` و اندازه خوشه رقیب متفاوت‌اند `[Verified-Repo]`. |
| **برد LiDAR** | `~10 m` (`Hokuyo UST-10LX`)، `1080` پرتو، `4.7 rad` | `30.0 m` (`Velodyne Puck`) | آستانه‌های عمق شکاف و `iTTC` نباید عدد ثابت متری باشند. |
| **حداکثر سرعت** | `~8–12 m/s` (معمولی مسابقه ۱:۱۰) | `MAX_SPEED_MPS = 30.0` (108 km/h) | تیونینگ دینامیکی سرعت و `MAP LUT` باید **فقط در `sim_2d` و روی ماشین واقعی** انجام شود. |

* **قانون مهندسی برای `/home/amir/F1-10`:**
  * از **`sim_2d` (`./run_simulation.sh --2d`)** برای توسعه و تیونینگ تمام الگوریتم‌های برنامه‌ریزی، مکان‌یابی، کنترل و Head-to-Head استفاده کنید.
  * از **3D Webots (`./run_simulation.sh --3d`)** عمدتاً برای تست الگوریتم‌های **بینایی ماشین (`/camera/image_raw`)** و تست منطقی ساختار ROS 2 استفاده کنید، و تمام پارامترهای هندسی الگوریتم‌ها را به صورت **بی‌بعد (Normalized)** بر اساس فاصله محوری $L$ و عرض خودرو $W$ در فایل کانفیگ تعریف کنید.

### ۱.۲ قرارداد تاپیک‌های ROS 2 و لایه آداپتور
| تاپیک استاندارد F1TENTH | وضعیت در `/home/amir/F1-10` | اقدام مورد نیاز |
| :--- | :--- | :--- |
| `/drive` (`AckermannDriveStamped`) | اینجا `/controller` نام دارد (و در `sim_2d` نیز `ego_drive_topic: 'controller'`) | گره‌های الگوریتم شما مستقیماً روی `/controller` خروجی بدهند یا یک Remapping ساده در Launch اضافه شود. |
| `/scan` (`LaserScan`) | موجود در هر دو شبیه‌ساز | سازگار (`1080` پرتو). |
| `/odom` (`Odometry`) | موجود در هر دو شبیه‌ساز | سازگار. |
| `/imu/data` (`sensor_msgs/Imu`) | **در `ros2_f1tenth_bridge.py` وجود ندارد** | برای تست `EKF` و `Cartographer` در Webots، باید خروجی `Gyro` و `InertialUnit` به `/imu/data` منتشر شود. |
| چندعاملی (`Head-to-Head`) | در `sim.yaml` مقدار `num_agent: 1` است | برای تست سبقت‌گیری در `sim_2d`، پارامتر `num_agent: 2` را فعال کنید تا `opp_racecar` ظاهر شود. |

---

## ۲. واقعیت استقرار روی دو سخت‌افزار هدف (Deployment Reality)

محیط توسعه فعلی روی لپ‌تاپ/سیستم شما **Ubuntu 24.04 + ROS 2 Jazzy + Python 3.12** است `[Verified-Repo]`. انتقال کد از این محیط به ربات فیزیکی بسته به برد انتخابی تیم کاملاً متفاوت است:

### سناریو A: اگر **Jetson Nano 4GB (نسل قدیم Maxwell)** انتخاب شود
* **محدودیت سخت‌افزاری:** ۴ هسته ARM Cortex-A57، رم ۴ گیگابایت مشترک (حدود 2.5–3 GB قابل استفاده)، GPU 128-core Maxwell بدون Tensor Cores `[Engineering-Estimate]`.
* **تله نرم‌افزاری (OS/ROS Cliff):** پشتیبانی رسمی NVIDIA برای Jetson Nano 4GB روی **JetPack 4.6.x (L4T 32.7، Ubuntu 18.04، Kernel 4.9، CUDA 10.2، Python 3.6)** متوقف شده است. **ROS 2 Jazzy** روی Ubuntu 18.04 / Kernel 4.9 نصب بومی نمی‌شود و کانتینرهای جدید Ubuntu 24.04 روی کرنل 4.9 با خطاهای `glibc`/syscall روبرو می‌شوند `[Engineering-Estimate]`.
* **راهکار معماری برای تیم (در صورت انتخاب Nano 4GB):**
  1. **جداسازی هسته الگوریتم (Pure C++17 Core):** منطق اصلی الگوریتم‌ها (Particle Filter، Spliner، MAP، AEB) را در کتابخانه مستقل C++17 (مشابه ساختار `core_algorithms/` در همین ریپو) بنویسید تا به نسخه ROS وابسته نباشد.
  2. **لایه میان‌افزار روی Nano:** روی Nano 4GB از **ROS 1 Noetic** (بومی/کانتینر پایدار روی JetPack 4.6) یا **ROS 2 Foxy/Humble Docker** سازگار با L4T 32.7 استفاده کنید و از کدهای وابسته به ویژگی‌های اختصاصی Python 3.12 / Jazzy در هسته الگوریتم پرهیز کنید.
  3. **اجتناب از گلوگاه Python GIL:** هر گره با نرخ ≥ 40 Hz (مثل `Particle Filter`، `Disparity Extender` یا `MAP`) را به صورت `C++` یا `NumPy` وکتوریزه بنویسید.

### سناریو B: اگر **Jetson Orin Nano (4GB/8GB)** انتخاب شود
* **توانایی سخت‌افزاری:** ۶ هسته ARM Cortex-A78AE، GPU معماری Ampere با Tensor Cores، پشتیبانی از **JetPack 6 (Ubuntu 22.04+)** `[Engineering-Estimate]`.
* **هم‌راستایی با ریپو:** اجرای مستقیم کانتینر یا بیلد **ROS 2 Humble / Jazzy** بدون مشکل کرنل 4.9، و امکان اجرای **MPPI (مثل `opp_aware_mppi_f1tenth`)** و شبکه‌های عصبی TensorRT در کنار استک کامل `ForzaETH`.

---

## ۳. نقشه راه پیاده‌سازی مرحله‌به‌مرحله در `/home/amir/F1-10`

```mermaid
flowchart LR
    M1["Phase 1: Safety & Mapless (FTG + Disparity Extender + AEB)"] --> M2["Phase 2: Time-Trial (SLAM + range_libc PF + TUM Min-Curvature + PP/MAP)"]
    M2 --> M3["Phase 3: Obstacles & Head-to-Head (num_agent=2 + Clustering/EKF + Spliner)"]
```

### گام ۱ — پایه ایمن و بدون نقشه (پوشش هر ۳ بخش به صورت پایه)
1. پیاده‌سازی نود `aeb_safety_node` (با فرمول `iTTC` قوسی بر اساس زاویه فرمان) متصل به `processing_nodes/mux_node.cpp` روی `/controller`.
2. پیاده‌سازی **Disparity Extender** (و حالت fallback به **Follow-the-Gap**) با پارامترهای نرمال‌شده بر اساس عرض ربات (`car_width`) در `sim_2d`.
3. تایید عملکرد بدون برخورد روی نقشه‌های `berlin`، `levine` و `redbull_ring` در `sim_2d`.

### گام ۲ — استک قهرمانی Time-Trial (انفرادی سرعت)
1. تولید نقشه با `SLAM Toolbox` روی دور آرام در `sim_2d` (و تست `f1tenth/particle_filter` با `range_libc` حالت `cddt`).
2. اجرای آفلاین `TUMFTM/global_racetrajectory_optimization` (`Minimum-Curvature`) روی نقشه برای تولید `raceline.csv`.
3. پیاده‌سازی **Adaptive Pure Pursuit** و سپس ارتقا به **MAP (با جدول LUT تایر)** برای کنترل پرسرعت.

### گام ۳ — مانع و سبقت‌گیری Head-to-Head
1. تغییر `num_agent: 2` در [sim.yaml](file:///home/amir/F1-10/sim_2d/src/f1tenth_gym_ros/config/sim.yaml) برای تست دو خودرو همزمان.
2. پیاده‌سازی ماژول تشخیص مانع/رقیب (**Map Masking + DBSCAN Clustering + Kalman Filter**).
3. پیاده‌سازی **ForzaETH Spliner** (در مختصات Frenet) برای تولید مسیر سبقت نرم و بازگشت به Raceline، تحت نظارت لایه ایمنی `AEB`.

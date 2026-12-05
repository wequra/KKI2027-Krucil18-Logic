## Arsitektur Dual-Repository ASV KKI 2027 (Kru 18 Dagozilla)

| Repository | Cakupan | Tautan |
| :--- | :--- | :--- |
| **Onboard Logic & CV (Repo Ini)** | ROS 2 / MAVROS (`asv_fsm`) & Model Computer Vision (`cv/`) | `<link-repo-logic>` |
| **Web Monitoring GCS** | Front-End React Dashboard & Back-End FastAPI (`backend/`) | `<link-repo-web>` |

---

# KKI2027-Krucil18-Logic — ASV Dagozilla C++17 FSM Stack

Repositori logika misi & Finite State Machine (FSM) berbasis **C++17** untuk **ASV Dagozilla — KKI 2027**.

---

## 1. Pemetaan Hardware dari Wiring Diagram (`docs/Wiring_Bergambar_ASV_2027.jpg.jpeg`)

Seluruh sensor health, safety guard, dan aktuator pada FSM ini disesuaikan langsung dengan skematik elektrikal **ASV 2027 (v6)**:

| Subsistem | Perangkat di Wiring | Peran pada FSM C++ |
| :--- | :--- | :--- |
| **1. Processing** | **Jetson Orin Nano Super 8GB** + **Pixhawk 6C** (ArduRover, UART $\leftrightarrow$ TELEM2) | Menjalankan `asv_fsm_node` @ 20 Hz & memantau `fcu_connected` / `fcu_armed`. |
| **2. Vision** | **OAK-D Lite** (USB 3.0, stereo depth — buoy & docking) + **Logitech C270** (USB 2.0 — underwater) | `BuoyGateFsm` & `SubMissionFsm(DOCKING)` memprioritaskan **stereo depth metrik (`depth_m`)** dari OAK-D Lite dengan fallback ke radius/width piksel 2D. |
| **3. GPS, RTK & Navigasi** | **H-RTK F9P Rover Lite** (GPS1) + **Holybro M10 GPS** (GPS2, kompas utama; kompas internal Pixhawk OFF) | Heading kompas M10 dipakai untuk manuver belok 90° Gate 3/7 & watchdog `COMPASS_LOST`. |
| **4. Propulsi** | **2× BlueRobotics T200** + **2× ESC Basic 30A** (`I/O PWM 1` = Kiri, `I/O PWM 2` = Kanan) | `CommandMux::mixDifferentialThrust()` mengubah `(linear_x, angular_z)` REP-103 ke PWM differential thrust dengan kompensasi deadband ESC. |
| **5. Power & Safety** | **LiPo Zeee 4S 9000mAh** + **PM06 V2** (sensor V/I), **MCB DC 50A**, **E-stop XA2** (`FMU PWM 1`), **FlySky FS-i6X / FS-iA6B** (`SwA` E-stop, `SwC` mode) | `MissionFsm` memicu `FAILSAFE` jika `estop_active`, `rc_link_ok == false`, atau tegangan 4S `< 13.6 V` (`3.4 V/sel`). |
| **7. Cooling & Indikator** | **Kipas + DS18B20** (GPIO Jetson) + **NeoPixel** (`FMU PWM 5`) | `MissionFsm` memantau suhu drybox (`> 65 °C` $\to$ `FAILSAFE`) dan mengeluarkan `LedStatus` untuk NeoPixel. |

---

## 2. Arsitektur Modular FSM C++17

```text
KKI2027-Krucil18-Logic/
├── include/asv_fsm/
│   ├── types.hpp                # Enum state, HardwareStatus (wiring v6), FsmConfig, helper kompas
│   ├── mission_fsm.hpp          # FSM Level-1 (IDLE, PRECHECK, 4 fase aktif, PAUSED, FAILSAFE, run_id)
│   ├── buoy_gate_fsm.hpp        # FSM Level-2A (STANDBY ter-gate, stereo depth, BLIND_CORNERING_ARC + Preemption)
│   ├── sub_mission_fsm.hpp      # FSM Level-2B (Underwater C270, Surface OAK-D, Docking ber-timeout)
│   ├── command_mux.hpp          # Safety Arbiter (neutral handoff, timeout, deadman, T200 differential mixer)
│   └── asv_fsm_coordinator.hpp  # Pengikat seluruh lapisan FSM dalam satu loop deterministik step(dt, t, hw)
├── src/                         # Implementasi pure C++17 (nol dependensi ROS)
├── ros2/asv_fsm_node.cpp        # Wrapper node ROS 2 Jazzy + MAVROS RC Override (Ch1/Ch2 T200)
├── config/asv_fsm_params.yaml   # Konfigurasi parameter ROS 2
├── tests/test_asv_fsm.cpp       # Unit & integration test (6 skenario menyeluruh)
├── CMakeLists.txt               # Hybrid build: standalone C++17 (desktop) & colcon (ROS 2 Jetson)
└── package.xml                  # Manifest ROS 2 ament_cmake
```

### Perbaikan Utama Dibanding FSM KKI 2026
1. **State `STANDBY` Ter-gate pada `BuoyGateFsm`:** Tidak akan pernah menghitung gate saat misi masih `IDLE` atau `PAUSED`.
2. **Sinkronisasi `run_id`:** Saat `/asv/start_mission` atau penalti `> 5` mereset misi, `run_id` naik dan otomatis mereset `gate_count`, lock, serta `retired_gates` di Level-2.
3. **`PRECHECK` & `FAILSAFE` Terpisah:** Memvalidasi OAK-D Lite, Pixhawk 6C, kompas M10, baterai 4S, suhu DS18B20, dan E-stop sebelum/selama misi.
4. **Stereo Depth OAK-D Lite + Anti-Oklusi Ombak:** Transisi `APPROACHING -> PASSING` dan `DOCKING` memakai jarak metrik stereo (`depth_m`), serta `PASSING` mensyaratkan durasi/jarak tempuh minimum (`min_passing_duration_s`).
5. **`BLIND_CORNERING_ARC` + *Visual Preemption*:** Di tikungan Gate 3 & 7, begitu Gate 4/8 terlihat 2 frame, kapal langsung menginterupsi belokan buta dan masuk `APPROACHING`.
6. **Timeout pada `DOCKING` & T200 Differential Mixer:** Tidak lagi diam selamanya saat target docking hilang, dan langsung memetakan gerak ke 2 thruster T200 (I/O PWM 1 & 2).

---

## 3. Cara Build & Menjalankan Test

### A. Standalone C++17 (Windows / Linux — Tanpa ROS 2)
```bash
cmake -S . -B build -G "MinGW Makefiles"   # atau hilangkan -G di Linux
cmake --build build
ctest --test-dir build --output-on-failure
```

### B. Sebagai Package ROS 2 Jazzy di Jetson Orin Nano
```bash
colcon build --symlink-install --packages-select asv_fsm
source install/setup.bash
ros2 run asv_fsm asv_fsm_node --ros-args --params-file config/asv_fsm_params.yaml
```

---

## 4. Catatan Status Integrasi & Hal yang Perlu Diselaraskan

- **Verifikasi Build ROS 2:** Library inti `asv_fsm_core` dan 6 unit test (`tests/test_asv_fsm.cpp`) sudah terverifikasi lulus pada build standalone C++17 (`-Wall -Wextra -Wpedantic -Werror`). Wrapper ROS 2 (`ros2/asv_fsm_node.cpp`) belum diuji `colcon build` dan perlu diverifikasi langsung di Docker ROS 2 Jazzy atau Jetson Orin Nano.
- **Integrasi Modul Persepsi:** Subscription untuk `onGateObservation()` (OAK-D Lite) serta `onUnderwaterTarget()` / `onSurfaceTarget()` / `onDockingTarget()` di `ros2/asv_fsm_node.cpp` belum dihubungkan karena menunggu kontrak pesan final dari modul visi.
- **Perhatian Mapping RC Override sebelum Uji Air:** Saat ini `ros2/asv_fsm_node.cpp` mengirim `left_pwm` dan `right_pwm` ke `rc.channels[0]` dan `rc.channels[1]`. Sebelum uji propulsi di Pixhawk 6C, selaraskan dengan konfigurasi ArduRover:
  - Jika Pixhawk memakai mixer bawaan ArduRover (`SERVO1=ThrottleLeft`, `SERVO2=ThrottleRight`), maka `/mavros/rc/override` harus mengirim **Steering (Ch 1)** dan **Throttle (Ch 3)** (atau gunakan setpoint velocity `/mavros/setpoint_velocity/cmd_vel_unstamped`).
  - Pengiriman `left_pwm`/`right_pwm` langsung hanya valid jika channel Pixhawk dikonfigurasi dalam mode *RC pass-through*.
- **Metadata Package:** Email maintainer di `package.xml` (`programming@dagozilla.id`) masih berupa placeholder dan dapat diganti dengan kontak PIC tim.

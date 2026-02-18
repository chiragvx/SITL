This **PRD for SITL (Software In The Loop) Validation** serves as the "Digital Twin" testing phase. Before a single propeller spins in the real world, the guidance logic must prove it can handle the physics, latency, and geometry of 3D flight in a simulated environment.

---

# PRD: NightHawk SITL Validation Suite (Phase 1)

**Version:** 1.0 (SITL Focus)

**Objective:** Validate the **IBVS-Lite** (Image-Based Visual Servoing) logic and **Deterministic Tracking** stability in a risk-free 3D physics environment.

---

## 1. Simulation Environment Specification

To ensure "Military-Grade" accuracy, the SITL must replicate real-world constraints, not just ideal conditions.

* **Flight Stack:** ArduPilot (Copter-4.5+) running in SITL mode.
* **Physics Engine:** **Gazebo Garden** or **AirSim**.
* **Vehicles:** * **Master:** Standard Quadcopter (Iris/X500) with a high-contrast visual texture (e.g., bright orange/black pattern).
* **Follower:** Same frame, equipped with a simulated **Gimbal-less Forward-Facing Camera**.


* **Virtual Camera:** * Resolution:  @ 30 FPS.
* FOV:  Horizontal.
* Output: RTSP or UDP stream to the Browser GCS.



---

## 2. Functional Requirements for Validation

### 2.1 Virtual Telemetry & Video Bridge

* **REQ-SIM-01:** The SITL must provide a MAVLink stream via UDP (Port 14550) to the Browser GCS.
* **REQ-SIM-02:** The physics engine must stream video frames with an **injected latency of 150ms** to simulate real-world WebRTC/Processing lag.

### 2.2 Deterministic Tracker Verification

* **REQ-SIM-03 (ROI Initializer):** The user must be able to draw a box around the Master drone in the Gazebo-rendered video feed.
* **REQ-SIM-04 (CSRT Stability):** The tracker must maintain a lock as the Master drone performs a "Zig-Zag" maneuver at .

### 2.3 IBVS-Lite Math Validation (2D  3D)

* **REQ-SIM-05 (Range Estimation):** Using the known Master drone width (), the system must calculate distance ().
* *Pass Criteria:* Calculated  must be within  of the ground-truth distance provided by the simulation physics.


* **REQ-SIM-06 (Attitude Compensation):** As the Follower drone tilts forward (pitch) to accelerate, the guidance logic must offset the pixel coordinates to keep the Master drone centered, preventing "Control Looping."

---

## 3. The SITL Control Pipeline

| Step | Action | Logic |
| --- | --- | --- |
| **1. Capture** | Stream frame from Gazebo | H.264 / RTSP |
| **2. Track** | OpenCV.js (CSRT) | Extract  pixel center |
| **3. Estimate** | Kalman Filter | Predict  state @ 30Hz |
| **4. Transform** | IBVS Math | Convert Pixels  Camera Velocity () |
| **5. Rotate** | Quaternion Rotation |  using Sim Telemetry |
| **6. Command** | MAVLink Injection | `SET_POSITION_TARGET_LOCAL_NED` |

---

## 4. Test Battery (The "Stress Tests")

The system is not "validated" until it passes these four deterministic tests:

### Test T1: The "Occlusion Tunnel"

* **Setup:** Master drone flies behind a virtual wall/tree for  seconds.
* **Requirement:** Follower must not deviate from its course. The Kalman Filter must "drive" the drone through the occlusion.
* **Pass Criteria:** Follower re-acquires Master within  of visual re-emergence.

### Test T2: The "Jello & Noise" Injection

* **Setup:** Software-inject  of random "jitter" into the tracker output.
* **Requirement:** The PID loop must dampen this noise.
* **Pass Criteria:** Physical drone movement must remain smooth; no visible motor oscillation.

### Test T3: High-Speed Breakaway

* **Setup:** Master drone accelerates from  to  (approx ).
* **Requirement:** Follower must maintain a distance of .
* **Pass Criteria:** Follower matches speed within  seconds without "Toilet-Bowling."

### Test T4: Night Vision Shader

* **Setup:** Apply a "Thermal Shader" to the Gazebo output (Black background, White Master).
* **Requirement:** Enable CLAHE + Threshold pre-processing.
* **Pass Criteria:** Deterministic CSRT tracker maintains lock with zero color data.

---

## 5. Success Metrics for Hardware Readiness

Before moving to the physical drone, the SITL results must meet these thresholds:

1. **Tracking Persistence:**  lock-on time during a -minute flight.
2. **CPU Utilization:** JavaScript/WASM loop must stay under  of a single core on the GCS laptop.
3. **Command Frequency:** MAVLink velocity updates must be sent at a consistent .

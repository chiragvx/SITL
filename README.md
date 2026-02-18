# NightHawk GCS - SITL Validation Suite

A Browser-based Ground Control Station (GCS) for Software In The Loop (SITL) validation of drone guidance and tracking algorithms.

## Overview

NightHawk GCS provides a high-performance, real-time interface for tracking and following aircraft using classical computer vision techniques (OpenCV.js). It is specifically designed for SITL environments (ArduPilot/Gazebo) to validate **IBVS-Lite** (Image-Based Visual Servoing) logic.

## Key Features

- **Geometric Intelligence**: Track aircraft shapes using Symmetry Analysis and Hu Moment matching (Non-AI).
- **MOG2 Background Subtraction**: Isolate moving targets from cluttered static backgrounds (e.g., in a domestic room or white-wall hangar).
- **Anti-Hand Filters**: Classical HSV-based skin rejection to prevent locking onto human presence.
- **IBVS-Lite Follow Mode**: Real-time velocity corrections based on visual error.
- **Kalman Filtering**: Robust state estimation and occlusion handling.

## Tech Stack

- **Frontend**: Vanilla HTML/JS, CSS
- **Vision Engine**: OpenCV.js (WASM)
- **Communications**: MAVLink over WebSockets (via Bridge)

## Getting Started

1. **Install Dependencies**:
   ```bash
   npm install
   ```

2. **Run the GCS**:
   ```bash
   npm run dev
   ```

3. **Run the MAVLink Bridge**:
   (Requires a running SITL instance on UDP 14550)
   ```bash
   npm run bridge
   ```

## Development

- `main.js`: Core GCS logic, vision processing, and PID control.
- `bridge.js`: WebSocket-to-UDP MAVLink bridge.
- `index.html`: Tactical HUD and UI controls.
- `PRD.md`: Detailed technical requirements and validation plan.

## Controls

- **[X]**: Clear Lock
- **[B]**: Toggle MOG2 Background Subtraction
- **[R]**: Reset MOG2 Learning Model
- **[S]**: Electronic Spectral Saliency (Legacy)
- **[M]**: Binary Mask Diagnostics (Legacy)

## License

MIT

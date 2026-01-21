# 🚀 Advanced Motion Profile Generator

> **Precision Motion Control Simulation with S-Curve Jerk Limiting and Real-time Visualization.**

![Velocity Profile](profile_plot.png)

## 🌟 Overview

Refactoring a simple trapezoidal generator into a **professional-grade motion profiling engine**, this project simulates realistic motor behaviors for robotics and CNC applications. It goes beyond basic physics by implementing **Jerk-Limited S-Curves**, ensuring your simulated motors move with silky-smooth precision, reducing wear and vibration.

Key features include:
- **🏎️ Dual Profiles**: Choose between standard **Trapezoidal** (fast) and **S-Curve** (smooth) profiles.
- **📈 Rich Visualization**: 
  - **Terminal ASCII Art**: Instant feedback directly in your CLI.
  - **High-Res Plotting**: Python-based generation of Velocity, Acceleration, and Position charts.
- **🐍 Python & C++**: Includes a high-performance C++ implementation (WIP) and a fully functional Python simulation.
- **💾 Data Export**: Automatically exports precise kinematic data to CSV for analysis.

## 🛠️ Getting Started

### Prerequisites
- **Python 3.x**
- **Matplotlib** (for plotting):
  ```bash
  pip install matplotlib
  ```

### ⚡ Quick Start (Python)

The easiest way to run the simulation and see the results immediately:

```bash
python3 motion_profile.py
```

This will:
1. Run the **S-Curve simulation**.
2. Print an **ASCII velocity graph** to your terminal.
3. Save detailed data to `profile_output.csv`.
4. Generate a high-resolution graph image: `profile_plot.png`.

### 🖥️ Native C++ Version

If you have a working C++ development environment:

```bash
clang++ -std=c++17 main.cpp -o motion_profile
./motion_profile
```
*Follow the on-screen menu to select your profile type.*

## 📊 Features in Detail

### S-Curve Profiling
Standard trapezoidal moves have infinite jerk (instant acceleration change), which causes machine vibration. This project implements **7-segment S-Curve profiling**, ramping acceleration linearly to limit jerk. This results in:
- Smoother motion
- Less mechanical stress
- Higher precision settling

### Visualization
Don't fly blind! 
- **ASCII**: Quick validation of profile shape.
- **Matplotlib**: Detailed inspection of acceleration ramps and cruise phases.

## 📂 Project Structure

- `motion_profile.py`: **Recommended**. All-in-one simulator and plotter.
- `main.cpp`: Core C++ logic layer (requires valid build env).
- `plot_profile.py`: Standalone plotter for CSV data.
- `profile_output.csv`: Raw kinematic data points.

---
*Created with ❤️ by the Antigravity Agent.*

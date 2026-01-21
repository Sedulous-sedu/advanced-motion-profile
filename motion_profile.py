
import math
import csv
import sys
import os
import matplotlib.pyplot as plt

# ==========================================
# Constants & Defaults
# ==========================================
DEFAULT_TARGET = 1000.0
DEFAULT_MAX_V = 1000.0
DEFAULT_ACC = 2000.0
DEFAULT_DEC = 2000.0
DEFAULT_JERK = 10000.0

# ==========================================
# Data Structures
# ==========================================
class MotorState:
    def __init__(self, step, time, pos, vel, acc, phase):
        self.step = step
        self.time = time
        self.pos = pos
        self.vel = vel
        self.acc = acc
        self.phase = phase
        self.delay = 1e6 / vel if vel > 0 else 1e6

# ==========================================
# Motion Profiles
# ==========================================
class MotionProfile:
    def __init__(self):
        self.trajectory = []

    def configure(self, target, max_v, acc, dec, jerk):
        self.target = float(target)
        self.max_v = float(max_v)
        self.acc = float(acc)
        self.dec = float(dec)
        self.jerk = float(jerk)

    def generate(self):
        raise NotImplementedError

class TrapezoidalProfile(MotionProfile):
    def generate(self):
        self.trajectory = []
        
        # 1. Distances
        s_acc = (self.max_v**2) / (2 * self.acc)
        s_dec = (self.max_v**2) / (2 * self.dec)
        
        actual_acc_s = 0.0
        actual_dec_s = 0.0
        actual_const_s = 0.0
        peak_v = 0.0

        if s_acc + s_dec <= self.target:
            actual_acc_s = s_acc
            actual_dec_s = s_dec
            actual_const_s = self.target - s_acc - s_dec
            peak_v = self.max_v
        else:
            actual_acc_s = (self.dec * self.target) / (self.acc + self.dec)
            actual_dec_s = self.target - actual_acc_s
            peak_v = math.sqrt(2 * self.acc * actual_acc_s)
        
        current_time = 0.0
        total_steps = int(round(self.target))
        
        for i in range(1, total_steps + 1):
            d = float(i)
            v = 0.0
            a = 0.0
            phase = "IDLE"
            
            if d <= actual_acc_s:
                phase = "ACCEL"
                a = self.acc
                v = math.sqrt(2 * self.acc * d)
            elif d <= actual_acc_s + actual_const_s:
                phase = "CONST"
                a = 0
                v = peak_v
            else:
                phase = "DECEL"
                a = -self.dec
                s_rem = self.target - d
                if s_rem < 0: s_rem = 0
                v = math.sqrt(2 * self.dec * s_rem)
            
            if v > peak_v: v = peak_v
            if v < 20.0: v = 20.0 # Min start velocity
            
            current_time += (1.0 / v)
            
            self.trajectory.append(MotorState(i, current_time, d, v, a, phase))

class SCurveProfile(MotionProfile):
    def generate(self):
        self.trajectory = []
        
        # S-Curve simulation
        dt = 0.0001
        t = 0.0
        p = 0.0
        v = 0.0
        a = 0.0
        
        step_count = 0
        next_step_threshold = 1.0
        current_jerk = 0.0
        
        # Heuristic stop logic
        while p < self.target and t < 100.0:
            dist_rem = self.target - p
            if dist_rem <= 0: break
            
            # Braking Threshold
            # Distance needed to stop = v^2 / (2 dec) + buffer
            # Buffer for jerk ramp: v * (dec/jerk)
            stop_threshold = (v**2) / (2.0 * self.dec) + v * (self.dec / self.jerk)
            
            phase = "IDLE"
            
            if dist_rem <= stop_threshold:
                phase = "DECEL"
                # Deceleration logic
                if a > -self.dec:
                    current_jerk = -self.jerk 
                else:
                    current_jerk = 0
                
                # Ramp out
                if v < (self.dec**2 / self.jerk):
                    current_jerk = self.jerk
            else:
                phase = "ACCEL"
                if v < self.max_v:
                    if a < self.acc:
                        current_jerk = self.jerk
                    else:
                        current_jerk = 0
                        a = self.acc
                    
                    # Approaching Max V
                    v_potential = v + (a**2)/(2 * self.jerk)
                    if v_potential >= self.max_v:
                        current_jerk = -self.jerk
                else:
                    phase = "CONST"
                    current_jerk = 0
                    if a > 0: current_jerk = -self.jerk
                    elif a < 0: current_jerk = self.jerk
                    else: a = 0
            
            # Integrate
            a += current_jerk * dt
            
            # Safety clamp for constant phase overshoot
            if phase == "CONST" and v > self.max_v * 1.01:
                a = -self.dec
            
            v += a * dt
            if v < 0: v = 0; a = 0
            
            p += v * dt
            t += dt
            
            if p >= next_step_threshold:
                step_count += 1
                valid_v = max(v, 1.0)
                self.trajectory.append(MotorState(step_count, t, p, valid_v, a, phase))
                next_step_threshold += 1.0

# ==========================================
# Main
# ==========================================
def main():
    print("=== Python Motion Profile Simulator ===")
    
    # Defaults
    steps = DEFAULT_TARGET
    max_v = DEFAULT_MAX_V
    acc = DEFAULT_ACC
    dec = DEFAULT_DEC
    jerk = DEFAULT_JERK

    # Simple arg parse or prompt?
    # Let's run S-Curve by default as it's the "Heavy improvement"
    print(f"Running S-Curve Profile: {steps} steps, MaxV={max_v}, Acc={acc}, Jerk={jerk}")
    
    profile = SCurveProfile()
    profile.configure(steps, max_v, acc, dec, jerk)
    profile.generate()
    
    traj = profile.trajectory
    print(f"Generated {len(traj)} steps. Total time: {traj[-1].time:.4f}s")
    
    # ASCII Plot
    print("\n--- Velocity Profile ---")
    width = 60
    height = 10
    max_val = max(s.vel for s in traj)
    
    samples = []
    ratio = len(traj) / width
    for i in range(width):
        idx = int(i * ratio)
        if idx >= len(traj): idx = len(traj) - 1
        samples.append(traj[idx].vel)
        
    for r in range(height - 1, -1, -1):
        line = f"{max_val * r / (height-1):6.0f} |"
        for val in samples:
            grid_r = int((val/max_val) * (height-1))
            char = "*" if grid_r == r else " "
            if grid_r > r and r >= 0: char = "|" # fill
            if grid_r == r: char = "*"
            line += char
        print(line)
    
    # Save CSV
    with open("profile_output.csv", "w", newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["Step","Time(s)","Position","Velocity","Acceleration","Phase","Delay(us)"])
        for s in traj:
            writer.writerow([s.step, s.time, s.pos, s.vel, s.acc, s.phase, s.delay])
    print("\nSaved profile_output.csv")
    
    # Plot
    try:
        times = [s.time for s in traj]
        vels = [s.vel for s in traj]
        accs = [s.acc for s in traj]
        if len(times) > 0:
            fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 8), sharex=True)
            ax1.plot(times, vels, 'b-')
            ax1.set_ylabel('Velocity')
            ax1.set_title('S-Curve Profile')
            ax1.grid(True)
            
            ax2.plot(times, accs, 'r-')
            ax2.set_ylabel('Acceleration')
            ax2.set_xlabel('Time (s)')
            ax2.grid(True)
            
            plt.savefig('profile_plot.png')
            print("Saved profile_plot.png")
    except Exception as e:
        print(f"Plotting failed: {e}")

if __name__ == "__main__":
    main()

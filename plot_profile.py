
import matplotlib.pyplot as plt
import csv
import sys
import os

def plot_profile(filename="profile_output.csv"):
    if not os.path.exists(filename):
        print(f"Error: {filename} not found. Run the C++ program first.")
        return

    steps = []
    times = []
    positions = []
    velocities = []
    accelerations = []
    
    try:
        with open(filename, 'r') as csvfile:
            reader = csv.DictReader(csvfile)
            for row in reader:
                steps.append(int(row['Step']))
                times.append(float(row['Time(s)']))
                positions.append(float(row['Position']))
                velocities.append(float(row['Velocity']))
                accelerations.append(float(row['Acceleration']))
    except Exception as e:
        print(f"Error reading CSV: {e}")
        return

    if not steps:
        print("No data found in CSV.")
        return

    # Create plots
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 12), sharex=True)
    
    # velocity
    ax1.plot(times, velocities, 'b-', label='Velocity')
    ax1.set_ylabel('Velocity (steps/s)')
    ax1.set_title('Motion Profile Analysis')
    ax1.grid(True)
    ax1.legend()
    
    # Acceleration
    ax2.plot(times, accelerations, 'r-', label='Acceleration')
    ax2.set_ylabel('Acceleration (steps/s^2)')
    ax2.grid(True)
    ax2.legend()
    
    # Position
    ax3.plot(times, positions, 'g-', label='Position')
    ax3.set_ylabel('Position (steps)')
    ax3.set_xlabel('Time (s)')
    ax3.grid(True)
    ax3.legend()
    
    plt.tight_layout()
    output_img = "profile_plot.png"
    plt.savefig(output_img)
    print(f"Plot saved to {output_img}")
    
    # clear plots to free memory
    plt.close(fig)

if __name__ == "__main__":
    if len(sys.argv) > 1:
        plot_profile(sys.argv[1])
    else:
        plot_profile()

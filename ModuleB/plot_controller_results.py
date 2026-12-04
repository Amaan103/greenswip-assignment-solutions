import os
import pandas as pd
import matplotlib.pyplot as plt

# Get the script directory
script_dir = os.path.dirname(os.path.abspath(__file__))

# Set evidence directory
evidence_dir = os.path.join(
    script_dir,
    "evidence",
    "control_experiment"
)

# Set CSV path
csv_path = os.path.join(
    evidence_dir,
    "controller_log.csv"
)

# Check whether the CSV exists
if not os.path.exists(csv_path):
    raise FileNotFoundError(
        f"Controller log not found: {csv_path}"
    )

# Load controller data
df = pd.read_csv(csv_path)

if df.empty:
    raise ValueError("Controller log is empty.")

frames = df["frame"]

# Plot normalized error
plt.figure(figsize=(10, 5))
plt.plot(frames, df["normalized_error"], label="Normalized Error")
plt.axhline(0, linestyle="--", label="Image Center")
plt.xlabel("Frame")
plt.ylabel("Normalized Error")
plt.title("Normalized Error vs Frame")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(
    os.path.join(evidence_dir, "normalized_error_vs_frame.png"),
    dpi=300
)
plt.close()

# Plot angular velocity
plt.figure(figsize=(10, 5))
plt.plot(frames, df["angular_velocity"], label="Angular Velocity")
plt.axhline(0, linestyle="--")
plt.xlabel("Frame")
plt.ylabel("Angular Velocity (rad/s)")
plt.title("Angular Velocity vs Frame")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(
    os.path.join(evidence_dir, "angular_velocity_vs_frame.png"),
    dpi=300
)
plt.close()

# Plot linear velocity
plt.figure(figsize=(10, 5))
plt.plot(frames, df["linear_velocity"], label="Linear Velocity")
plt.xlabel("Frame")
plt.ylabel("Linear Velocity (m/s)")
plt.title("Linear Velocity vs Frame")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(
    os.path.join(evidence_dir, "linear_velocity_vs_frame.png"),
    dpi=300
)
plt.close()

print("All three plots generated successfully.")
print(f"Plots saved in: {evidence_dir}")

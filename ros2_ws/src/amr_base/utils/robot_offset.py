import math

ax_avg = -2683.85
ay_avg = -485.27
az_avg = 16534.35

# Pitch (rotation around Y - forward/backward lean)
pitch = math.atan2(-ax_avg, math.sqrt(ay_avg**2 + az_avg**2))

# Roll (rotation around X - left/right lean)
roll = math.atan2(ay_avg, az_avg)

print(f"Pitch (RPY y): {pitch:.4f} rad")
print(f"Roll (RPY x): {roll:.4f} rad")

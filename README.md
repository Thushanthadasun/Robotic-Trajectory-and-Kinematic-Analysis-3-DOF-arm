# Robotic-Trajectory-and-Kinematic-Analysis-3-DOF-arm

🎯 What This Project Does:
I designed a 3-degree-of-freedom (3-DOF) robotic manipulator that tracks a perfect circular path in 3D space. The robot smoothly follows a 40cm radius circle while I monitor every joint's position and velocity in real-time.
Robot Specifications:

Base Height (L₁): 1.0 meter
Upper Arm (L₂): 0.5 meter
Forearm (L₃): 0.5 meter
Total Reach: ~2.0 meters


🧮 The Mathematical Theory Behind It:
1. Forward Kinematics - "Where is the robot's hand?"
Think of it like this: If I know how much each joint has rotated, where will the end of the robot arm be?
I used the Denavit-Hartenberg (D-H) convention - a standard method in robotics to mathematically describe robot geometry.
The equations:
x = L₂·cos(θ₂)·cos(θ₁) + L₃·cos(θ₂ + θ₃)·cos(θ₁)
y = L₂·cos(θ₂)·sin(θ₁) + L₃·cos(θ₂ + θ₃)·sin(θ₁)
z = L₁ + L₂·sin(θ₂) + L₃·sin(θ₂ + θ₃)
Where θ₁, θ₂, θ₃ are the three joint angles.
This is like solving: "If my shoulder rotates 30°, my elbow bends 45°, and my base turns 60°, where does my hand end up?"

2. Inverse Kinematics - "How should joints move to reach a point?"
This is the harder problem: If I want the robot's hand at position (x, y, z), what angles should each joint be?
My approach:
Step 1 - Base Rotation (θ₁):
θ₁ = atan2(y, x)
This simply points the arm toward the target in the XY plane.
Step 2 - Elbow Angle (θ₃):
I used the Law of Cosines (remember high school geometry?):
D = (r² + z'² - L₂² - L₃²) / (2·L₂·L₃)
θ₃ = atan2(√(1 - D²), D)
This calculates how much the elbow needs to bend to reach the distance.
Step 3 - Shoulder Angle (θ₂):
θ₂ = atan2(z', r) - atan2(L₃·sin(θ₃), L₂ + L₃·cos(θ₃))
This adjusts the shoulder to account for the elbow's position.
Important Check:
The target is only reachable if: |D| ≤ 1
If D > 1, the point is too far. If D < -1, it's too close. This is like trying to touch something beyond your arm's reach!

3. Trajectory Planning - "How to move smoothly?"
Industrial robots can't just jump from one position to another - they need smooth motion to avoid:

Jerky movements (bad for precision)
High accelerations (wear and tear)
Vibrations (accuracy loss)

I used Cubic Polynomial Time Scaling:
s(t) = 3(t/T)² - 2(t/T)³
Why this formula?
At t = 0 (start):

Position: s(0) = 0 ✓
Velocity: ṡ(0) = 0 ✓ (starts from rest)

At t = T (end):

Position: s(T) = 1 ✓ (completes the path)
Velocity: ṡ(T) = 0 ✓ (ends at rest)

This creates an S-curve velocity profile - the gold standard in industrial motion control!

4. Velocity Analysis - "How fast are the joints moving?"
I calculated joint velocities using numerical differentiation:
θ̇ᵢ ≈ [θᵢ(current) - θᵢ(previous)] / Δt
Where Δt = 0.05 seconds (20 Hz update rate).
The velocity plots show:

Zero velocity at start and end (smooth start/stop)
Peak velocity at middle (fastest in the middle of motion)
Continuous curves (no sudden jumps)

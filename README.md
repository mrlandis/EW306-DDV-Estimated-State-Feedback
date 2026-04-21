# DDV Estimated State Feedback Control

**Author:** Drew Landis  
**Course:** EW306 - Advanced Control Systems  

## Overview
This project implements an **Estimated State Feedback (ESF)** control architecture to autonomously navigate a Differentially-Driven Vehicle (DDV). The goal of the simulation is to drive the robot to a target endpoint `(10, 20)` under varying, real-world sensor conditions.

The system evaluates control performance across multiple sensing scenarios, proving the critical effectiveness of state-space observers in filtering noisy range and bearing data compared to raw geometric calculations in GPS-denied environments.

## Visual Proof: Why We Use Observers
*(Note: Upload your `image_ae2063.png` file to your repository and rename it to `Sensing_Comparison.png` to display it here)*

![Sensing Options Comparison](Sensing_Comparison.png)

As seen in the master comparison plot above:
* **Task 5 (Blue):** Smoothly tracks to the target using direct $(x,y)$ measurements and a heading observer.
* **Task 6 (Green):** Successfully reaches the target in a GPS-denied setup, utilizing a state-space observer to filter noisy range and bearing data relative to a waypoint.
* **Task 7 (Magenta):** Demonstrates the danger of bypassing the observer. Feeding raw, noisy range/bearing data directly into a geometric trig calculation causes massive biases, forcing the controller to overcorrect and entirely miss the target.

## Project Architecture

The project is built in **MATLAB** and **Simulink** and is divided into specific design tasks:

* **Task 3 & 4 (Regulator Design):** Tuning the full-state feedback regulator using an ITAE 3rd-order pole placement strategy. A parameter sweep of the natural frequency ($\omega_n$) analyzes the tradeoff between rapid yaw response and aggressive wheel speed commands.
* **Task 5 (Location-Only ESF):** Simulating a scenario where only $(x,y)$ data is available. A Luenberger observer is designed to estimate the missing heading ($\psi$) state while rejecting sensor noise.
* **Task 6 (GPS-Denied Navigation):** The DDV navigates using only range ($\rho$) and bearing ($\phi$) to a known waypoint `(30, 20)`. The measurement matrix ($C$) is linearized around an operating point `(5, 10)` to maintain stability.
* **Task 7 (Geometric Estimation):** A control test bypassing the state-space observer to prove the necessity of dynamic filtering in modern robotics.

## How to Run the Simulation

1. Open `ddv_kinematic_FP_AY26.slx` in Simulink.
2. Open the `Landis306FinalProject.m` script in MATLAB.
3. In the script, locate the `current_task` variable under the **Design Selection** section.
4. Set `current_task` to the desired simulation mode (e.g., `3`, `5`, `6`, or `7`).
5. Run the script. When prompted in the Command Window, enter your desired natural frequency (`wnr` - 5 or 10 is recommended for ESF tasks).
6. Follow the on-screen Command Window prompts to flip the necessary Simulink switches for the selected task.

## Key Takeaways
This project physically demonstrates the **Separation Principle** in control theory. By designing the steering regulator and the state estimator independently, the DDV can reliably navigate through noisy, restricted-sensor environments without sacrificing path stability.

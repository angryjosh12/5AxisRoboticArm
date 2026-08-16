# 5-Axis Robotic Arm Workspace

An end-to-end ROS 2 and MoveIt 2 robotic arm project built from scratch over a roughly 3 month period. Features YOLOv8 vision-based pick-and-place, custom CAD models designed in SolidWorks, Gazebo/RViz simulation, and direct control via an ESP32.

---

## What It Does
* **Vision & Detection:** Uses YOLOv8 and image moments to spot objects and calculate precise workspace coordinates.
* **Top-Down Camera Setup:** Overhead USB webcam setup to track objects on a flat workspace surface.
* **Motion Planning:** Uses MoveIt 2 in Gazebo/RViz with custom joint limits and approach waypoints to cleanly grab targets.
* **Trajectory Translation:** C++ ROS 2 node converts `FollowJointTrajectory` action goals into custom serial commands for the physical hardware.
* **Physical Hardware:** ESP32 handles motor translation and telemetry (reading position, voltage, and temp) for 6 STS3215 servos.
* **Custom Mechanics:** Designed from scratch in SolidWorks and 3D printed for physical assembly.

---

## Tech Stack & Hardware

* **ROS 2 & Sim:** Humble Hawksbill (C++ & Python), MoveIt 2, Gazebo, RViz2
* **Vision & Camera:** Generic USB Webcam, Python, OpenCV, YOLOv8
* **CAD & Design:** SolidWorks, sw2urdf
* **Microcontroller:** ESP32 (C++ firmware / custom UART serial protocol)
* **Motor Drivers:** Waveshare Serial Bus Servo Driver Board (half-duplex UART interface)
* **Actuators:** 6x Feetech / Feetech STS3215 Smart Bus Servos (360 degree magnetic encoder)
* **Environment:** Arch Linux running an Ubuntu 22.04 container (Distrobox)

---

## Build Log & Timeline

### **Late May 2026 — Dev Environment & Vision**
* Set up a containerized ROS 2 Humble environment on Arch running on a Raspberry Pi 5.
* Built prototype scripts in Python using OpenCV to track object centroids from a generic USB webcam.
* Integrated YOLOv8 to publish target $XYZ$ coordinates into ROS 2 topics.

### **June 2026 — CAD Design & URDF**
* Shifted from a 4-axis concept to a 5-axis layout to get better reach and wrist positioning.
* Designed the base, main arm linkages, and gear-driven gripper in SolidWorks.
* Exported the URDF using `sw2urdf` and got the model loading into Gazebo and RViz.

### **July 2026 — Simulation & MoveIt Tuning**
* Fixed MoveIt solver bugs by adding a dedicated end-effector target link and setting up dummy links for the gear mimic joints.
* Built approach/retreat waypoints so the arm drops down vertically over objects instead of dragging them across the table.
* Added a place sequence and return-to-home logic.

### **Late July – Early August 2026 — Hardware Integration & Testing**
* 3D printed all parts and wired the 6 STS3215 servos to the Waveshare ESP32 driver board.
* Wrote C++ ESP32 firmware and a custom ROS 2 C++ trajectory converter node to bridge action servers with serial motor controls.
* Built a quick slider GUI to manually test joint movements alongside RViz.
* Mounted an overhead webcam, calibrated the setup, fixed wrist translation issues, and ran successful physical pick-and-place tests.

---

## Next Steps / Todo
- [ ] Replace time-based delays with proper state checking before starting next moves.
- [ ] Parse MoveIt velocity/acceleration limits in the trajectory converter node to enforce physical speed caps on the ESP32.
- [ ] Offset one of the claws by half a tooth so they align correctly.
- [ ] Route motor wires internally through the frame to stop snags.
- [ ] Lock down MoveIt paths further to keep the elbow from dipping toward the table.
- [ ] Mount the camera directly to the robot base so frame transforms stay fixed.
- [ ] Test and calibrate vision coordinate pipeline for angled (non-top-down) camera perspectives.
- [ ] Add sorting functionality.
- [ ] Implement speed calculations based on step deltas on the ESP32.

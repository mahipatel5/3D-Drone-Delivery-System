# 3D Drone Delivery System

## Overview
An interactive 3D drone delivery simulation developed using C++, Raylib, and GLSL. The system features automated package pickup, rooftop delivery, real-time collision detection, and shader-based laser scanning within a procedurally generated 3D environment.

## Build Instructions 
This project was written in C++ using raylib.

Make sure raylib is installed on your system, compile drone.cpp and link it with the raylib library.

Command on macOS:
```bash
g++ Drone.cpp -o drone -std=c++11 -lraylib -framework OpenGL -framework Cocoa -framework IOKit -framework CoreVideo
```

Run the compiled program:
```bash
./drone
```
## Controls 
- **W / S** : move forward / backward
- **A / D** : move left / right
- **R / F** : move up / down
- **Q / E** : rotate left / right
- **Space** : turn propellers on/ off
- **F1** : reset drone
- **Z / X** : open / close grippers
- **G** : grab package
- **L** : laser scan package
- **V** : release package

## Features
- Textured tarmac, drone, houses, and packages
- Package detection and manual gripper control and pickup
- Package release and rooftop delivery
- Collision detection for the drone, packages, ground, and houses
- Static camera overviewing the scene and drone-mounted camera
- Laser scanner to scan package



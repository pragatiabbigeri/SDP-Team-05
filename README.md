# Intelligent 5G-MEC-Based V2X Framework for Intersection Collision Avoidance

## Project Overview

This project presents an Intelligent 5G Multi-access Edge Computing (MEC)-based Vehicle-to-Everything (V2X) framework designed to improve road safety at urban intersections.

The system uses traffic simulation and edge-computing concepts to support vehicle communication, collision-warning generation, and vehicle-motion monitoring. By processing safety-related information closer to vehicles through MEC, the proposed framework aims to reduce communication and processing delays and support faster collision-avoidance decisions.

The project uses **SUMO, Python, TraCI, and NS-3** as its primary technologies.

## Objectives

- Develop an intelligent V2X-based intersection collision-avoidance framework.
- Simulate vehicle movement and traffic conditions using SUMO.
- Implement vehicle and MEC-related processing using Python.
- Explore communication and V2X functionality using NS-3.
- Generate and analyze latency and collision-related performance results.
- Evaluate the framework using simulation outputs.

## Technologies Used

| Technology | Purpose |
|---|---|
| Python | Simulation logic and processing |
| SUMO | Traffic and vehicle simulation |
| TraCI | Communication between Python and SUMO |
| NS-3 | Network simulation |
| 5G-MEC | Edge-based processing concept |
| CSV | Storage of simulation results |
| XML | Traffic network and route configuration |

## Repository Structure

```text
SDP-Team-05/
│
├── Analysis/
│   └── compare_results.py
│
├── Bridge/
│   └── ns3_bridge.py
│
├── Documentation/
│   ├── PPT_sdp (1).pdf
│   ├── SDP_Poster.pdf
│   └── Team 05_Report.pdf
│
├── NS-3/
│   └── v2x-mec.cc
│
├── Results/
│   ├── evaluation_metrics.csv
│   ├── latency_results.csv
│   ├── mec_collision_warnings.csv
│   ├── mec_collisions.xml
│   ├── mec_vehicle_motion.csv
│   └── performance_summary.txt
│
├── SUMO/
│   ├── intersection.net.xml
│   ├── routes.rou.xml
│   ├── simulation.sumocfg
│   └── v2x_mec_edge.py
│
└── README.md

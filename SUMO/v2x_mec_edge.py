from __future__ import annotations

import csv
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    import traci
except ImportError:
    print("TraCI is missing. Install it with: python -m pip install traci")
    raise

BASE_DIR = Path(__file__).resolve().parent
CONFIG_FILE = BASE_DIR / "simulation.sumocfg"
NETWORK_FILE = BASE_DIR / "intersection.net.xml"
OUTPUT_DIR = BASE_DIR / "outputs"

USE_GUI = True
RANDOM_SEED = 7
STEP_LENGTH_S = 0.1

# Prototype assumptions only; not measured 5G performance.
WIRELESS_ONE_WAY_MS = 5.0
LOCAL_PROCESSING_MS = 10.0
MEC_PROCESSING_BASE_MS = 3.0
MEC_LOAD_PER_VEHICLE_MS = 0.15
PACKET_LOSS_PROBABILITY = 0.02

APPROACH_DISTANCE_M = 40.0
ETA_DIFFERENCE_LIMIT_S = 1.5
HIGH_RISK_ETA_DIFFERENCE_S = 0.7
BRAKE_HOLD_SECONDS = 1.0
BRAKE_TARGET_SPEED_MPS = 2.0


def get_network_edge_destinations(network_path: Path) -> dict[str, str]:
    """Map external edge IDs to destination junction IDs."""
    root = ET.parse(network_path).getroot()
    edge_to_dest: dict[str, str] = {}

    for edge in root.findall("edge"):
        edge_id = edge.get("id")
        to_junction = edge.get("to")

        if edge_id and to_junction and not edge_id.startswith(":"):
            edge_to_dest[edge_id] = to_junction

    return edge_to_dest


def open_output_csv(path: Path, headers: list[str]):
    handle = path.open("w", newline="", encoding="utf-8")
    writer = csv.DictWriter(handle, fieldnames=headers)
    writer.writeheader()
    return handle, writer


def main() -> int:
    if not CONFIG_FILE.exists():
        print(f"ERROR: Cannot find {CONFIG_FILE}")
        return 1

    if not NETWORK_FILE.exists():
        print(f"ERROR: Cannot find {NETWORK_FILE}")
        return 1

    OUTPUT_DIR.mkdir(exist_ok=True)
    random.seed(RANDOM_SEED)
    edge_to_dest = get_network_edge_destinations(NETWORK_FILE)

    handles = []

    try:
        message_handle, message_writer = open_output_csv(
            OUTPUT_DIR / "v2x_edge_messages.csv",
            [
                "sim_time_s", "vehicle_id", "edge", "destination_junction",
                "distance_to_junction_m", "speed_mps", "processing_mode",
                "assumed_end_to_end_delay_ms", "packet_status"
            ]
        )
        handles.append(message_handle)

        warning_handle, warning_writer = open_output_csv(
            OUTPUT_DIR / "mec_collision_warnings.csv",
            [
                "sim_time_s", "vehicle_a", "vehicle_b", "junction",
                "eta_a_s", "eta_b_s", "eta_difference_s", "risk_level",
                "action"
            ]
        )
        handles.append(warning_handle)

        latency_handle, latency_writer = open_output_csv(
            OUTPUT_DIR / "latency_results.csv",
            [
                "sim_time_s", "active_vehicle_count", "processing_mode",
                "assumed_end_to_end_delay_ms", "message_status"
            ]
        )
        handles.append(latency_handle)

        # NEW: synchronized motion log from this exact MEC run.
        motion_handle, motion_writer = open_output_csv(
            OUTPUT_DIR / "mec_vehicle_motion.csv",
            [
                "sim_time_s", "vehicle_id", "x_m", "y_m",
                "speed_mps", "road_id", "lane_id"
            ]
        )
        handles.append(motion_handle)

        sumo_binary = "sumo-gui" if USE_GUI else "sumo"
        sumo_cmd = [
            sumo_binary,
            "-c", str(CONFIG_FILE),
            "--step-length", str(STEP_LENGTH_S),
            "--seed", str(RANDOM_SEED),
            "--start", "--delay", "100",
            "--tripinfo-output", str(OUTPUT_DIR / "mec_tripinfo.xml"),
            "--collision-output", str(OUTPUT_DIR / "mec_collisions.xml"),
            "--collision.action", "warn",
            "--collision.check-junctions", "true"
        ]

        local_steps = 0
        mec_steps = 0
        sent_messages = 0
        delivered_messages = 0
        warning_count = 0
        brake_until: dict[str, float] = {}

        traci_started = False

        try:
            traci.start(sumo_cmd)
            traci_started = True
            print("SUMO started. Running V2X/MEC intersection prototype...")

            while traci.simulation.getMinExpectedNumber() > 0:
                traci.simulationStep()
                now = float(traci.simulation.getTime())
                vehicle_ids = list(traci.vehicle.getIDList())
                vehicle_count = len(vehicle_ids)

                # NEW: record every active vehicle after each simulation step.
                # This is the same run as the controller and warning log.
                for vid in vehicle_ids:
                    try:
                        x, y = traci.vehicle.getPosition(vid)
                        motion_writer.writerow({
                            "sim_time_s": round(now, 2),
                            "vehicle_id": vid,
                            "x_m": round(float(x), 3),
                            "y_m": round(float(y), 3),
                            "speed_mps": round(
                                float(traci.vehicle.getSpeed(vid)), 3
                            ),
                            "road_id": traci.vehicle.getRoadID(vid),
                            "lane_id": traci.vehicle.getLaneID(vid)
                        })
                    except traci.TraCIException:
                        continue

                # Select the lower estimated processing delay.
                local_delay = (
                    WIRELESS_ONE_WAY_MS * 2 + LOCAL_PROCESSING_MS
                )
                mec_delay = (
                    WIRELESS_ONE_WAY_MS * 2
                    + MEC_PROCESSING_BASE_MS
                    + MEC_LOAD_PER_VEHICLE_MS * vehicle_count
                )

                mode = "LOCAL" if local_delay <= mec_delay else "MEC"
                estimated_delay = (
                    local_delay if mode == "LOCAL" else mec_delay
                )

                if mode == "LOCAL":
                    local_steps += 1
                else:
                    mec_steps += 1

                approaches: dict[str, list[dict]] = {}

                for vid in vehicle_ids:
                    try:
                        edge_id = traci.vehicle.getRoadID(vid)

                        if edge_id.startswith(":"):
                            continue

                        destination = edge_to_dest.get(edge_id)
                        if not destination:
                            continue

                        lane_position = float(
                            traci.vehicle.getLanePosition(vid)
                        )
                        lane_id = traci.vehicle.getLaneID(vid)
                        lane_length = float(traci.lane.getLength(lane_id))
                        distance = max(0.0, lane_length - lane_position)
                        actual_speed = float(traci.vehicle.getSpeed(vid))
                        speed = max(0.1, actual_speed)

                        sent_messages += 1
                        packet_ok = (
                            random.random() >= PACKET_LOSS_PROBABILITY
                        )

                        if packet_ok:
                            delivered_messages += 1

                        message_writer.writerow({
                            "sim_time_s": round(now, 2),
                            "vehicle_id": vid,
                            "edge": edge_id,
                            "destination_junction": destination,
                            "distance_to_junction_m": round(distance, 2),
                            "speed_mps": round(actual_speed, 2),
                            "processing_mode": mode,
                            "assumed_end_to_end_delay_ms": round(
                                estimated_delay, 2
                            ),
                            "packet_status": (
                                "DELIVERED" if packet_ok else "LOST"
                            )
                        })

                        if distance <= APPROACH_DISTANCE_M:
                            approaches.setdefault(
                                destination, []
                            ).append({
                                "id": vid,
                                "distance": distance,
                                "speed": speed,
                                "eta": distance / speed,
                                "edge": edge_id
                            })

                    except traci.TraCIException:
                        continue

                latency_writer.writerow({
                    "sim_time_s": round(now, 2),
                    "active_vehicle_count": vehicle_count,
                    "processing_mode": mode,
                    "assumed_end_to_end_delay_ms": round(
                        estimated_delay, 2
                    ),
                    "message_status": (
                        "NO_VEHICLES"
                        if vehicle_count == 0
                        else "STEP_PROCESSED"
                    )
                })

                # Compare vehicles approaching the same junction.
                for junction, vehicles in approaches.items():
                    for i in range(len(vehicles)):
                        for j in range(i + 1, len(vehicles)):
                            a, b = vehicles[i], vehicles[j]

                            if a["edge"] == b["edge"]:
                                continue

                            eta_diff = abs(a["eta"] - b["eta"])
                            if eta_diff > ETA_DIFFERENCE_LIMIT_S:
                                continue

                            risk = (
                                "HIGH"
                                if eta_diff <= HIGH_RISK_ETA_DIFFERENCE_S
                                else "WARNING"
                            )
                            action = "WARNING_ONLY"

                            if risk == "HIGH":
                                # Existing prototype yielding heuristic.
                                yielding = (
                                    a["id"]
                                    if a["eta"] >= b["eta"]
                                    else b["id"]
                                )

                                try:
                                    traci.vehicle.slowDown(
                                        yielding,
                                        BRAKE_TARGET_SPEED_MPS,
                                        BRAKE_HOLD_SECONDS
                                    )
                                    brake_until[yielding] = (
                                        now + BRAKE_HOLD_SECONDS
                                    )
                                    action = f"BRAKING_REQUESTED:{yielding}"

                                except traci.TraCIException:
                                    action = "BRAKING_REQUEST_FAILED"

                            warning_writer.writerow({
                                "sim_time_s": round(now, 2),
                                "vehicle_a": a["id"],
                                "vehicle_b": b["id"],
                                "junction": junction,
                                "eta_a_s": round(a["eta"], 2),
                                "eta_b_s": round(b["eta"], 2),
                                "eta_difference_s": round(eta_diff, 2),
                                "risk_level": risk,
                                "action": action
                            })
                            warning_count += 1

                # Restore default speed control after the hold interval.
                for vid, until in list(brake_until.items()):
                    if now >= until:
                        try:
                            traci.vehicle.setSpeed(vid, -1)
                        except traci.TraCIException:
                            pass

                        brake_until.pop(vid, None)

                # Flush motion and warning records periodically so they
                # remain available if a run is interrupted.
                if int(now * 10) % 10 == 0:
                    motion_handle.flush()
                    warning_handle.flush()

                if int(now * 10) % 100 == 0:
                    print(
                        f"Time {now:.1f}s | vehicles={vehicle_count} "
                        f"| mode={mode}"
                    )

        finally:
            if traci_started:
                try:
                    traci.close()
                except Exception:
                    pass

        pdr = (
            100.0 * delivered_messages / sent_messages
            if sent_messages else 0.0
        )

        summary_path = OUTPUT_DIR / "performance_summary.txt"
        summary_path.write_text(
            "V2X-MEC SUMO prototype summary\n"
            "================================\n"
            f"Messages attempted: {sent_messages}\n"
            "Messages marked delivered by the configured loss model: "
            f"{delivered_messages}\n"
            "Messages marked lost by the configured loss model: "
            f"{sent_messages - delivered_messages}\n"
            f"Modelled packet delivery ratio: {pdr:.2f}%\n"
            f"Warning records: {warning_count}\n"
            f"Simulation steps assigned LOCAL: {local_steps}\n"
            f"Simulation steps assigned MEC: {mec_steps}\n\n"
            "Important limitations:\n"
            "- Wireless delay and packet loss are assumed parameters.\n"
            "- The ETA heuristic is not a validated crash predictor.\n"
            "- Requested braking must be verified from synchronized motion.\n"
            "- Real 5G performance requires network simulation or measurements.\n",
            encoding="utf-8"
        )

        print("\nSimulation completed.")
        print(f"Outputs saved in: {OUTPUT_DIR}")
        print(f"Modelled packet delivery ratio: {pdr:.2f}%")
        print(f"Warning records: {warning_count}")
        print("Motion log: outputs\\mec_vehicle_motion.csv")
        print("See outputs\\performance_summary.txt for limitations.")
        return 0

    except (traci.TraCIException, OSError, ET.ParseError) as exc:
        print(f"Simulation/setup error: {exc}")
        return 1

    finally:
        for handle in locals().get("handles", []):
            try:
                handle.close()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())

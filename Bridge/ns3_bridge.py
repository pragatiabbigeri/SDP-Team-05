
import csv
import random
import time
from pathlib import Path

# --------------------------------------------------
# SUMO-MEC bridge configuration
# --------------------------------------------------

BASE_DIR = Path(__file__).resolve().parent
OUTPUT_DIR = BASE_DIR / "outputs_live_ns3"

TELEMETRY_FILE = OUTPUT_DIR / "sumo_telemetry.pipe"
RESPONSE_FILE = OUTPUT_DIR / "sumo_downlink_rx.csv"
LOG_FILE = OUTPUT_DIR / "bridge_log.csv"

# Experimental network parameters.
# These are Python-modelled values, NOT NS-3 measurements.
NETWORK_DELAY_MS = 5.0
PACKET_LOSS_RATE = 0.10
RANDOM_SEED = 29

# Match the existing SUMO braking configuration.
BRAKE_TARGET_SPEED_MPS = 3.0
BRAKE_HOLD_SECONDS = 4.0

POLL_INTERVAL_SECONDS = 0.01

random.seed(RANDOM_SEED)


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    if not TELEMETRY_FILE.exists():
        raise FileNotFoundError(
            f"SUMO telemetry file not found: {TELEMETRY_FILE}\n"
            "Start the SUMO simulation first."
        )

    print("SUMO-MEC Python bridge started.")
    print(f"Telemetry: {TELEMETRY_FILE}")
    print(f"Responses: {RESPONSE_FILE}")
    print(f"Configured delay: {NETWORK_DELAY_MS} ms")
    print(f"Configured packet loss: {PACKET_LOSS_RATE:.0%}")
    print("Press Ctrl+C to stop.")

    # SUMO reads this file incrementally from byte offset zero.
    with RESPONSE_FILE.open(
        "w", encoding="utf-8", newline=""
    ) as response, LOG_FILE.open(
        "w", encoding="utf-8", newline=""
    ) as log:

        writer = csv.writer(log)
        writer.writerow([
            "sequence",
            "simulation_time_s",
            "vehicle_id",
            "risk",
            "status",
            "modeled_delay_ms",
            "response_type",
        ])
        log.flush()
        response.flush()

        # Read from the beginning so messages already written
        # by the current SUMO run are not automatically skipped.
        read_offset = 0
        seen_sequences = set()

        while True:
            try:
                # SUMO may truncate and recreate the telemetry
                # contents when a new simulation starts.
                file_size = TELEMETRY_FILE.stat().st_size

                if file_size < read_offset:
                    read_offset = 0
                    seen_sequences.clear()

                with TELEMETRY_FILE.open(
                    "r", encoding="utf-8"
                ) as telemetry:
                    telemetry.seek(read_offset)
                    lines = telemetry.readlines()
                    read_offset = telemetry.tell()

            except (OSError, UnicodeError) as error:
                print(f"Telemetry read error: {error}")
                time.sleep(POLL_INTERVAL_SECONDS)
                continue

            for raw_line in lines:
                fields = raw_line.strip().split("|")

                # Minimum format: sequence|time|vehicle|...
                if len(fields) < 4:
                    continue

                try:
                    sequence = int(fields[0])
                    sim_time = float(fields[1])
                except ValueError:
                    continue

                if sequence in seen_sequences:
                    continue

                seen_sequences.add(sequence)

                vehicle_id = fields[2]
                risk = next(
                    (
                        item.split("=", 1)[1]
                        for item in fields[3:]
                        if item.startswith("risk=")
                    ),
                    "UNKNOWN",
                )

                response_type = ""
                status = ""
                modeled_delay = ""

                # Model independent uplink packet loss.
                if random.random() < PACKET_LOSS_RATE:
                    status = "DROPPED"
                    writer.writerow([
                        sequence,
                        sim_time,
                        vehicle_id,
                        risk,
                        status,
                        "",
                        "",
                    ])
                    log.flush()
                    continue

                # This is a wall-clock approximation, not
                # simulated propagation inside NS-3.
                time.sleep(NETWORK_DELAY_MS / 1000.0)
                modeled_delay = NETWORK_DELAY_MS

                timestamp = time.time()

                if risk == "HIGH":
                    # SUMO expects:
                    # timestamp,BRAKE|sequence|vehicle|target|hold
                    response_payload = (
                        f"BRAKE|{sequence}|{vehicle_id}|"
                        f"{BRAKE_TARGET_SPEED_MPS}|"
                        f"{BRAKE_HOLD_SECONDS}"
                    )
                    response_type = "BRAKE"

                else:
                    # LOW-risk telemetry has nine fields:
                    # seq|time|vehicle|destination|distance|
                    # speed|edge|next_edge|risk=LOW
                    if len(fields) < 9:
                        writer.writerow([
                            sequence,
                            sim_time,
                            vehicle_id,
                            risk,
                            "INVALID_TELEMETRY",
                            modeled_delay,
                            "",
                        ])
                        log.flush()
                        continue

                    destination = fields[3]
                    distance = fields[4]
                    speed = fields[5]
                    edge = fields[6]
                    next_edge = fields[7]

                    response_payload = (
                        f"DELIVERED|{sequence}|{sim_time:.3f}|"
                        f"{vehicle_id}|{destination}|{distance}|"
                        f"{speed}|{edge}|{next_edge}"
                    )
                    response_type = "DELIVERED"

                # SUMO parses the timestamp before the first comma,
                # then parses the response type and pipe-separated
                # fields after that comma.
                response.write(
                    f"{timestamp:.6f},{response_payload}\n"
                )
                response.flush()

                status = "DELIVERED"
                writer.writerow([
                    sequence,
                    sim_time,
                    vehicle_id,
                    risk,
                    status,
                    modeled_delay,
                    response_type,
                ])
                log.flush()

            time.sleep(POLL_INTERVAL_SECONDS)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nBridge stopped.")

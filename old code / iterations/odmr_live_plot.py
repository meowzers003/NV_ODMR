import csv
import os
import time
from datetime import datetime

import serial
from serial.tools import list_ports

import matplotlib.pyplot as plt


BAUD_RATE = 115200
OUTPUT_DIR = "odmr_results"

def find_teensy_port():
    ports = list(list_ports.comports())

    if not ports:
        raise RuntimeError("No serial devices detected.")

    # 1. Best case: device explicitly identifies itself as Teensy.
    for port in ports:
        text = (
            f"{port.description} "
            f"{port.manufacturer or ''} "
            f"{port.product or ''}"
        ).lower()

        if "teensy" in text:
            print(f"Found Teensy: {port.device}")
            return port.device

    # 2. Linux fallback: Teensy commonly appears as /dev/ttyACM*.
    for port in ports:
        if "ttyACM" in port.device:
            print(f"Using USB serial device: {port.device}")
            return port.device

    # 3. Windows fallback:
    # Teensy may appear simply as "USB Serial Device (COMx)".
    usb_serial_candidates = []

    for port in ports:
        description = (port.description or "").lower()

        # Ignore Bluetooth virtual COM ports.
        if "bluetooth" in description:
            continue

        if "usb serial device" in description or "usb serial" in description:
            usb_serial_candidates.append(port)

    if len(usb_serial_candidates) == 1:
        port = usb_serial_candidates[0]

        print(
            f"Using USB serial device as Teensy: "
            f"{port.device} ({port.description})"
        )

        return port.device

    # 4. Last resort: if there is only one non-Bluetooth serial device,
    # assume that is the Teensy.
    non_bluetooth_ports = []

    for port in ports:
        description = (port.description or "").lower()

        if "bluetooth" not in description:
            non_bluetooth_ports.append(port)

    if len(non_bluetooth_ports) == 1:
        port = non_bluetooth_ports[0]

        print(
            f"Using only non-Bluetooth serial device: "
            f"{port.device} ({port.description})"
        )

        return port.device

    # 5. Could not determine automatically.
    print("\nAvailable serial devices:")

    for port in ports:
        print(
            f"  {port.device}: {port.description} | "
            f"Manufacturer: {port.manufacturer or 'Unknown'} | "
            f"VID: {port.vid} | PID: {port.pid} | "
            f"Serial: {port.serial_number or 'Unknown'}"
        )

    raise RuntimeError(
        "Could not automatically determine Teensy serial port."
    )

    
def main():
    port = find_teensy_port()

    print(f"Connecting to {port} at {BAUD_RATE} baud...")

    ser = serial.Serial(
        port=port,
        baudrate=BAUD_RATE,
        timeout=1
    )

    time.sleep(2)

    os.makedirs(OUTPUT_DIR, exist_ok=True)

    plt.ion()

    fig, ax = plt.subplots()

    line, = ax.plot([], [], marker="o", markersize=3)

    ax.set_xlabel("Frequency (GHz)")
    ax.set_ylabel("Fluorescence (%)")
    ax.set_title("NV Diamond ODMR Sweep")
    ax.grid(True)

    frequencies = []
    fluorescence = []

    csv_file = None
    csv_writer = None

    print("\nWaiting for Teensy ODMR data...\n")

    try:

        while True:

            raw = ser.readline()

            if not raw:
                plt.pause(0.01)
                continue

            try:
                text = raw.decode("utf-8").strip()
            except UnicodeDecodeError:
                continue

            if not text:
                continue

            print(text)

            # Reference measurements produced before sweep
            if text.startswith("REFERENCE"):
                continue

            # Beginning of a new sweep
            if text == "SWEEP_START":

                frequencies.clear()
                fluorescence.clear()

                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

                csv_path = os.path.join(
                    OUTPUT_DIR,
                    f"odmr_sweep_{timestamp}.csv"
                )

                if csv_file:
                    csv_file.close()

                csv_file = open(
                    csv_path,
                    "w",
                    newline=""
                )

                csv_writer = csv.writer(csv_file)

                csv_writer.writerow([
                    "frequency_hz",
                    "fluorescence_percent",
                    "opt101_voltage_v",
                    "opt101_adc",
                    "pll_locked"
                ])

                csv_file.flush()

                line.set_data([], [])

                ax.relim()
                ax.autoscale_view()

                fig.canvas.draw()
                fig.canvas.flush_events()

                print(f"\nSaving sweep to:\n{csv_path}\n")

                continue

            # Ignore Teensy's CSV header
            if text.startswith("frequency_hz"):
                continue

            # End of sweep
            if text == "SWEEP_COMPLETE":

                if csv_file:
                    csv_file.flush()
                    csv_file.close()
                    csv_file = None
                    csv_writer = None

                print("\nSweep complete.")
                print("Waiting for next sweep...\n")

                continue

            # Actual measurement row
            parts = text.split(",")

            if len(parts) != 5:
                continue

            try:
                frequency_hz = float(parts[0])
                fluorescence_percent = float(parts[1])
                voltage = float(parts[2])
                adc = int(float(parts[3]))
                pll_locked = int(float(parts[4]))

            except ValueError:
                continue

            # Save raw values exactly as received
            if csv_writer:

                csv_writer.writerow([
                    frequency_hz,
                    fluorescence_percent,
                    voltage,
                    adc,
                    pll_locked
                ])

                csv_file.flush()

            # Plot GHz rather than Hz
            frequencies.append(frequency_hz / 1e9)
            fluorescence.append(fluorescence_percent)

            line.set_data(
                frequencies,
                fluorescence
            )

            ax.relim()
            ax.autoscale_view()

            fig.canvas.draw_idle()
            fig.canvas.flush_events()

            plt.pause(0.001)

    except KeyboardInterrupt:
        print("\nStopping ODMR plotter.")

    finally:

        if csv_file:
            csv_file.close()

        ser.close()
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    main()

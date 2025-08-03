#!/usr/bin/env python3
import serial
import numpy as np
import matplotlib.pyplot as plt

# ← adjust to your port and baud rate
SERIAL_PORT = '/dev/cu.usbserial-1110'
BAUD_RATE   = 115200
SAMPLE_RATE = 50000.0   # must match your ESP32 SAMPLE_RATE

def read_buffer(ser, max_samples=5000):
    # wait for start marker
    while True:
        line = ser.readline().decode('ascii', errors='ignore').strip()
        if line == 'DATA_START':
            break

    data = []
    # read floats until end marker or max_samples reached
    while len(data) < max_samples:
        line = ser.readline().decode('ascii', errors='ignore').strip()
        if line == 'DATA_END':
            break
        try:
            data.append(float(line))
        except ValueError:
            pass
    return np.array(data)

def main():
    with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=10) as ser:
        print("Waiting for data...")
        buf = read_buffer(ser)
        print(f"Read {len(buf)} samples.")

    # build time axis
    t = np.arange(len(buf)) / SAMPLE_RATE

    plt.figure()
    plt.plot(t, buf)
    plt.xlabel('Time (s)')
    plt.ylabel('Amplitude (normalized)')
    plt.title('Raw ADC Waveform')
    plt.grid(True)
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()
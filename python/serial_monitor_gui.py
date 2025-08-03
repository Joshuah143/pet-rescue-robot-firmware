#!/usr/bin/env python3
"""
ESP32 Robot Control GUI - Serial Interface
Replaces the web interface with a native macOS application
"""

import tkinter as tk
from tkinter import ttk, scrolledtext
import serial
import serial.tools.list_ports
import json
import threading
import queue
import time
import threading

class RobotControlGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("ESP32 Robot Control - Serial Interface")
        self.root.geometry("1400x1000")
        
        self.serial_port = None
        self.serial_thread = None
        self.running = False
        self.rx_queue = queue.Queue()
        
        # Current values
        self.telemetry_data = {}
        
        self.create_widgets()
        self.update_serial_ports()
        self.process_rx_queue()
    
    def create_widgets(self):
        # Connection frame
        conn_frame = ttk.LabelFrame(self.root, text="Connection", padding=10)
        conn_frame.grid(row=0, column=0, columnspan=2, sticky="ew", padx=10, pady=5)
        
        ttk.Label(conn_frame, text="Port:").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=30)
        self.port_combo.grid(row=0, column=1, padx=5)
        
        self.refresh_btn = ttk.Button(conn_frame, text="Refresh", command=self.update_serial_ports)
        self.refresh_btn.grid(row=0, column=2, padx=5)
        
        self.connect_btn = ttk.Button(conn_frame, text="Connect", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=3, padx=5)
        
        self.status_label = ttk.Label(conn_frame, text="Disconnected", foreground="red")
        self.status_label.grid(row=0, column=4, padx=20)
        
        # Create a main paned window for better layout control
        main_paned = ttk.PanedWindow(self.root, orient="horizontal")
        main_paned.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=10, pady=5)
        
        # Create container frame for scrollable controls
        control_container = ttk.Frame(main_paned)
        
        # Create scrollable frame for controls
        control_canvas = tk.Canvas(control_container, width=400)
        control_scrollbar = ttk.Scrollbar(control_container, orient="vertical", command=control_canvas.yview)
        scrollable_frame = ttk.Frame(control_canvas)
        
        scrollable_frame.bind(
            "<Configure>",
            lambda e: control_canvas.configure(scrollregion=control_canvas.bbox("all"))
        )
        
        control_canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        control_canvas.configure(yscrollcommand=control_scrollbar.set)
        
        # Pack canvas and scrollbar in the container
        control_canvas.pack(side="left", fill="both", expand=True)
        control_scrollbar.pack(side="right", fill="y")
        
        # Control frame inside scrollable area
        control_frame = ttk.LabelFrame(scrollable_frame, text="Motor Control", padding=10)
        control_frame.pack(fill="both", expand=True, padx=5, pady=5)
        
        # Speed/Direction controls
        ttk.Label(control_frame, text="Speed:").grid(row=0, column=0, sticky="w")
        self.speed_var = tk.DoubleVar(value=0)
        self.speed_scale = ttk.Scale(control_frame, from_=-100, to=100, variable=self.speed_var,
                                    command=self.on_control_change, orient="horizontal", length=200)
        self.speed_scale.grid(row=0, column=1, padx=5)
        self.speed_label = ttk.Label(control_frame, text="0")
        self.speed_label.grid(row=0, column=2)
        
        ttk.Label(control_frame, text="Direction:").grid(row=1, column=0, sticky="w")
        self.direction_var = tk.DoubleVar(value=0)
        self.direction_scale = ttk.Scale(control_frame, from_=-100, to=100, variable=self.direction_var,
                                        command=self.on_control_change, orient="horizontal", length=200)
        self.direction_scale.grid(row=1, column=1, padx=5)
        self.direction_label = ttk.Label(control_frame, text="0")
        self.direction_label.grid(row=1, column=2)
        
        # Arm servo control
        ttk.Label(control_frame, text="--- Arm Servo Control ---", font=("Arial", 10, "bold")).grid(row=2, column=0, columnspan=3, pady=(10, 5))
        
        # Base servo EDIT THIS
        ttk.Label(control_frame, text="Base Servo:").grid(row=3, column=0, sticky="w")
        self.base_servo_var = tk.DoubleVar(value=90)  # 90° default
        self.base_servo_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.base_servo_var,
                                        command=self.on_control_change, orient="horizontal", length=200)
        self.base_servo_scale.grid(row=3, column=1, padx=5)
        self.base_servo_label = ttk.Label(control_frame, text="90°")
        self.base_servo_label.grid(row=3, column=2)
        
        # Shoulder servo
        ttk.Label(control_frame, text="Shoulder Servo:").grid(row=4, column=0, sticky="w")
        self.shoulder_servo_var = tk.DoubleVar(value=90)  # 90° default
        self.shoulder_servo_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.shoulder_servo_var,
                                            command=self.on_control_change, orient="horizontal", length=200)
        self.shoulder_servo_scale.grid(row=4, column=1, padx=5)
        self.shoulder_servo_label = ttk.Label(control_frame, text="90°")
        self.shoulder_servo_label.grid(row=4, column=2)
        
        # Elbow servo
        ttk.Label(control_frame, text="Elbow Servo:").grid(row=5, column=0, sticky="w")
        self.elbow_servo_var = tk.DoubleVar(value=90)  # 90° default
        self.elbow_servo_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.elbow_servo_var,
                                          command=self.on_control_change, orient="horizontal", length=200)
        self.elbow_servo_scale.grid(row=5, column=1, padx=5)
        self.elbow_servo_label = ttk.Label(control_frame, text="90°")
        self.elbow_servo_label.grid(row=5, column=2)
        
        # Gripper servo
        ttk.Label(control_frame, text="Gripper Servo:").grid(row=6, column=0, sticky="w")
        self.gripper_servo_var = tk.DoubleVar(value=90)  # 90° default
        self.gripper_servo_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.gripper_servo_var,
                                           command=self.on_control_change, orient="horizontal", length=200)
        self.gripper_servo_scale.grid(row=6, column=1, padx=5)
        self.gripper_servo_label = ttk.Label(control_frame, text="90°")
        self.gripper_servo_label.grid(row=6, column=2)

        # Arm IK control
        ttk.Label(control_frame, text="--- Arm IK Control ---", font=("Arial", 10, "bold")).grid(row=24, column=0, columnspan=3, pady=(10, 5))

        # X
        ttk.Label(control_frame, text="X:").grid(row=25, column=0, sticky="w")
        self.x_var = tk.DoubleVar(value=0) # 0 default (retracted)
        self.x_scale = ttk.Scale(control_frame, from_=0, to=200., variable=self.x_var,
                                        command=self.on_control_change, orient="horizontal", length=200)
        self.x_scale.grid(row=25, column=1, padx=5)
        self.x_label = ttk.Label(control_frame, text="0mm")
        self.x_label.grid(row=25, column=2)

        # Y
        ttk.Label(control_frame, text="Y:").grid(row=26, column=0, sticky="w")
        self.y_var = tk.DoubleVar(value=0) # 0 default (retracted)
        self.y_scale = ttk.Scale(control_frame, from_=0, to=200, variable=self.y_var,
                                        command=self.on_control_change, orient="horizontal", length=200)
        self.y_scale.grid(row=26, column=1, padx=5)
        self.y_label = ttk.Label(control_frame, text="0mm")
        self.y_label.grid(row=26, column=2)

        # Theta
        ttk.Label(control_frame, text="Theta:").grid(row=27, column=0, sticky="w")
        self.theta_var = tk.DoubleVar(value=0) # 0 default (retracted)
        self.theta_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.theta_var,
                                        command=self.on_control_change, orient="horizontal", length=200)
        self.theta_scale.grid(row=27, column=1, padx=5)
        self.theta_label = ttk.Label(control_frame, text="0°")
        self.theta_label.grid(row=27, column=2)
        
        # Center all servos button
        self.center_btn = ttk.Button(control_frame, text="Center All Servos", command=self.center_servos)
        self.center_btn.grid(row=7, column=0, columnspan=2, pady=10)
        
        # Sweep button
        self.sweep_btn = ttk.Button(control_frame, text="Sweep for Pet", command=self.sweep_for_pet)
        self.sweep_btn.grid(row=8, column=0, columnspan=2, pady=5)
        
        # Sweep parameters section
        ttk.Label(control_frame, text="--- Sweep Parameters ---", font=("Arial", 10, "bold")).grid(row=9, column=0, columnspan=3, pady=(10, 5))
        
        # Sweep start angle
        ttk.Label(control_frame, text="Start Base Angle:").grid(row=10, column=0, sticky="w")
        self.start_base_angle_var = tk.DoubleVar(value=180.0)
        self.start_base_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.start_base_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.start_base_angle_scale.grid(row=10, column=1, padx=5)
        self.start_base_angle_label = ttk.Label(control_frame, text="-60°")
        self.start_base_angle_label.grid(row=10, column=2)
        
        # Sweep end angle
        ttk.Label(control_frame, text="End Base Angle:").grid(row=11, column=0, sticky="w")
        self.end_base_angle_var = tk.DoubleVar(value=138.0)
        self.end_base_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.end_base_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.end_base_angle_scale.grid(row=11, column=1, padx=5)
        self.end_base_angle_label = ttk.Label(control_frame, text="60°")
        self.end_base_angle_label.grid(row=11, column=2)
        
        # Sweep shoulder init angle
        ttk.Label(control_frame, text="Initial Shoulder Angle:").grid(row=12, column=0, sticky="w")
        self.init_shoulder_angle_var = tk.DoubleVar(value=33.0)
        self.init_shoulder_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.init_shoulder_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.init_shoulder_angle_scale.grid(row=12, column=1, padx=5)
        self.init_shoulder_angle_label = ttk.Label(control_frame, text="90°")
        self.init_shoulder_angle_label.grid(row=12, column=2)

        # Sweep elbow init angle
        ttk.Label(control_frame, text="Initial Elbow Angle:").grid(row=13, column=0, sticky="w")
        self.init_elbow_angle_var = tk.DoubleVar(value=154.0)
        self.init_elbow_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.init_elbow_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.init_elbow_angle_scale.grid(row=13, column=1, padx=5)
        self.init_elbow_angle_label = ttk.Label(control_frame, text="90°")
        self.init_elbow_angle_label.grid(row=13, column=2)

        # Sweep shoulder extended angle
        ttk.Label(control_frame, text="Extended Shoulder Angle:").grid(row=14, column=0, sticky="w")
        self.extended_shoulder_angle_var = tk.DoubleVar(value=5.0)
        self.extended_shoulder_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.extended_shoulder_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.extended_shoulder_angle_scale.grid(row=14, column=1, padx=5)
        self.extended_shoulder_angle_label = ttk.Label(control_frame, text="90°")
        self.extended_shoulder_angle_label.grid(row=14, column=2)

        # Sweep elbow extended angle
        ttk.Label(control_frame, text="Extended Elbow Angle:").grid(row=15, column=0, sticky="w")
        self.extended_elbow_angle_var = tk.DoubleVar(value=90.0)
        self.extended_elbow_angle_scale = ttk.Scale(control_frame, from_=0, to=180, variable=self.extended_elbow_angle_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.extended_elbow_angle_scale.grid(row=15, column=1, padx=5)
        self.extended_elbow_angle_label = ttk.Label(control_frame, text="90°")
        self.extended_elbow_angle_label.grid(row=15, column=2)
        
        # Sweep speed
        ttk.Label(control_frame, text="Sweep Speed:").grid(row=16, column=0, sticky="w")
        self.sweep_speed_var = tk.DoubleVar(value=2.0)
        self.sweep_speed_scale = ttk.Scale(control_frame, from_=0.5, to=10.0, variable=self.sweep_speed_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.sweep_speed_scale.grid(row=16, column=1, padx=5)
        self.sweep_speed_label = ttk.Label(control_frame, text="2.0°/step")
        self.sweep_speed_label.grid(row=16, column=2)
        
        # Detection voltage threshold
        ttk.Label(control_frame, text="Detection Voltage:").grid(row=17, column=0, sticky="w")
        self.detection_voltage_var = tk.DoubleVar(value=2000.0)
        self.detection_voltage_scale = ttk.Scale(control_frame, from_=0, to=3300, variable=self.detection_voltage_var,
                                    command=self.on_sweep_param_change, orient="horizontal", length=200)
        self.detection_voltage_scale.grid(row=17, column=1, padx=5)
        self.detection_voltage_label = ttk.Label(control_frame, text="2000 mV")
        self.detection_voltage_label.grid(row=17, column=2)
        
        # Line Following Parameters section
        ttk.Label(control_frame, text="--- Line Following ---", font=("Arial", 10, "bold")).grid(row=18, column=0, columnspan=3, pady=(10, 5))
        
        # Return speed
        ttk.Label(control_frame, text="Return Speed:").grid(row=19, column=0, sticky="w")
        self.return_speed_var = tk.DoubleVar(value=0.6)
        self.return_speed_scale = ttk.Scale(control_frame, from_=0.0, to=1.0, variable=self.return_speed_var,
                                    command=self.on_line_follow_change, orient="horizontal", length=200)
        self.return_speed_scale.grid(row=19, column=1, padx=5)
        self.return_speed_label = ttk.Label(control_frame, text="0.6")
        self.return_speed_label.grid(row=19, column=2)
        
        # Off-line magnitude
        ttk.Label(control_frame, text="Off-Line Magnitude:").grid(row=20, column=0, sticky="w")
        self.off_line_magnitude_var = tk.DoubleVar(value=0.4)
        self.off_line_magnitude_scale = ttk.Scale(control_frame, from_=0.0, to=1.0, variable=self.off_line_magnitude_var,
                                    command=self.on_line_follow_change, orient="horizontal", length=200)
        self.off_line_magnitude_scale.grid(row=20, column=1, padx=5)
        self.off_line_magnitude_label = ttk.Label(control_frame, text="0.4")
        self.off_line_magnitude_label.grid(row=20, column=2)
        
        # Shooter control section
        ttk.Label(control_frame, text="--- Shooter Control ---", font=("Arial", 10, "bold")).grid(row=28, column=0, columnspan=3, pady=(10, 5))
        
        # Shooter on/off toggle
        self.shooter_var = tk.BooleanVar(value=False)
        self.shooter_check = ttk.Checkbutton(control_frame, text="Shooter ON", variable=self.shooter_var,
                                           command=self.on_shooter_change)
        self.shooter_check.grid(row=29, column=0, columnspan=3, pady=5)
        
        # Control buttons section
        ttk.Label(control_frame, text="--- Control Buttons ---", font=("Arial", 10, "bold")).grid(row=30, column=0, columnspan=3, pady=(10, 5))
        
        # Game Start button
        self.game_start_btn = tk.Button(control_frame, text="GAME START", command=self.game_start,
                                      bg="green", fg="white", font=("Arial", 14, "bold"),
                                      width=18, height=2)
        self.game_start_btn.grid(row=31, column=0, columnspan=3, pady=5)
        
        # Big STOP button
        self.stop_btn = tk.Button(control_frame, text="EMERGENCY STOP", command=self.emergency_stop,
                                 bg="red", fg="white", font=("Arial", 14, "bold"),
                                 width=18, height=2)
        self.stop_btn.grid(row=32, column=0, columnspan=3, pady=5)
        
        # Right side container for PID and telemetry
        right_container = ttk.Frame(main_paned)
        
        # PID frame
        pid_frame = ttk.LabelFrame(right_container, text="PID Parameters", padding=10)
        pid_frame.pack(fill="x", padx=5, pady=5)
        
        # Headers
        ttk.Label(pid_frame, text="Parameter", font=("Arial", 10, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(pid_frame, text="Actual", font=("Arial", 10, "bold")).grid(row=0, column=1, sticky="w")
        ttk.Label(pid_frame, text="New Value", font=("Arial", 10, "bold")).grid(row=0, column=2, sticky="w")
        
        # PID controls with actual value display
        ttk.Label(pid_frame, text="Kp:").grid(row=1, column=0, sticky="w")
        self.kp_actual_label = ttk.Label(pid_frame, text="0.0002", foreground="darkgreen", font=("Arial", 10, "bold"))
        self.kp_actual_label.grid(row=1, column=1, padx=5)
        self.kp_var = tk.DoubleVar(value=0.0002)
        self.kp_entry = ttk.Entry(pid_frame, textvariable=self.kp_var, width=10)
        self.kp_entry.grid(row=1, column=2, padx=5)
        
        ttk.Label(pid_frame, text="Ki:").grid(row=2, column=0, sticky="w")
        self.ki_actual_label = ttk.Label(pid_frame, text="0.0", foreground="darkgreen", font=("Arial", 10, "bold"))
        self.ki_actual_label.grid(row=2, column=1, padx=5)
        self.ki_var = tk.DoubleVar(value=0.0)
        self.ki_entry = ttk.Entry(pid_frame, textvariable=self.ki_var, width=10)
        self.ki_entry.grid(row=2, column=2, padx=5)
        
        ttk.Label(pid_frame, text="Kd:").grid(row=3, column=0, sticky="w")
        self.kd_actual_label = ttk.Label(pid_frame, text="0.0", foreground="darkgreen", font=("Arial", 10, "bold"))
        self.kd_actual_label.grid(row=3, column=1, padx=5)
        self.kd_var = tk.DoubleVar(value=0.0)
        self.kd_entry = ttk.Entry(pid_frame, textvariable=self.kd_var, width=10)
        self.kd_entry.grid(row=3, column=2, padx=5)
        
        self.pid_update_btn = ttk.Button(pid_frame, text="Update PID", command=self.update_pid)
        self.pid_update_btn.grid(row=4, column=0, columnspan=3, pady=10)
        
        # Add the containers to paned window
        main_paned.add(control_container, weight=1)
        main_paned.add(right_container, weight=2)
        
        # Telemetry frame (bigger)
        telem_frame = ttk.LabelFrame(right_container, text="Telemetry", padding=10)
        telem_frame.pack(fill="both", expand=True, padx=5, pady=5)
        
        # Create telemetry display with more height
        self.telem_tree = ttk.Treeview(telem_frame, columns=("value",), height=20)
        self.telem_tree.heading("#0", text="Parameter")
        self.telem_tree.heading("value", text="Value")
        self.telem_tree.grid(row=0, column=0, sticky="nsew")
        
        # Scrollbar for telemetry
        telem_scroll = ttk.Scrollbar(telem_frame, orient="vertical", command=self.telem_tree.yview)
        telem_scroll.grid(row=0, column=1, sticky="ns")
        self.telem_tree.configure(yscrollcommand=telem_scroll.set)

        # keep track of rows so we can update instead of deleting
        self.telem_items = {}
        
        # Log frame (bigger, at bottom)
        log_frame = ttk.LabelFrame(self.root, text="Serial Log", padding=10)
        log_frame.grid(row=2, column=0, columnspan=2, sticky="nsew", padx=10, pady=5)
        
        self.log_text = scrolledtext.ScrolledText(log_frame, height=15, wrap=tk.WORD)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        
        # Configure grid weights
        self.root.columnconfigure(0, weight=1)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(1, weight=3)  # Main content area
        self.root.rowconfigure(2, weight=1)  # Log area
        telem_frame.columnconfigure(0, weight=1)
        telem_frame.rowconfigure(0, weight=1)
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        right_container.rowconfigure(1, weight=1)  # Make telemetry expand
    
    def update_serial_ports(self):
        """Update available serial ports"""
        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[-1])
    
    def toggle_connection(self):
        """Connect or disconnect serial port"""
        if not self.running:
            try:
                port = self.port_var.get()
                self.serial_port = serial.Serial(port, 115200, timeout=0.1)
                self.running = True
                self.serial_thread = threading.Thread(target=self.serial_rx_thread, daemon=True)
                self.serial_thread.start()
                self.connect_btn.config(text="Disconnect")
                self.status_label.config(text="Connected", foreground="green")
                self.log("Connected to " + port)
            except Exception as e:
                self.log(f"Connection error: {e}")
        else:
            self.running = False
            if self.serial_port:
                self.serial_port.close()
            self.connect_btn.config(text="Connect")
            self.status_label.config(text="Disconnected", foreground="red")
            self.log("Disconnected")
    
    def serial_rx_thread(self):
        """Receive thread for serial data"""
        buffer = ""
        while self.running:
            try:
                if self.serial_port and self.serial_port.in_waiting:
                    data = self.serial_port.read(self.serial_port.in_waiting)
                    buffer += data.decode('utf-8', errors='ignore')
                    
                    # First check for JSON with markers
                    while '*** JSON START ***' in buffer and '*** JSON END ***' in buffer:
                        start_idx = buffer.find('*** JSON START ***')
                        end_idx = buffer.find('*** JSON END ***', start_idx)
                        
                        if start_idx != -1 and end_idx != -1:
                            # Extract JSON between markers
                            json_start = start_idx + len('*** JSON START ***\n')
                            json_data = buffer[json_start:end_idx].strip()
                            
                            # Put JSON in queue
                            if json_data:
                                try:
                                    json.loads(json_data)  # Validate JSON
                                    self.rx_queue.put(json_data)
                                except json.JSONDecodeError:
                                    pass
                            
                            # Remove processed data from buffer including markers
                            buffer = buffer[end_idx + len('*** JSON END ***\n'):]
                        else:
                            break
                    
                    # Process remaining lines for logs
                    lines = buffer.split('\n')
                    for line in lines[:-1]:  # Process all complete lines except the last
                        line = line.strip()
                        if not line:
                            continue
                            
                        # Skip JSON markers in log
                        if '*** JSON START ***' in line or '*** JSON END ***' in line:
                            continue
                            
                        # Check if it's a plain JSON message (starts with { and ends with })
                        if line.startswith('{') and line.endswith('}'):
                            try:
                                # Validate it's proper JSON
                                json.loads(line)
                                self.rx_queue.put(line)
                                # Don't log JSON to avoid clutter
                            except json.JSONDecodeError:
                                # Not valid JSON, treat as log
                                self.log(line)
                        else:
                            # Regular log message – hand off to GUI thread
                            self.rx_queue.put({"_type": "log", "text": line})
                    
                    buffer = lines[-1]  # Keep incomplete last line
                    
                    # Keep only last 5000 chars to prevent memory issues
                    if len(buffer) > 5000:
                        buffer = buffer[-5000:]
                    time.sleep(0.1)
                    continue
            except Exception as e:
                self.log(f"RX error: {e}")
                time.sleep(0.1)
    
    def process_rx_queue(self):
        """Process received messages"""
        try:
            while not self.rx_queue.empty():
                frame = self.rx_queue.get_nowait()
                # 1: plain dict sent above
                if isinstance(frame, dict) and frame.get("_type") == "log":
                    self.log(frame["text"])        # ← runs on main thread now
                    continue
                # 2: everything else is still JSON text
                try:
                    msg = json.loads(frame)
                    self.handle_message(msg)
                except json.JSONDecodeError as e:
                    self.log(f"JSON decode error: {e}")
                    # Only log first 100 chars of invalid JSON
                    self.log(f"Invalid JSON: {frame[:100]}..." if len(frame) > 100 else f"Invalid JSON: {frame}")
        except:
            pass
        
        self.root.after(50, self.process_rx_queue)
    
    def handle_message(self, msg):
        """Handle received message"""
        msg_type = msg.get('msg_type', 0)
        
        if msg_type == 1:  # Telemetry
            # The telemetry data comes from the ESP32 in a different structure
            # Check both direct telemetry and nested data structures
            if 'telemetry' in msg:
                self.update_telemetry(msg['telemetry'])
            
            # Also check for telemetry at root level
            telemetry_keys = ['left_motor_actual', 'right_motor_actual', 'sensor1_mv', 
                             'sensor2_mv', 'base_servo_angle', 'shoulder_servo_angle',
                             'elbow_servo_angle', 'gripper_servo_angle']
            if any(key in msg for key in telemetry_keys):
                self.update_telemetry(msg)

            if 'config_options' in msg:
                self.update_config(msg['config_options'])
        elif msg_type == 4:  # ACK
            self.log(f"ACK received for type {msg.get('ack_type', 'unknown')}")
        elif msg_type == 5:  # Error
            self.log(f"Error: {msg.get('error', 'Unknown error')}")
    
    def update_telemetry(self, data):
        """Thread-safe, scroll-safe telemetry refresh"""

        def _refresh():
            # ① update existing rows or insert new ones
            for key, value in data.items():
                display = f"{value:.2f}" if isinstance(value, float) else str(value)
                if key in self.telem_items:
                    self.telem_tree.item(self.telem_items[key], values=(display,))
                else:
                    iid = self.telem_tree.insert("", "end", text=key, values=(display,))
                    self.telem_items[key] = iid

            # ② remove rows that disappeared from the new packet
            for key in list(self.telem_items):
                if key not in data:
                    self.telem_tree.delete(self.telem_items[key])
                    del self.telem_items[key]

        # always run _refresh on the Tk main thread
        if threading.current_thread() is threading.main_thread():
            _refresh()
        else:
            self.root.after(0, _refresh)
    
    def update_config(self, config):
        """Thread-safe update of the green “actual” PID labels"""
        def _apply():
            if 'drive_kp' in config:
                self.kp_actual_label.config(text=f"{config['drive_kp']:.4f}")
            if 'drive_ki' in config:
                self.ki_actual_label.config(text=f"{config['drive_ki']:.4f}")
            if 'drive_kd' in config:
                self.kd_actual_label.config(text=f"{config['drive_kd']:.4f}")

        if threading.current_thread() is threading.main_thread():
            _apply()
        else:
            self.root.after(0, _apply)
    
    def on_control_change(self, value):
        """Handle control slider changes"""
        self.speed_label.config(text=f"{self.speed_var.get():.1f}")
        self.direction_label.config(text=f"{self.direction_var.get():.1f}")
        self.base_servo_label.config(text=f"{self.base_servo_var.get():.0f}°")
        self.shoulder_servo_label.config(text=f"{self.shoulder_servo_var.get():.0f}°")
        self.elbow_servo_label.config(text=f"{self.elbow_servo_var.get():.0f}°")
        self.gripper_servo_label.config(text=f"{self.gripper_servo_var.get():.0f}°")
        self.x_label.config(text=f"{self.x_var.get():.0f}mm")
        self.y_label.config(text=f"{self.y_var.get():.0f}mm")
        self.theta_label.config(text=f"{self.theta_var.get():.0f}°")
        
        # Send control message
        self.send_control_message()
    
    def on_sweep_param_change(self, value):
        """Handle sweep parameter slider changes"""
        self.start_base_angle_label.config(text=f"{self.start_base_angle_var.get():.1f}°")
        self.end_base_angle_label.config(text=f"{self.end_base_angle_var.get():.1f}°")
        self.init_shoulder_angle_label.config(text=f"{self.init_shoulder_angle_var.get():.1f}°")
        self.init_elbow_angle_label.config(text=f"{self.init_elbow_angle_var.get():.1f}°")
        self.extended_shoulder_angle_label.config(text=f"{self.extended_shoulder_angle_var.get():.1f}°")
        self.extended_elbow_angle_label.config(text=f"{self.extended_elbow_angle_var.get():.1f}°")
        self.sweep_speed_label.config(text=f"{self.sweep_speed_var.get():.1f}°/step")
        self.detection_voltage_label.config(text=f"{self.detection_voltage_var.get():.0f} mV")
    
    def on_line_follow_change(self, value):
        """Handle line following parameter changes"""
        self.return_speed_label.config(text=f"{self.return_speed_var.get():.2f}")
        self.off_line_magnitude_label.config(text=f"{self.off_line_magnitude_var.get():.2f}")
        self.send_control_message()
    
    def on_shooter_change(self):
        """Handle shooter on/off toggle"""
        self.send_control_message()
    
    def send_control_message(self):
        """Send control parameters to ESP32"""
        if not self.running or not self.serial_port:
            return
        
        msg = {
            "type": "control",
            "magnitude": self.speed_var.get() / 100.0, # Normalize to -1 to 1
            "direction": self.direction_var.get() / 100.0,
            "base_servo_angle": self.base_servo_var.get(),
            "shoulder_servo_angle": self.shoulder_servo_var.get(),
            "elbow_servo_angle": self.elbow_servo_var.get(),
            "gripper_servo_angle": self.gripper_servo_var.get(),
            "x_distance": self.x_var.get(),
            "y_distance": self.y_var.get(),
            "theta_angle": self.theta_var.get(),
            "return_speed": self.return_speed_var.get(),
            "off_line_magnitude": self.off_line_magnitude_var.get(),
            "shooter_on": self.shooter_var.get()
        }
        
        self.send_message(msg)
    
    def update_pid(self):
        """Send PID parameters update"""
        if not self.running or not self.serial_port:
            return
        
        msg = {
            "type": "pid_params",
            "kp": self.kp_var.get(),
            "ki": self.ki_var.get(),
            "kd": self.kd_var.get()
        }
        
        self.send_message(msg)
        self.log("PID parameters sent")
    
    def center_servos(self):
        """Center all servos to 90 degrees"""
        # Set all servos to center position
        self.base_servo_var.set(90)
        self.shoulder_servo_var.set(90)
        self.elbow_servo_var.set(90)
        self.gripper_servo_var.set(90)

        # This will trigger on_control_change and send the message
        self.log("All servos centered to 90°")

        # TODO: EITHER center all servos OR retract arm
        # """Retract arm"""
        # self.x_var.set(0)
        # self.y_var.set(0)
        # self.theta_var.set(0)
        
    def sweep_for_pet(self):
        """Send command to sweep for pet"""
        if not self.running or not self.serial_port:
            return
        
        msg = {
            "type": "sweep_for_pet",
            "start_base_angle": self.start_base_angle_var.get(),
            "end_base_angle": self.end_base_angle_var.get(),
            "init_shoulder_angle": self.init_shoulder_angle_var.get(),
            "init_elbow_angle": self.init_elbow_angle_var.get(),
            "extended_shoulder_angle": self.extended_shoulder_angle_var.get(),
            "extended_elbow_angle": self.extended_elbow_angle_var.get(),
            "sweep_speed": self.sweep_speed_var.get(),
            "detection_voltage_mv": self.detection_voltage_var.get()
        }
        
        self.send_message(msg)
        self.log(f"Starting sweep for pet: {self.start_base_angle_var.get():.1f}° to {self.end_base_angle_var.get():.1f}°")
    
    def emergency_stop(self):
        """Emergency stop - set speed/magnitude to 0"""
        self.speed_var.set(0)
        self.log("EMERGENCY STOP - Speed set to 0")
        # Trigger the control change to send the update immediately
        self.on_control_change(None)
    
    def game_start(self):
        """Send game start command"""
        if not self.running or not self.serial_port:
            self.log("Not connected - cannot send game start")
            return
        
        msg = {
            "type": "game_start"
        }
        
        self.send_message(msg)
        self.log("GAME START signal sent!")
    
    def send_message(self, msg):
        """Send message to ESP32"""
        try:
            json_str = json.dumps(msg)
            # Simple format: just send JSON followed by newline
            self.serial_port.write((json_str + '\n').encode('utf-8'))
        except Exception as e:
            self.log(f"Send error: {e}")
    
    def log(self, message):
        """Thread-safe log helper (works from any thread)"""
        timestamp = time.strftime("%H:%M:%S")

        def _append():
            self.log_text.insert(tk.END, f"[{timestamp}] {message}\n")
            self.log_text.see(tk.END)

        # If we’re already on the main thread, update now;
        # otherwise defer to the main loop.
        if threading.current_thread() is threading.main_thread():
            _append()
        else:
            self.root.after(0, _append)

def main():
    root = tk.Tk()
    app = RobotControlGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()
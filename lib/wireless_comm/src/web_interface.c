#include "web_interface.h"

const char web_interface_html[] = R"=====(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Robot PID Control</title>
    <style>
        body {
            font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
            max-width: 800px;
            margin: 0 auto;
            padding: 20px;
            background: #f5f5f5;
        }
        .container {
            background: white;
            padding: 20px;
            border-radius: 8px;
            box-shadow: 0 2px 4px rgba(0,0,0,0.1);
            margin-bottom: 20px;
        }
        h1, h2 {
            color: #333;
        }
        .control-group {
            margin-bottom: 25px;
        }
        label {
            display: block;
            margin-bottom: 10px;
            font-weight: 500;
            color: #333;
        }
        input[type="range"] {
            width: 100%;
            height: 8px;
            -webkit-appearance: none;
            appearance: none;
            background: #ddd;
            border-radius: 4px;
            outline: none;
            transition: background 0.2s;
        }
        input[type="range"]:hover {
            background: #ccc;
        }
        input[type="range"]::-webkit-slider-thumb {
            -webkit-appearance: none;
            appearance: none;
            width: 20px;
            height: 20px;
            background: #007bff;
            border-radius: 50%;
            cursor: pointer;
            transition: all 0.2s;
        }
        input[type="range"]::-webkit-slider-thumb:hover {
            background: #0056b3;
            transform: scale(1.1);
        }
        input[type="range"]::-moz-range-thumb {
            width: 20px;
            height: 20px;
            background: #007bff;
            border-radius: 50%;
            cursor: pointer;
            border: none;
            transition: all 0.2s;
        }
        input[type="range"]::-moz-range-thumb:hover {
            background: #0056b3;
            transform: scale(1.1);
        }
        .value-display {
            display: inline-block;
            min-width: 60px;
            text-align: right;
            font-family: monospace;
            font-size: 16px;
            color: #007bff;
            font-weight: 600;
        }
        button {
            background: #007bff;
            color: white;
            border: none;
            padding: 10px 20px;
            border-radius: 4px;
            cursor: pointer;
            font-size: 14px;
            margin-right: 10px;
            transition: background 0.2s;
        }
        button:hover {
            background: #0056b3;
        }
        button:disabled {
            background: #6c757d;
            cursor: not-allowed;
        }
        .status {
            padding: 10px;
            border-radius: 4px;
            margin-bottom: 10px;
        }
        .status.connected {
            background: #d4edda;
            color: #155724;
        }
        .status.disconnected {
            background: #f8d7da;
            color: #721c24;
        }
        .telemetry {
            font-family: monospace;
            background: #f8f9fa;
            padding: 15px;
            border-radius: 4px;
            white-space: pre-wrap;
            max-height: 400px;
            overflow-y: auto;
        }
        .keyboard-controls {
            margin-top: 20px;
            padding: 15px;
            background: #e9ecef;
            border-radius: 4px;
            text-align: center;
        }
        .key-indicator {
            display: inline-block;
            margin: 5px;
            padding: 10px 15px;
            background: #6c757d;
            color: white;
            border-radius: 4px;
            font-family: monospace;
            min-width: 60px;
            transition: all 0.1s;
        }
        .key-indicator.active {
            background: #007bff;
            transform: scale(1.1);
        }
    </style>
</head>
<body>
    <h1>Robot PID Control Interface</h1>
    
    <div class="container">
        <div id="status" class="status disconnected">Disconnected</div>
    </div>
    
    <div class="container">
        <h2>Control Parameters</h2>
        <div style="max-width:500px;margin:0 auto">
            <div class="control-group">
                <label for="kp">
                    Kp (Proportional Gain): 
                    <span id="kp-value" class="value-display">0.020</span>
                </label>
                <input type="range" id="kp" min="0" max="0.1" step="0.001" value="0.02" 
                       oninput="updateValue('kp')" onchange="setParams()">
            </div>
            
            <div class="control-group">
                <label for="ki">
                    Ki (Integral Gain): 
                    <span id="ki-value" class="value-display">0.000</span>
                </label>
                <input type="range" id="ki" min="0" max="0.1" step="0.001" value="0" 
                       oninput="updateValue('ki')" onchange="setParams()">
            </div>
            
            <div class="control-group">
                <label for="kd">
                    Kd (Derivative Gain): 
                    <span id="kd-value" class="value-display">0.000</span>
                </label>
                <input type="range" id="kd" min="0" max="0.1" step="0.001" value="0" 
                       oninput="updateValue('kd')" onchange="setParams()">
            </div>
            
            <div class="control-group">
                <label for="magnitude">
                    Magnitude (Speed): 
                    <span id="magnitude-value" class="value-display">0.000</span>
                </label>
                <input type="range" id="magnitude" min="-1" max="1" step="0.001" value="0" 
                       oninput="updateValue('magnitude')" onchange="setParams()">
            </div>
            
            <div class="control-group">
                <label for="direction">
                    Direction (Turn): 
                    <span id="direction-value" class="value-display">0.000</span>
                </label>
                <input type="range" id="direction" min="-2" max="2" step="0.01" value="0" 
                       oninput="updateValue('direction')" onchange="setParams()">
            </div>
        </div>
        
        <div style="margin-top:20px;">
            <button onclick="getParams()">Get Current Values</button>
            <button onclick="stopRobot()" style="background:#dc3545;">STOP</button>
            <button onclick="showRangeConfig()">Configure Ranges</button>
        </div>
        
        <div class="keyboard-controls">
            <p><strong>Keyboard Controls (Manual Mode):</strong></p>
            <div>
                <span id="key-up" class="key-indicator">↑</span>
            </div>
            <div>
                <span id="key-left" class="key-indicator">←</span>
                <span id="key-down" class="key-indicator">↓</span>
                <span id="key-right" class="key-indicator">→</span>
            </div>
            <p style="margin-top:10px;font-size:14px;">Use arrow keys to control the robot</p>
        </div>
    </div>
    
    <div class="container">
        <h2>Telemetry</h2>
        <div id="telemetry" class="telemetry">Waiting for data...</div>
    </div>

    <script>
        let ws = null;
        
        function connect() {
            const wsUrl = `ws://${window.location.host}/ws`;
            ws = new WebSocket(wsUrl);
            
            ws.onopen = () => {
                console.log('Connected to WebSocket');
                document.getElementById('status').textContent = 'Connected';
                document.getElementById('status').className = 'status connected';
                getParams();
            };
            
            ws.onclose = () => {
                console.log('WebSocket connection closed');
                document.getElementById('status').textContent = 'Disconnected - Reconnecting...';
                document.getElementById('status').className = 'status disconnected';
                setTimeout(connect, 2000);
            };
            
            ws.onerror = (error) => {
                console.error('WebSocket error:', error);
            };
            
            ws.onmessage = (event) => {
                const data = JSON.parse(event.data);
                console.log('Received:', data);
                
                if (data.type === 'param_values') {
                    document.getElementById('kp').value = data.kp;
                    document.getElementById('ki').value = data.ki;
                    document.getElementById('kd').value = data.kd || 0;
                    document.getElementById('magnitude').value = data.magnitude;
                    document.getElementById('direction').value = data.direction || 0;
                    updateValue('kp');
                    updateValue('ki');
                    updateValue('kd');
                    updateValue('magnitude');
                    updateValue('direction');
                    console.log('Params updated:', data);
                } else if (data.type === 'params_updated') {
                    console.log('Params update acknowledged');
                } else if (data.type === 'telemetry') {
                    document.getElementById('telemetry').textContent = JSON.stringify(data, null, 2);
                }
            };
        }
        
        function getParams() {
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({type: 'get_params'}));
            }
        }
        
        function setParams() {
            if (ws && ws.readyState === WebSocket.OPEN) {
                const kp = parseFloat(document.getElementById('kp').value);
                const ki = parseFloat(document.getElementById('ki').value);
                const kd = parseFloat(document.getElementById('kd').value);
                const magnitude = parseFloat(document.getElementById('magnitude').value);
                const direction = parseFloat(document.getElementById('direction').value);
                const message = {
                    type: 'set_params',
                    params: {kp: kp, ki: ki, kd: kd, magnitude: magnitude, direction: direction}
                };
                ws.send(JSON.stringify(message));
                console.log('Sent params update:', message);
            }
        }
        
        function updateValue(param) {
            const value = parseFloat(document.getElementById(param).value);
            const decimals = 3;  // Always use 3 decimals for consistency
            document.getElementById(param + '-value').textContent = value.toFixed(decimals);
        }
        
        function stopRobot() {
            document.getElementById('magnitude').value = 0;
            updateValue('magnitude');
            setParams();
        }
        
        // Configuration dialog for parameter ranges
        let rangeConfig = {
            kp: { min: 0, max: 0.1, step: 0.001 },
            ki: { min: 0, max: 0.1, step: 0.001 },
            kd: { min: 0, max: 0.1, step: 0.001 },
            magnitude: { min: -1, max: 1, step: 0.001 },
            direction: { min: -2, max: 2, step: 0.01 }
        };
        
        function showRangeConfig() {
            const dialog = document.createElement('div');
            dialog.style.cssText = 'position:fixed;top:50%;left:50%;transform:translate(-50%,-50%);background:white;padding:20px;border-radius:8px;box-shadow:0 4px 20px rgba(0,0,0,0.3);z-index:1000;';
            
            let html = '<h3>Configure Parameter Ranges</h3>';
            for (const param in rangeConfig) {
                html += `
                    <div style="margin:10px 0;">
                        <strong>${param.toUpperCase()}:</strong><br>
                        Min: <input type="number" id="${param}-min" value="${rangeConfig[param].min}" style="width:60px;">
                        Max: <input type="number" id="${param}-max" value="${rangeConfig[param].max}" style="width:60px;">
                        Step: <input type="number" id="${param}-step" value="${rangeConfig[param].step}" step="0.001" style="width:60px;">
                    </div>
                `;
            }
            html += '<button onclick="applyRangeConfig()">Apply</button> ';
            html += '<button onclick="closeRangeConfig()">Cancel</button>';
            
            dialog.innerHTML = html;
            dialog.id = 'range-config-dialog';
            document.body.appendChild(dialog);
            
            // Add backdrop
            const backdrop = document.createElement('div');
            backdrop.style.cssText = 'position:fixed;top:0;left:0;width:100%;height:100%;background:rgba(0,0,0,0.5);z-index:999;';
            backdrop.id = 'range-config-backdrop';
            backdrop.onclick = closeRangeConfig;
            document.body.appendChild(backdrop);
        }
        
        function applyRangeConfig() {
            for (const param in rangeConfig) {
                rangeConfig[param].min = parseFloat(document.getElementById(`${param}-min`).value);
                rangeConfig[param].max = parseFloat(document.getElementById(`${param}-max`).value);
                rangeConfig[param].step = parseFloat(document.getElementById(`${param}-step`).value);
                
                // Update the actual sliders
                const slider = document.getElementById(param);
                slider.min = rangeConfig[param].min;
                slider.max = rangeConfig[param].max;
                slider.step = rangeConfig[param].step;
            }
            closeRangeConfig();
        }
        
        function closeRangeConfig() {
            const dialog = document.getElementById('range-config-dialog');
            const backdrop = document.getElementById('range-config-backdrop');
            if (dialog) dialog.remove();
            if (backdrop) backdrop.remove();
        }
        
        // Arrow key control for manual mode
        let keysPressed = {};
        
        function handleKeyControls() {
            let newMagnitude = 0;
            let newDirection = 0;
            
            // Check which keys are pressed
            if (keysPressed['ArrowUp']) {
                newMagnitude = 0.5;
            } else if (keysPressed['ArrowDown']) {
                newMagnitude = -0.5;
            }
            
            if (keysPressed['ArrowLeft']) {
                newDirection = -1.0;
            } else if (keysPressed['ArrowRight']) {
                newDirection = 1.0;
            }
            
            // Always update sliders to ensure they return to 0 when keys are released
            const magnitudeSlider = document.getElementById('magnitude');
            const directionSlider = document.getElementById('direction');
            
            magnitudeSlider.value = newMagnitude;
            updateValue('magnitude');
            
            directionSlider.value = newDirection;
            updateValue('direction');
            
            // Always send update to ensure values go to 0 when keys are released
            setParams();
        }
        
        // Update key indicators
        function updateKeyIndicators() {
            document.getElementById('key-up').classList.toggle('active', keysPressed['ArrowUp'] || false);
            document.getElementById('key-down').classList.toggle('active', keysPressed['ArrowDown'] || false);
            document.getElementById('key-left').classList.toggle('active', keysPressed['ArrowLeft'] || false);
            document.getElementById('key-right').classList.toggle('active', keysPressed['ArrowRight'] || false);
        }
        
        // Add keyboard event listeners
        document.addEventListener('keydown', (event) => {
            if (event.key.startsWith('Arrow')) {
                event.preventDefault(); // Prevent page scrolling
                if (!keysPressed[event.key]) {
                    keysPressed[event.key] = true;
                    handleKeyControls();
                    updateKeyIndicators();
                }
            }
        });
        
        document.addEventListener('keyup', (event) => {
            if (event.key.startsWith('Arrow')) {
                event.preventDefault();
                delete keysPressed[event.key];
                handleKeyControls();
                updateKeyIndicators();
            }
        });
        
        // Connect on page load
        connect();
    </script>
</body>
</html>
)=====";
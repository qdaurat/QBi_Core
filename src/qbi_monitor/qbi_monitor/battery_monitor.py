import serial
import time
import sys

# --- SETUP ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000
SERVO_ID = 1

def checksum(data):
    return (~(sum(data) & 0xFF)) & 0xFF

def read_voltage(ser, id):
    cmd = [0xFF, 0xFF, id, 0x04, 0x02, 0x3E, 0x01]
    cmd.append(checksum(cmd[2:]))
    ser.reset_input_buffer()
    ser.write(bytearray(cmd))
    response = ser.read(7)
    if len(response) == 7:
        return response[5] / 10.0
    return None

def get_lipo_percentage(voltage):
    if voltage >= 8.4: return 100
    if voltage <= 6.6: return 0
    return int((voltage - 6.6) / (8.4 - 6.6) * 100)

# --- MAIN EXECUTION (No Loop!) ---
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
except Exception as e:
    print(f"Error opening port: {e}")
    sys.exit(1)  # Force exit with error code

# 1. Ask for voltage ONCE
print("Checking Battery...", end="\r")
# Give the port a tiny moment to settle
time.sleep(0.1) 
volts = read_voltage(ser, SERVO_ID)

# 2. Print Result
if volts is not None:
    percent = get_lipo_percentage(volts)
    bar_len = int(percent / 5)
    bar = "█" * bar_len + "░" * (20 - bar_len)
    
    print(f"Battery Status: {volts}V  [{bar}]  {percent}%")
    
    if volts < 7.0:
        print("⚠️  WARNING: LOW BATTERY - CHARGE NOW ⚠️")
else:
    print("❌ Error: Could not read from Servo 1. Is the E-Stop ON?")

# 3. Clean up and Leave
ser.close()
sys.exit(0) # Optional: Explicitly says "I am done successfully"
import serial
import time

# --- CONFIG ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000
TARGET_ID = 12

def checksum(data):
    return (~(sum(data) & 0xFF)) & 0xFF

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)

def read_pid(servo_id):
    # Read 3 bytes starting at Address 21 (P, D, I)
    cmd = [0xFF, 0xFF, servo_id, 0x04, 0x02, 21, 0x03]
    cmd.append(checksum(cmd[2:]))
    ser.write(bytearray(cmd))
    time.sleep(0.01)
    
    response = ser.read(20)
    if len(response) > 5:
        # Scan for header
        for i in range(len(response)-5):
            if response[i] == 0xFF and response[i+1] == 0xFF:
                # P, D, I are at index 5, 6, 7
                p = response[i+5]
                d = response[i+6]
                i_val = response[i+7]
                return p, d, i_val
    return None, None, None

def write_pid(servo_id, p, d, i_val):
    # Write P, D, I to Address 21
    cmd = [0xFF, 0xFF, servo_id, 0x07, 0x03, 21, p, d, i_val]
    cmd.append(checksum(cmd[2:]))
    ser.write(bytearray(cmd))
    print(f"Updated Motor {servo_id}: P={p}, D={d}, I={i_val}")

# --- MAIN ---
print(f"Checking Motor {TARGET_ID}...")
p, d, i_val = read_pid(TARGET_ID)

if p is not None:
    print(f"Current PID: P={p}, D={d}, I={i_val}")
    
    # LOGIC: If it's jittering, LOWER the P (Proportional)
    # Default is usually 32. Let's try reducing it by roughly 25%.
    if p > 10:
        new_p = int(p * 1) 
        print(f"Jitter detected? Lowering P to {new_p} to calm it down.")
        write_pid(TARGET_ID, new_p, d, i_val)
    else:
        print("P is already very low. Check mechanical screws.")
else:
    print("Could not read motor. Check cables.")

ser.close()
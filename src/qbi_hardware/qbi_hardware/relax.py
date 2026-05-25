import serial

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000

def checksum(data):
    return (~(sum(data) & 0xFF)) & 0xFF

def relax_all_servos():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        
        # --- COMMAND STRUCTURE ---
        # 0xFF, 0xFF : Header
        # 0xFE       : Broadcast ID (talk to all servos)
        # 0x04       : Length (Instruction + Address + Data + Checksum = 4 bytes)
        # 0x03       : Instruction (Write Data)
        # 0x28       : Address 40 (Torque Enable)
        # 0x00       : Data 0 (Torque OFF)
        
        cmd = [0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x00]
        cmd.append(checksum(cmd[2:]))
        
        ser.write(bytearray(cmd))
        print("Torque disabled! All servos are now relaxed.")
        
        ser.close()
        
    except Exception as e:
        print(f"Failed to open serial port: {e}")
        print("Make sure your ROS hardware_node is NOT running (it might be locking the USB port).")

if __name__ == '__main__':
    relax_all_servos()
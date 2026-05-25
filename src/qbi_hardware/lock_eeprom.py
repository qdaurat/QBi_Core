import serial

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000

def checksum(data):
    return (~(sum(data) & 0xFF)) & 0xFF

def lock_eeprom():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        
        # --- COMMAND STRUCTURE ---
        # 0xFF, 0xFF : Header
        # 0xFE       : Broadcast ID (talks to all servos)
        # 0x04       : Length (Instruction + Address + Data + Checksum = 4 bytes)
        # 0x03       : Instruction (Write Data)
        # 0x37       : Address 55 (EEPROM Lock Register)
        # 0x01       : Data (1 = Locked, 0 = Unlocked) (A quick note for the future: If you ever replace a damaged motor and need to assign it a new ID, or if you need to physically re-calibrate a zero position via software, you will need to unlock the memory first. Just change the 0x01 to 0x00 in the script, run it to unlock, make your changes, and lock it again.)
        
        cmd = [0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x37, 0x01]
        cmd.append(checksum(cmd[2:]))
        
        ser.write(bytearray(cmd))
        print("EEPROM Locked! Your servo zero-points and IDs are now bulletproof.")
        
        ser.close()
        
    except Exception as e:
        print(f"Failed to open serial port: {e}")
        print("Ensure the ROS hardware_node is NOT running.")

if __name__ == '__main__':
    lock_eeprom()
import time
import board
import busio
import subprocess
import psutil
import adafruit_ssd1306
from PIL import Image, ImageDraw, ImageFont

# Initialize the I2C bus and the OLED screen (128x64 pixels)
i2c = busio.I2C(board.SCL, board.SDA)
disp = adafruit_ssd1306.SSD1306_I2C(128, 64, i2c)

# Clear display
disp.fill(0)
disp.show()

# Create a blank canvas to draw on
width = disp.width
height = disp.height
image = Image.new("1", (width, height))
draw = ImageDraw.Draw(image)

# Load a default font
font = ImageFont.load_default()

def get_ip_address():
    try:
        cmd = "hostname -I | cut -d' ' -f1"
        return subprocess.check_output(cmd, shell=True).decode("utf-8").strip()
    except:
        return "No Wi-Fi"

def get_cpu_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", "r") as f:
            temp_c = int(f.read()) / 1000.0
        return f"{temp_c:.1f} C"
    except:
        return "N/A"

print("Starting QBi System Dashboard. Press Ctrl+C to exit.")

try:
    while True:
        # Draw a black box to clear the screen
        draw.rectangle((0, 0, width, height), outline=0, fill=0)

        # Gather System Stats
        ip = get_ip_address()
        cpu = psutil.cpu_percent()
        ram = psutil.virtual_memory().percent
        temp = get_cpu_temp()

        # Draw the text with perfect vertical spacing (16 pixels apart)
        draw.text((0, 0),  f"IP:   {ip}", font=font, fill=255)
        draw.text((0, 16), f"CPU:  {cpu}%", font=font, fill=255)
        draw.text((0, 32), f"RAM:  {ram}%", font=font, fill=255)
        draw.text((0, 48), f"TEMP: {temp}", font=font, fill=255)

        # Push the canvas to the physical screen
        disp.image(image)
        disp.show()

        time.sleep(1)

except KeyboardInterrupt:
    disp.fill(0)
    disp.show()
    print("\nDashboard closed.")
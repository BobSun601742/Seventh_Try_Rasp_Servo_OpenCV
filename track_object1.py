from picamera2 import Picamera2
import RPi.GPIO as GPIO
import time
import argparse
import cv2
import numpy as np

# Arguments as per Task 6 usage [cite: 296]
parser = argparse.ArgumentParser()
parser.add_argument('--tim', type=int, default=10)
parser.add_argument('--delay', type=float, default=0.5)
parser.add_argument('--delta', type=float, default=0.5) # Gain [cite: 214]
parser.add_argument('--debug', action='store_true')
args = parser.parse_args()

# Hardware Setup
GPIO.setmode(GPIO.BOARD)
PWM_PIN = 36
GPIO.setup(PWM_PIN, GPIO.OUT)
pwm = GPIO.PWM(PWM_PIN, 50)
current_dc = 7.5 # Start at midpoint
pwm.start(current_dc)

picam2 = Picamera2()
picam2.start()

# Ratio from Task 5 calibration
RATIO = 0.05556

try:
    start_time = time.time()
    while (time.time() - start_time) < args.tim:
        # 1. Fast capture to memory [cite: 15]
        frame = picam2.capture_array("main")
        
        # 2. Identify "Blue" Object (Task 6 prelab logic)
        hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, np.array([100,100,20]), np.array([130,255,255]))
        mask = cv2.GaussianBlur(mask, (5,5), 0)
        M = cv2.moments(mask)
        
        if M["m00"] > 0:
            cX = int(M["m10"] / M["m00"])
            # Calculate angle from center (assuming ~62 deg FOV)
            angle_error = (cX - (frame.shape[1]/2)) * (62.0 / frame.shape[1])
            
            # 3. Apply control formula 
            change = args.delta * angle_error * RATIO
            current_dc += change
            
            # Constraints [cite: 256]
            current_dc = max(4.2, min(11.8, current_dc))
            pwm.ChangeDutyCycle(current_dc)
            
        time.sleep(args.delay)
finally:
    picam2.stop()
    pwm.stop()
    GPIO.cleanup()

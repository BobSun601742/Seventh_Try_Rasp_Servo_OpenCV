import cv2
import argparse
import math
import time
import numpy as np
import RPi.GPIO as GPIO
from picamera2 import Picamera2

# Command Line Arguments:
parser = argparse.ArgumentParser()
parser.add_argument("--tim", type = float, default = 10)
parser.add_argument("--delay", type = float, default = 0.5)
parser.add_argument("--delta", type = float, default = 0.5)
parser.add_argument("--debug", action = "store_true")
args = parser.parse_args()

run_time = args.tim
delay = args.delay
alpha = args.delta
debug = args.debug

# GPIO Setup:
GPIO.setmode(GPIO.BOARD)

PWM_pin = 36
freq = 50
GPIO.setup(PWM_pin, GPIO.OUT)
pwm = GPIO.PWM(PWM_pin, freq)

DUTY_min = 2.5
DUTY_max = 12.5
current_duty = (DUTY_min + DUTY_max) / 2
ratio = (DUTY_max - DUTY_min) / 180.0
pwm.start(current_duty)

# Camera Setup:
camera = Picamera2()
camera.start()
time.sleep(2)

# Main Function Determining Deviation:
def get_hallway_angle(image):
	height, width = image.shape[:2]
	image_center = width // 2
	# Grayscale + Canny:
	gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
	edges = cv2.Canny(gray, 85, 172)
	# ROI Mask: Keep Bottom and Two Sides
	mask = np.zeros_like(edges)
	vertical_keep_ratio = 0.4 # Only select this ratio from bottom
	mask[int(height * (1 - vertical_keep_ratio)):height, :] = 255
	center_keep_ratio = 0.3 # Keep this ratio of image of left&right
	mask[:, int(width * center_keep_ratio): int(width * (1 - center_keep_ratio))] = 0 
	edges = cv2.bitwise_and(edges, mask)
	# HoughLines Detection:
	lines = cv2.HoughLinesP(
			edges,
			rho=1,
			theta = np.pi/180,
			threshold = 50,
			minLineLength = 100,
			maxLineGap = 30
	)
	# Filter out Edges: The Wall-Line is the one with max length
	left_x = None
	right_x = None
	left_y = None
	right_y = None
	maxlens_left = 0
	maxlens_right = 0
	if lines is not None:
		for line in lines:
			x1, y1, x2, y2 = line[0]
			if x2 - x1 == 0:
				continue
			if y1 > y2:
				temp1 = x1
				temp2 = y1
				x1 = x2
				y1 = y2
				x2 = temp1
				y2 = temp2
			slope = (y2 - y1) / (x2 - x1)
			if abs(slope) < 0.5:
				continue
			# Distinguish Left and Right Bound:
			if slope < 0:
				lens = math.sqrt((x2-x1)**2 + (y2-y1)**2)
				if lens > maxlens_left:
					maxlens_left = lens
					left_x = x2
					left_y = y2
			if slope > 0:
				lens = math.sqrt((x2-x1)**2 + (y2-y1)**2)
				if lens > maxlens_right:
					maxlens_right = lens
					right_x = x2
					right_y = y2
	# Compute Deviation:
	if left_x is None and right_x is None:
		return None
	if left_x is not None and right_x is not None:
		center_x = (left_x + right_x) // 2
	elif left_x is not None:
		center_x = left_x
	else:
		center_x = right_x
	dx = center_x - image_center
	normalized_error = dx / (width / 2)
	image_angle = normalized_error * 30
	return image_angle

# Main Loop:
start_time = time.time()
cur_time = start_time
mesg_time = start_time
filtered_error = 0
Kp = 0.8
MAX_ANGLE = 30

try:
	while(start_time + run_time > cur_time):
		time.sleep(0.001)
		cur_time = time.time()
		if(mesg_time + delay < cur_time):
			mesg_time = cur_time
			image = camera.capture_array("main")
			error = get_hallway_angle(image)
			if error is not None:
				error = max(min(error, MAX_ANGLE), -MAX_ANGLE)
				if abs(error) < 1:
					error = 0
				filtered_error = alpha * error + (1 - alpha) * filtered_error
				servo_angle = Kp * filtered_error
				new_duty = current_duty + servo_angle * ratio
				new_duty = max(min(new_duty, DUTY_max), DUTY_min)
				current_duty = new_duty
				pwm.ChangeDutyCycle(current_duty)
			if debug and error is not None:
				print("Raw Error:", round(error,2))
				print("Servo Angle:", round(servo_angle,2))
				print("------------------")
finally:
	camera.stop()
	pwm.stop()
	GPIO.cleanup()

import RPi.GPIO as GPIO
import time
import argparse

# Command Line
parser = argparse.ArgumentParser()
parser.add_argument("--low", type = float, default = 2.5)
parser.add_argument("--upp", type = float, default = 12.5)
parser.add_argument("--debug", action = "store_true")
args = parser.parse_args()
low = args.low
upp = args.upp
debug = args.debug

#GPIO Setup
GPIO.setmode(GPIO.BOARD)
PWM_pin = 36
freq = 50
GPIO.setup(PWM_pin, GPIO.OUT)
pwm = GPIO.PWM(PWM_pin, freq)
pwm.start(low)
time.sleep(1)

# Main Loop
try:
   duty = low
   step = 0.5
     
   while duty <= upp:
      if debug:
         print(f"Setting duty cycle to: {duty}")

      pwm.ChangeDutyCycle(duty)
      time.sleep(1)

      duty += step
finally:
   pwm.stop()
   GPIO.cleanup()
# Firmware & Simulations

## Main Files

- [`final_code/`](final_code/final_code.ino): This is the final flight code that actually flew on the rocket. It has the countdown sequence, launch and apogee detection and opens the fairings.
- [`baro_auto_test/`](baro_auto_test/baro_auto_test.ino): To make sure that the barometer wasn't faulty to make sure launch and apogee detection worked for the recovery system, I knew I needed a way to test it to prove its reliability before flying anything. It gets live data from the barometer and then logs the telemetry data. 
- [`apogee_sim.py`](apogee_sim.py): I wanted to make sure that the backup timer for the parachute deployment was as accurate as could be, and so the simulation uses the rocket's final weight and total thrust from the engines to calculate a predicted apogee, which was around 75-80 meters.
- [`flight1_compare.py`](flight1_compare.py): After the flight, this compares what the barometer measured with the simulation on one motor and on two motors.
- [`flight1_make_flight_csv.py`](flight1_make_flight_csv.py): This turns the raw flight log into the cleaned up flight data, with time counted from liftoff.

The Python scripts need the "numpy" dependency installed to run the simulations. 

## Wiring

<p align="center"><img src="../../build-process/photos/sled_wired.jpg" width="360" alt="The electronics sled with the Teensy and barometer wired up"></p>

The wiring for this project was quite simple, mainly just using the Teensy's I2C ports and other GPIO pins to connect and get data from the servos and barometer. The final wiring and flight computer configuration had no issues, and even after the launch's crash and fire it still worked and I managed to salvage all the parts. 

I used a BMP581 barometer which is a typical barometer used in hobbyist aerospace applications, and I made sure to test the barometer to see how accurate it was and it came accurate to the nearest 3 inches when testing it, which was more accurate than I needed anyways.

These are the exact connections I used:

| Component | Connection |
|---|---|
| BMP581 barometer | I2C Ports, pins 18 and 19  |
| Tip latch servo | pin 5 GPIO |
| Base latch servo | pin 6 GPIO |
| Buzzer | pin 2 GPIO |
| SD card | the Teensy's SD slot |

## How the sequence works

I tried to make the code and hardware as easy as possible to be turned on when the rocket was fully assembled since it was tedious to disassemble everything to get code fixes in or to turn on the rocket.

So I settled on using a power switch with a cut out on the body tube to access it, that once turned on would start the flight code on its own and go through steps and check along the way. To know what was going on with the rocket I installed a piezo buzzer that would have different beeps that signaled different steps the rocket was taking, including terminal count as well as a status check once turned on.

1) Once powered on both latches lock to make sure the fairings are shut, and the buzzer would beep 3 times to signal that the barometer and SD card are okay and no faults detected.
2) After those checks, the rocket would then do nothing basically for 10 seconds that would allow me to back away from the rocket before terminal count. Then it would proceed to terminal count with a beeping countdown of 3-2-1. Then it would beep once more playing a launch signal which I made it to be my cue to hit launch.
3) After launch, the flight computer would look for the launch detection all the way up to apogee. Once apogee is detected, both latches would let go and the fairings split open.
4) If the computer never sees a launch, a backup timer opens the fairings just in case the barometer had a fault mid flight.
5) After landing, the buzzer would then beep every 2 seconds so I could find it easier, if it were to drift away or go some place else

To test the code I used the Arduino IDE and Teensyduino and I only needed to download SparkFun's BMP581 library so the Teensy could talk to the barometer.

## AI Transparency

Since I'm still learning how to code in C++ and Python, I used AI coding tools to help code the final flight code and simulations get flight ready. However, I came up with every idea of the steps that the computer would take during launch, launch and apogee detection, the safety features, and all the tests and simulations to verify everything was good to launch. 

In the very beginning of this project, I had coded the very rough idea of the flight code where it would mainly just beep during terminal count and look for a launch through the barometer's data. Beyond that AI had to help since the learning curve was too high to get a rocket ready to launch, in the few months it took to make the rocket. I've made sure to ask the tools I used how it got the data, how accurate its simulations were, along with what parts of the code did what, so I could gain an understanding regardless of my skill set. 


For some more explanation on how AI was used with other applications than software, view: [How I used AI](../../README.md#how-i-used-ai).

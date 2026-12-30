# Day of the flight - Dec 7, 2026

[Click here to view a deeper analysis on this project](../../build-process/project-report.md).

## Overview

During ignition one out of the two motors didn't light which caused the rocket to really just be a missile. It crashed around 2.5 seconds after liftoff and caught fire during flight and crash landed into some grass.

Cool thing though is that the flight computer worked the whole time and recorded data throughout the fire, and in the flight log it shows barometer data with the rising temperatures and air pressure as the fire was directly in front of the barometer. Even after the fire I managed to salvage all the parts used and the barometer and Teensy microcontroller still work fine.

![Flight 1, from the pad to the crash](key_frames/sequence_strip.jpg)

## What happened

1. Upon ignition, only one out of two motors lit, however both of the igniters fired. The leading theory on why it never ignited is a common issue in rocketry, and it's just that one motor never caught the igniter's spark.
2. As a result of the unbalanced thrust, the rocket tipped immediately. Later I ran a simulation, and it showed that one motor didn't provide enough thrust for the rocket to remain stable or gain altitude. This caused the rocket to ascend too slowly which also means the fins were not able to keep the rocket straight. So instead it flew sideways for 6 meters and hit the ground and had a rapid unscheduled disassembly.
3. After the flight I led an investigation, where I found out it had caught fire mid air, and not on impact. When a D12-0 burns out, it shoots out hot gas forward (as it's built to light a second stage). But that blast set the printed motor mount on fire and you can even see flames on the side of the rocket. [Click here to see the rocket on fire mid air](key_frames/09_T+18.1s_flame_on_side_in_dive.jpg).
4. Once it impacted the ground, it kept burning until I put the fire out, and the fire weakened the body tube which caused it to break apart into different pieces.
5. Even after the fire and impact, it was somewhat still in one piece, with only the aft section being torn off. [Click here to see the wreckage](inspection/crash_site_photo.jpg).

## The investigation

The flight computer beeps during the countdown with a piezo buzzer to mainly signal the rocket's condition and terminal count. The beeps happen every second until launch, and with those beeps, it let me line up the data and the video to within 0.01 seconds.

The data also matched a rocket my weight with only one motor instead of two:

| After liftoff | Measured | Simulated with 1 motor | Simulated with 2 motors |
|---|---|---|---|
| 1.35 s | 6 meters high | 7 meters | 22 meters |

The code used to find the predicted height with different thrust: [`flight1_compare.py`](../Firmware%20%26%20Simulations/flight1_compare.py).

## What worked

- The flight computer counted down, didn't fake a launch and kept logging through the crash and the fire.
- The backup timer still opened the nose however on the ground, which was a passive safety feature that worked.
- The thrust puck kept the fire away from the electronics, in which they came out undamaged.

## Questions I still have

- It's still somewhat unclear why the second motor didn't light. The conclusion is that the igniter wasn't touching the propellant after the plug went in, and the investigation shows that its plug was still in the nozzle with a melted base and not tip. ([photo](inspection/4_igniter_plugs_new_vs_dud.jpg)). It still isn't clear but that is the leading theory as of right now. 
- What happened to the unlit engine's propellant? It's a major question since a lot of it is gone, which at first I had thought it had ignited. But it was probably lit slowly from the front by the fire which makes more sense.


## Files

- [Full investigation](investigation.md): View the full investigation which has the timeline, the data, what I found taking it apart, and what I still don't know.
- [`raw_log.csv`](raw_log.csv): This is the flight's data log
- [`flight.csv`](flight.csv): This is the data that is more cleaned up, that was later used to line up frames.
- [`flight_readable.csv`](flight_readable.csv): The same flight data, but easier to read. Time is seconds after liftoff (negative means before it), altitude is meters above the ground, vertical speed is in meters per second, and the last column notes what was happening, like the GO tone or the impact. It's cut off before the fire's heat started throwing off the barometer.
- [`key_frames/`](key_frames/): These are frames from the launch video
- [`inspection/`](inspection/): Some photos from the crash site and taking it apart.
- [`crash_site_photo.jpg`](inspection/crash_site_photo.jpg): This is the rocket right after the fire was out
- [Firmware & Simulations](../Firmware%20%26%20Simulations/): This is the flight code that flew, the barometer test and the Python simulations

# Flight 1 investigation

[Click here to see the overview of the flight](README.md) 
## The conditions

I launched on Dec 7, 2026 at about 4:14 PM at Ryan Park in Westminster, Colorado. When picking a place to launch I made sure it was a safe place away from people, trees, buildings and anything else flammable.

The wind was about 2 miles per hour with gusts up to 5 miles per hour, so it was pretty much a calm day to launch. 

The rocket weighed 710 grams with both D12-0s loaded, stood on its own fins, and both igniters were wired to one launch controller. One thing I never did before flying was measure the balance point, which I'll do next time, to make sure the rocket has more of a chance flying straight. Though the heavy avionics and other flight hardware was kept towards the nose of the rocket, but without any simulations it's hard to say. 

## Lining up the video and the data

The first problem was that the video and the flight log each have their own clock, so I couldn't just compare them. But the easiest way was using the countdown beeps to line the video up with the flight data. After matching the two pieces of data together, it was accurate to the 0.01 seconds, which meant I could put every frame of the video next to what the barometer was reading at that moment.

Below is a table that matches the flight data and video to gain an understanding of what happened:

| Seconds from liftoff | What I saw | What the flight computer logged |
|---|---|---|
| -1.3 s | You can hear the GO tone, which means the countdown finished and it's time to launch. | It opened its launch window and started watching the barometer for a launch. |
| -0.4 s | A puff of smoke comes out of the base and you can hear the motor ignite, so at least one motor lit. | The rocket hasn't moved yet. |
| 0 s | The rocket lifts off, but slower than it should. | The altitude starts climbing but slower than expected, that of one motor, which the video also shows. |
| 0.3 s | It's already leaning left, pushed over by the one motor that's off center, as it didn't light up. | It was climbing, but really slowly still. |
| 1.4 s | It's flying sideways and the nose starts pointing back down, and even at me for a second. | It hit its highest point at 6 meters up. |
| 1.7 s | There's a flash at the tail as the motor burns out and the noise stops. | It was already on its way back down. |
| 1.8 s | Flames come out of the side just ahead of the fins, so it was on fire before it even landed. | No fire can be seen in the flight data, since the fire hadn't reached the barometer yet. |
| 2.5 s | It hits the ground.|
| 8.7 s | | Its launch window closed without ever seeing a launch, because the rocket never got high or fast enough. |
| 13.2 s | | The altitude reading dropped, which was the fire's heat reaching the barometer and not the rocket moving. |
| 14.4 s | | The backup timer opened the fairing, even though the rocket was already lying on the ground. |
| about 43 s | Through the fire it was still in one piece. | The computer was still logging through all of it. |

## Was it really only one motor?

Watching the video, it was obvious something was wrong, but I wanted proof that it was only one motor and not something else. So I wanted a simulation done to really see what the cause could have been. ([`flight1_compare.py`](../Firmware%20%26%20Simulations/flight1_compare.py)) The simulation compares the 710 gram rocket on one motor and on two, and compared both to what the barometer actually measured:

| Seconds from liftoff | Measured | Simulated 1 motor | Simulated 2 motors |
|---|---|---|---|
| 0.5 s | 2.6 m | 1.2 m | 3.2 m |
| 1.0 s | 4.5 m | 4.3 m | 12.9 m |
| 1.35 s | 6.0 m | 7.0 m | 21.9 m |

By 1.35 seconds it should've been at 22 meters with both motors, but it only made it to 6 meters, which lines up way better with one motor. It isn't a perfect match since the barometer can be about 1 meter off while moving and the rocket was flying sideways for most of it but it was clear enough to make a consensus.

## What the flight computer did

The flight computer only counts a launch once the rocket is above 15 meters and climbing faster than 10 meters per second. This was mainly a safety thing built into the code so the parachute wouldn't open if the computer had a fault and mistakenly detected a launch. But the rocket never got past 6 meters, so it didn't even think it had launched, which is actually what it should do. Since it never saw a launch, the backup timer opened the fairing at the end of its window instead, well after the rocket was already on the ground.

The best part is that the barometer and SD card kept logging through the crash and the fire. The readings after 13 seconds weren't from the rocket moving, and instead it was the heat from the fire that caused the barometer to produce false readings.

## The forensic investigation

I took the rocket apart a couple days later to see what the fire did and to figure out why one motor never lit.

The first thing I checked was the motor that didn't light. Its igniter had fired, but my printed igniter plug was still stuck in the nozzle, and melted at its base. On the left is a new plug, and on the right is the one from the dud motor. As seen in the photo, the tip of the plug isn't even melted meaning the motor never fired, but instead the base was melted, probably from the plume of hot gas from the motor that did light.

<p align="center"><img src="inspection/4_igniter_plugs_new_vs_dud.jpg" height="320" alt="A new igniter plug next to the plug from the motor that didn't light"></p>

Both motors were burned through at the front, and even the one that never lit still had some propellant left, but a lot of it was gone, which I still can't fully explain.

<p align="center"><img src="inspection/3_nozzles_aft_view.jpg" height="320" alt="Both motor nozzles from behind"></p>

The 3D printed motor mount had melted and was caked in ash, and the fins melted right onto it. The body tube burned all the way through just above the mount. You can tell it burned and didn't tear because the edge is charred instead of ripped, and the two vent holes that were in that part of the tube were completely gone. Go look at the finished rocket photo and then the one below, and you'll see that the vent section is missing, as it completely burned mid flight.

<p align="center"><img src="inspection/2_fin_section_top_edge_burned.jpg" height="320" alt="The burned top edge of the fin section"></p>

The thrust puck had one melted spot, right above the motor that fired. But above the puck, where the electronics were, the inside of the tube had minimal ash and charring, and the flight computer came out fine. So the puck did exactly what it was supposed to do.

<p align="center"><img src="inspection/5_bay_tube_inside_clean.jpg" height="320" alt="Inside the electronics bay tube, still clean above the thrust puck"></p>

After the fire was out and I moved it, the rocket came apart into three pieces which was the fairing half, the upper body tube and the fin section.

<p align="center"><img src="inspection/1_three_pieces_after_moving_16-19-40.jpg" height="320" alt="The rocket in three pieces after being moved"></p>

## Conclusion

With everything I investigated the story makes sense. Only one motor lit, and that motor sits 15 millimeters off the rocket's center, so its thrust pushed the rocket sideways right away. With half the thrust it was only going about 5 meters per second, way too slow for the fins to keep the rocket straight. So it went up about 6 meters sideways and came back down.

From looking at the video, the fire started in the air, and not on impact. At 1.7 seconds the motor burned out, and since a D12-0 is built to light a second stage, it blew hot gas forward into my printed mount and set it on fire. That's the flame you can see coming out of the side in the video and pictures, almost a second before it hit the ground. That same blast is probably what made the one melted spot on the puck, since the other motor never fired to make one.

The reason that the body tube caught on fire, might have been the vent holes I made. I had cut out one 1.5 inch hole, and another smaller 1 inch hole to vent out the hot gas the motors would produce. The smaller hole I had kept some of the cardboard from the body tube exposed and not fully cleaned it out. That exposed cardboard probably acted as kindling and is what caused the flame to catch rather than just venting out. 

## What I still don't know

One main question is where the unlit motor's propellant went. I think the fire lit it slowly from the front, and since the front was already exposed, the pressure never built up enough to push the plug out, or fully ignite the motor. Some of it might have also just crumbled after getting soaked when I put the fire out as well.

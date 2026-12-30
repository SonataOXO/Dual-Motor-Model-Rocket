# Project report

If you'd like the engineering specs of the rocket, view the [engineering report](../analysis/engineering-details.md) instead. 

If you'd like to see what happened on the day of the flight, view the [flight report](../analysis/flight-day/README.md) instead.

<p align="center"><img src="photos/finished_rocket.jpg" width="320" alt="Finished rocket"></p>

## Where it started

Work on this had started around September of 2026, when I began designing a foldable landing leg system inspired by the SpaceX Falcon 9 rocket. I started with just the legs because I wanted to build an autonomous landing rocket later on, and landing legs seemed like an easy place to start.

I prototyped many versions, but I kept running into the same problem; locking the legs once they deployed. After about a month, I realized the learning curve for autonomous landing was a bit too high for a first build, so I instead planned on making a model rocket with custom electronics and avionics, to learn as a start.

Next, I spent about a month on actuated fairings, and started with two fairing halves driven by one servo and a custom horn designed to push them in opposite directions. It seemed promising at first, but the assembly got complicated fast, and fully actuated fairings felt like overkill just for a recovery system. The goal for the actuated fairing systems was to use them as drag brakes, as each fairing could be moved to slow down the vehicle, and change its orientation. 

But later I designed a much more simple recovery system. The goal now was to keep the fairings closed on ascent, and open them autonomously at apogee. I added hooks on the fairings for rubber bands to act like springs and have them open. To keep them shut on ascent, I designed a two part servo locking mechanism.

- **Base lock:** A 3D printed pin driven up by a gear from a servo in the bottom bay, which would slide into a hole in the fairings to lock both halves together. That held great on ascent, except for a small gap left at the tip, which can be seen in photos below.
- **Tip lock:** After realizing the negative implications of a gap during ascent, I added a second lock, with a male/female latch at the tip of the fairings. This second lock also worked wonderfully to keep both fairings closed fully shut until apogee, and released when disengaged.

To detect apogee, I used a barometer/altimeter to measure pressure and altitude and gave that data to a Teensy 4.1 microcontroller. The flight code would then trigger both locks to open at apogee once detected, all by itself.

In the end, it went from a self landing concept to a much more achievable rocket, that was meant to prove recovery systems before moving on to thrust vector control, landing legs, and grid fins. So lesson learned was: prove underlying systems first before moving to the (fun) technical ones.

The prototypes and concepts are in [`concepts`](cad/concepts/), if you'd like to check those out. Other prototypes and designs are in the CAD folder

## Designing and testing

Almost everything hardware wise was 3D printed in PLA and PETG on a Bambu Lab A1 printer. I chose them mainly because they were cheap enough to prototype with, and still strong enough to be used in flight. I designed the CAD models in Fusion 360 and TinkerCAD, and got help from AI tools to make some designs lighter or fix errors that came up during testing. For a more detailed look at what I used AI for, see [How I used AI](../README.md#how-i-used-ai).

Most of the issues during the design phase came from the learning curve rather than from pushing design limits. The part I had the most trouble with was the fairings, since they were one of the most complex pieces of the rocket to design.

Designing the main systems, like the avionics bay and the servo bay/recovery system, had a few constraints I had to plan around. Since the -0 motors send hot gas forward, I added a thrust puck, which is just a solid disc that blocks the hot gas from reaching the top. For the avionics bay, the BT-80 is only about 2.5 inches wide on the inside, so I had to work out different layouts for the protoboards and the flight computer so nothing hit the tube while sliding in. I actually had to make the electronics sled thinner and offset it from the original design, because a capacitor that was too big hit the inside of the body tube and kept it from going in. The fairings also had to be light enough, but still big enough on the inside to hold a parachute sized for the rocket's weight.

## The Systems

### Fairings and Recovery

For the fairings, I took inspiration from the Falcon 9 once more, but also decided on the shape by trying to get the most amount of volume, for the parachute, and kept lightweight. To integrate the locking mechanism with the fairings, it took 22 versions before the flight ready version was made. 

It took so many versions because the tolerances of the tip lock had to be made where the fairings would sit tight once closed, and there were other tolerance issues with getting the locking mechanism on the fairings. 

The base lock would slide the pin up and down to open and close the fairings, where the tip lock would swing the male part of the mechanism up and down that would be held by the female side of the mechanism. 


<p align="center">
  <img src="photos/nose_servo.jpg" height="380" alt="The test article for the tip latch">
  &nbsp;&nbsp;
  <img src="cad/images/tip_latch.png" height="200" alt="The tip latch: hanging open, swinging up, locked">
</p>
<p align="center"><sub>This is the test article where the tip lock mechanism was tested that holds the fairings closed at the top.</sub></p>

<p align="center">
  <img src="photos/fairing_closed.jpg" height="380" alt="Fairing half closed, this was before the tip latch was added.">
  &nbsp;&nbsp;
  <img src="photos/fairing_open.jpg" height="380" alt="Fairing open, both halves swung out">
</p>
<p align="center"><sub>This was the fairing test, before the tip latch was added. See the gap at the tip of the fairings.</sub></p>

[Watch the fairing deploy bench test](https://drive.google.com/file/d/1ktsWxVw3KF3fL7Q_ZBG8_dAXsuTY_S6G/view)

### Flight computer

To make parachute deployment autonomous, and record data for later flights, a Teensy 4.1 and a BMP581 barometer/altimeter were used to make the flight computer. I soldered them onto protoboards and used jumper wires to connect everything. I also used a 7.4 volt Li-Po battery to power it, with a switch to power the system on. 

In the firmware, whenever the flight computer is powered on, it runs a check to see if the fairings are closed, and all systems are healthy. If so it proceeds to terminal count and powers a piezo buzzer to audibly sound the countdown. I needed a countdown I could hear so I could time my launch with the emergency backup timer. That timer opens the fairings if apogee isn't detected, and it starts whether a launch is detected or not, so I had to launch within a certain window for it to open the fairings right around the simulated apogee. 

When it's powered on, the flight computer's main job is to read data from the altimeter and use the change in height over time to calculate its speed and detect a launch. Once a launch is detected it then looks for an apogee by seeing a declining speed and drop in height. Safety systems were also added in the code, such as not triggering launch detection as it was hardcoded to trigger only if it went 15 meters or higher. 

For simplicity I had it on a rack that was 3D printed to hold all this together, and was made in sections so it could be easily removable. Together the flight computer is quite simple, but is able to provide the compute needed to trigger an autonomous parachute deployment, which I had tested on the ground countless times to prove reliability along with redundancy. 

<p align="center">
  <img src="photos/flight_computer_prototype.jpg" height="380" alt="The flight computer on its protoboards">
  &nbsp;&nbsp;
  <img src="photos/sled_wired.jpg" height="380" alt="The electronics sled, wired up">
</p>
<p align="center"><sub>First version of the computer is on the left, versus the finished computer on the right.</sub></p>

The code and wiring details are in [Firmware & Simulations](../analysis/Firmware%20%26%20Simulations/).

### Motor mount and Fins

I used two Estes D12-0s because the final weight of the rocket ended up at 710 grams (It was supposed to be 620 grams), and there wasn't a single motor with enough thrust that I could actually just go buy. I went with the -0 version, which has no delay and no ejection charge, because I didn't want the black powder charge blowing into and wrecking anything up front, like avionics or the recovery system. That's why for recovery I opted for the autonomous parachute deployment via the servos. In the end, that ended up not mattering as the burnout blast set the rocket on fire anyways.

Usually in model rocketry, the motor mount is made from card stock and cardboard tubes. I 3D printed mine instead mainly because it was easier to print than to buy the materials. By keeping it in house I could design both motor mounts, the fin guides and the bulkhead as one piece. The traditional way would've been lighter, and as it turned out it also wouldn't have caught fire.

The mount holds the two D12-0s 30 millimeters apart, and lines up the three fins, which slide through the pre cut slots in a BT-80 tube into guide tabs on the mount. I copied the fin shape from an older rocket of mine, so they reach about 2 inches past the bottom of the tube and the rocket stands on its fins with the motors off the ground. An aft ring bolts on from behind with 4 M3 screws to hold the bottom of the fins and motors, and a 3D printed disc which I call a thrust puck, sits above it to keep heat away from the electronics, during the motors burn out.

It took around 5-6 versions to get the fit right and all the design elements I wanted in. The motors were either too loose and slid out, or too tight to get in, until I found the fit of 24.15 millimeters for the hole. From this hardware section, the fins ended up being the heaviest thing at 75 grams total, which might have shifted the center of gravity and pressure down a little.

To see this, go to [the CAD folder](cad/README.md#failed-prints).

<p align="center"><img src="cad/images/motor_mount.png" width="520" alt="The motor mount that flew (v5.1)"></p>

## Launch day (Dec 7, 2026)

I launched at Ryan Park in Westminster, around 4pm, with weather not being an issue, but there was still snow on the ground, however the wind was only about 2 miles per hour. 

Unfortunately, it failed. Only one of the two motors lit, so the rocket tipped over right after liftoff, made it about 6 meters instead of around 75 to 80, and it crashed around 2.5 seconds later. During the flight it caught fire from the burnout of the motor, which melted plastic, and burned the body tube.

Even with the crash, it was one of the most fun launches I've had, even with previous successful model rocket launches.

[Click here to see the full day of the flight](../analysis/flight-day/README.md)

## What I learned

1. Always print a test piece first instead of guessing tolerances for the hardware.
2. Whatever sits in front of a motor can't be flammable. Meaning either fire proof things, or opt for fiberglass instead of plastic.
3. Always start simple for hardware, as the rubber band and servo lock fairings worked way better than the direct servo actuated ones to open them.
4. With two motors always check that each igniter is actually touching the propellant and not just that it has continuity with the launch controller.
5. Use a launch rod or rail. The NAR, a model rocketry organization, says to use one anyways, and it would've kept the rocket pointed up for longer.
6. Log everything and film with sound, as the countdown beeps are what let me sync the data to the video. I did this, and without it the investigation would've been much harder to put together.

## Failed additions

Before even building this rocket, I had ideas of hardware that I thought would be cool and would resemble real life rockets. Landing legs and grid fins from the Falcon 9, as well as servo actuated fairings, that of Rocket Lab's Neutron rocket.

### Grid fins

I built servo driven grid fins way before this rocket had even been thought of, back when it was going to be a self landing rocket. If I did this again, I might add them, however they came to be 600 grams, just by themselves for 3 grid fins, servos, and the housing. Though I don't have STL files or the reports for this build I do have a video below which shows them working, as I prototyped them.

[Watch the grid fins video](https://drive.google.com/file/d/1GfPi9xNdWJ0vH4MjR0qnDVK0MWPIhm8j/view) (on Google Drive)

### Landing legs

These were the first thing I worked on, when starting this rocket, and I got the idea from the Falcon 9, with a telescoping pole. But I couldn't get them to lock once they deployed, so I cut them to keep the project small enough to actually finish and fly. I think after proving the recovery system once more, I have a separate idea for landing legs that I might implement on my next rocket. Below are the rough prototypes of the ones I built.

- [Landing leg](cad/miscellaneous-hardware/landing_leg.stl)
- [Telescoping pole](cad/miscellaneous-hardware/telescoping_pole.stl)

### Servo actuated fairings

Though I don't have the files still of this design, the idea is simple on paper. One servo drives both fairings at the same time, directly attached to it with linkages and a custom horn that allows these links to move at the same time, but in opposite directions. 

This was the first fairing actuation design, and was going to be driven first with a belt. But then I built it with a horn and linkages that would drive the fairings in opposite directions. It worked on smaller bench tests, but about 1 millimeter of shifting and looseness in the links added up to around 35 millimeters of a gap at the tip, so the halves wouldn't stay shut, and it would also fail to open consistently. I switched to rubber bands that pull the fairings open and servos that only have to lock them shut instead as it was much simpler in practice and had less issues of a gap at the tip.

## Sources

- Estes D12-0 specs: https://estesrockets.com/products/d12-0-engines
- D12 thrust curve, ThrustCurve.org: https://www.thrustcurve.org/simfiles/5f4294d20002e900000004ea/
- NAR Model Rocket Safety Code: https://nar.org/ModelRocketSafetyCode

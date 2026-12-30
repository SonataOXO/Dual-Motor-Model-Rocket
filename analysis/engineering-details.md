# Engineering details

## Rocket Specs

| | |
|---|---|
| Body tube | BT-80, 457 mm long, 66.0 mm Outer Diameter, 65.0 mm Inner Diameter |
| Nose fairing | 2 halves, 254 mm long |
| Overall length | ~816 mm, fin tip to nose tip |
| Liftoff mass | 710 g (weighed on Dec 4) |
| Motors | 2 × Estes D12-0, centres 30 mm apart |
| Fins | 3 fins, 3.0 mm thick and 117 mm top to bottom |
| Printer | Bambu Lab A1, PETG and PLA for hardware |

## Nose fairing and recovery

<p align="center"><img src="../build-process/cad/images/fairing_section.jpg" width="800" alt="The nose section: outside, see-through, and close-ups of the tip latch and base latch"></p>
<p align="center"><sub>Nose and see through view of recovery system.</sub></p>

The nose is two fairing halves hinged at the printed base, with two MG90D micro servos that drive the locks to keep them shut until apogee.

- The base lock uses a servo to turn a gear on a printed mount, which slides a 5 millimeter pin through holes in tabs on both fairings. The pin moves 16 millimeters, which takes about 131 degrees of servo travel, and I never had issues arming or disarming the lock with it, and servo speed was never an issue during deployment either.
- The tip latch has a second servo inside fairing A that swings an arm into a socket on the opposing fairing. It took 22 versions before I got it right, and it passed its bench test on Nov 10. The reason it took me so many versions was that my idea of using pegs to push the female socket onto the fairings took a lot of tries to get right.

It was either too loose, which didn't close the gap at the tip enough during testing, or too tight, where it couldn't be pushed in at all. I think what made it take more versions than it should've was that I switched between filament brands during the iterations, which changed some of the tolerances. The male part of the tip lock also needed multiple versions to get the best fit to close the gap, and all 22 versions took around a week of designing, building and testing before I landed on the final one.

## Avionics bay

The avionics bay is made up of two sleds, which are 2.5 millimeter panels back to back between two 64.6 millimeter bulkheads, 174 millimeters long in total, and the whole thing slides into the tube on rails. Here's what's on it:

- A Teensy 4.1 on a perfboard as the flight computer
- A BMP581 barometer on its own mini perfboard
- A 650 milliamp hour 2S LiPo battery
- A 5 volt 3 amp BEC converter and a 1000 microfarad capacitor for power
- A round rocker switch that pokes through the tube wall to power the system and start the flight countdown

The avionics bay took me around six versions, mostly because the final flight computer setup had trouble fitting in the small inner diameter of the BT-80. To fix it, I made the panels thinner and offset them a little, which let a capacitor that kept hitting the wall of the tube slide in freely, and that made it all fit in the end.

## Motor mount and fins

- I made the mount in two pieces. The first has both motor casings (24.15 millimeter bore), the forward bulkhead, the fin guides and the hook slots all in one piece, and the second is just the bottom bulkhead, which made the motor mount easier to pull in and out of the rocket before the final assembly. It also had the bottom set of fin tabs to help guide and secure the fins once inserted.
- The engine blocks are open rings with a 19 millimeter hole, so the D12-0's burnout blast goes forward instead of getting trapped. Ironically, using a plastic engine block is what set the mount on fire (see [the day of the flight report to learn more](flight-day/README.md)).
- The bottom bulkhead ring bolts on from behind with 4 M3 screws and holds the bottom of the fin guides, which keeps the whole motor mount together as one assembly.
- The fins have a 90 millimeter span, and their tabs sit in 20 millimeter guides. I made the mount with guides since it made the fins easier to put in once the motor mount was screwed into the rocket.
- The thrust puck is a 64.6 millimeter disc above the mount, and on the actual flight it kept the fire away from the electronics, so it did its job.

The motor mount and fins took me around 5 versions, since the motor casings took a few tries to get a good fit, and deciding where the fin tabs would go added to that too.

## Motors

The D12-0 is a booster motor, so it has no delay and no ejection charge, which means the flight computer has to be the one that opens the nose. Estes and ThrustCurve list slightly different numbers for it:

| | Estes listing | ThrustCurve data |
|---|---|---|
| Total impulse | 20.0 N·s | 16.84 N·s |
| Peak thrust | 32.9 N | 29.7 N |
| Burn time | 1.6 s | 1.65 s |
| Mass | 40.5 g | 42.6 g |

I wired both igniters in parallel to one launch controller, which was an Estes Pro Series II on a 12 volt battery, and I used the standard igniters that came in the pack of motors.

## Mass

| | Mass |
|---|---|
| Rocket without mount and motors | 501 g (weighed) |
| Mount, aft ring, hooks, screws | ~57 g (estimated) |
| Fins | ~75 g (estimated) |
| 2 × D12-0 | 81 g |
| Ready to fly version | 710 g |

At 710 grams it ended up heavier than the 620 grams I was aiming for, which meant it would leave the ground slowly and really needed calm air to have a safe and nominal flight. I weighed the rocket on a kitchen scale in grams, since that gave me the most accurate measurements.

I never actually measured stability. With about 400 grams up top in the fairings and servo bay, the balance point should be well forward of the fins, but I didn't check it before flying, which I now regret, since it would've told me whether my rocket had a chance at an actual nominal flight instead of the failed one that happened.

## Predictions

These come from [`apogee_sim.py`](Firmware%20%26%20Simulations/apogee_sim.py), a simple simulation of a 710 gram rocket flying straight up with no wind.

| Source | Peak | Time to peak |
|---|---|---|
| ThrustCurve data with Denver air | 77-80 m | 4.6-4.8 s |
| ThrustCurve data at sea level | 75-79 m | 4.6-4.7 s |
| Estes listed impulse | 104-114 m | 5.2-5.5 s |

Even with both motors, the sim says it would only be going 10-13 meters per second after the first 3 to 6 feet, which is quite slow for a rocket this heavy. That meant it needed extra stabilization, so I went with bigger fins, which also let me design the rocket to stand on its fins. Although I didn't use a launch rod, even standing on its fins though, it still needed a launch rod, preferably 4 feet or longer, to make sure the rocket stayed stable under good conditions. For opening the nose, I had the barometer watch for the peak, and I set a backup timer for the late end of that window in case it missed the detection.

## How the design changed

Nose fairing:

- In Oct 2026 my first concept was two hinges at the base, driven by a servo through a small belt.
- On Oct 18 I tested both halves together for the first time. The hinge pin was shaky, and the halves shifted sideways when closing, but it was a proof of concept.
- From v14 to v22 I was only changing the tip latch, and the final version passed its bench test on Nov 10.

Avionics Bay and Electronics sled:

- v1 on November 12 was the first design that I prototyped for the avionics bay and sled.
- In v2-v3 I added pegs and got it down from 132 grams to 96 grams, since I was worried my rocket wouldn't meet its weight.
- In v4-v6 I made the sled with thinner panels, an offset so the capacitor didn't hit the wall, and the switch between the boards, ending up 174 millimeters long and about 83 grams.


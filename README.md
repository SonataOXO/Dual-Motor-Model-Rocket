# BT-80 Twin-D12 Rocket

## What I made

I designed, tested, and flew a twin engine model rocket featuring 3D-printed hardware, a custom Teensy flight computer, and a servo actuated mechanism with fairings as a recovery system.

[Click me to see the engineering details](analysis/engineering-details.md)

## Design Goals

The project initially started with a self landing concept, with prototyped landing legs and other recovery systems such as actuated fairings as well. I later decided that concept wasn't optimal, and further simplified the recovery system to a rubber band and servo actuated lock, to get a fully reusable rocket flown (except the engines).

Below you'll see the CAD models, failed test prints, and how the first flight went. It didn't really go the way I hoped, but I now know what to improve next time to hopefully have a first successful flight (hoping for a less fiery outcome).

[Click here to see what happened on launch day](analysis/flight-day/README.md)

<p align="center">
  <img src="build-process/cad/images/rocket_exterior.png" height="420" alt="The rocket in CAD">
  &nbsp;&nbsp;
  <img src="build-process/cad/images/rocket_xray.png" height="420" alt="See-through view showing the electronics and motor mount">
</p>
<p align="center"><sub>This is a render of the rocket, the electronic bay is in green, and the motor mount is in blue.</sub></p>

## Rocket specs

| | |
|---|---|
| Size | About 66mm wide and 32 inches tall |
| Weight | 710 grams total |
| Motors | 2 × Estes D12-0 |
| Compute | Teensy flight computer, barometer/altimeter |
| Recovery | Two servos drive locking mechanisms in the nose and base of the fairings |


## Survey of the build process

<p align="center"><img src="build-process/photos/failed_parts.jpg" width="420" alt="Two boxes full of failed test prints"></p>

These are all the failed prints that accumulated throughout the build process. Tolerances that were too tight, overly complex mechanisms, and early prototypes kept getting added to the pile. 

I learned a lot from this, and I'd say it's because of those failed prints that I landed on the right design. My process of design, test, see what failed, and design again let me test things rapidly, see what broke, and then get the fix in just as fast. The fairings alone took 22 versions, and I had gone through 2 different recovery designs. 

The CAD files, including a few that failed, are in [`build-process/cad/`](build-process/cad/), and more photos are in [`build-process/`](build-process/).

<p align="center"><img src="build-process/photos/finished_rocket.jpg" width="320" alt="The finished rocket"></p>
<p align="center"><sub>The finished rocket.</sub></p>

## Launch day (Dec 7, 2026)

<p align="center"><img src="analysis/flight-day/key_frames/sequence_strip.jpg" width="900" alt="Flight 1, from the pad to the crash"></p>

<p align="center"><a href="https://drive.google.com/file/d/1Whs0FO9wXH3LXgthb0C0dKyhSoHLdRKX/view">Watch the launch video</a> (Google Drive)</p>

Only one of the two motors lit, and so with all the thrust coming from one side, the rocket tipped over as it went up,
flew sideways for about 6 meters, and hit the ground 2.5 seconds later. Then the motor's burnout sent hot gas and flames, which set the inside of
the rocket on fire.

The flight computer kept recording through the whole thing, so I lined up its data with the video and saw a more detailed version of what went wrong. Read the full analysis: [the day of the flight page](analysis/flight-day/README.md).

## What I learned

The goal of designing this rocket was not just to create something that could go through the usual steps of flight. Launch, apogee, recovery. It was designed to be something that I could first hand grow my technical skills in what rocketry has to give. 

From building my rocket I've studied what engineering actually looks like. Which is failing. But failures didn't just happen on launch day, but when nobody saw, such as the miscellaneous test prints, wrong tolerances, and straight up poor design choices. So the goal was not to have a successful flight (though I had hoped), but to see if I could operate as an engineer the full way through. 

Skill wise this has taught me more CAD, 3D printing, coding (C++), mechatronics, electronics, and a beginning to control loops. I also learned to create the most simple prototype first, and only then add what you need. Throughout this project and all the things I've learned, I'm sure it will carry over to the projects that I'm working on now (make sure to check those out!).

## Notes for next time

If I built this again, I'd first rework the propulsion system. The main failure from this came from only one engine being lit. To fix that, I'd either use just one higher impulse engine, or add extra redundancy to the current 2 engine cluster set-up. 

Along with ignition reliability, the engines used also would shoot hot gas and flames into the rocket, as it was intended to ignite a 2 stage rocket. During the flight this caused the fire as I had overestimated how much of that gas would be vented out. So next time I'd add fire proofing in the inside or again switch to a whole different engine. 

## How I used AI

To be transparent, AI was used on this project, but only where the learning curve was too high. That meant most of the flight code, some of the programmed tests, and the simulations were done by AI. A few of my CAD designs were also given to AI to optimize them and help solve problems I ran into while designing and testing.

However, nowhere in this project did AI do the majority of the work. I planned, designed, tested, and built this project the whole way through, problem solving and diagnosing whatever came up.

### Code:

Most of the code was written with AI tools like Claude Code, including the final flight code, the simulations and the tests, which helped speed up the project. I don't want this to be seen as an excuse, but I'm still learning C++ and Python, and during this project my skills weren't ready to code any of this myself.

That's why I'm taking it upon myself to keep learning these languages, part of it is so I can stop depending on AI as much. But I also think it's smarter to understand the code while still using AI, so I can stay in charge, get projects done faster, and actually understand what AI puts out.

### CAD: 

Some of my CAD designs were given to AI tools like Claude Code to improve tolerances, simplify designs, or think through the physics of parts I had already made. I didn't use these tools to generate "creative" models. I would give them my own models and ask them to make them better or fix anything that failed during testing.

Here are the files I give AI credit for improving, not making. Since I did depend on AI for these at times, I'm taking it upon myself to learn Fusion 360 and Tinkercad better than I did during this project, so I won't have to rely on it as much next time:

- Fairing tip servo cradle: [`tip_servo_cradle.stl`](build-process/cad/nose-fairing/tip_servo_cradle.stl)
- Fairing halves A and B: [`fairing_half_a.stl`](build-process/cad/nose-fairing/fairing_half_a.stl) and [`fairing_half_b.stl`](build-process/cad/nose-fairing/fairing_half_b.stl). I designed these myself, and only the last two versions were given to AI to improve
- Servo bay: [`servo_bay.stl`](build-process/cad/nose-fairing/servo_bay.stl). I designed this myself, and AI only helped on the last three versions, mainly improving the tolerances, and making the servo fit better in it.
- Tolerance test prints: [`motor_bore_sizes.stl`](build-process/cad/test-prints/motor_bore_sizes.stl) and [`tube_fit.stl`](build-process/cad/test-prints/tube_fit.stl)
- Engine hook: [`engine_hook.stl`](build-process/cad/miscellaneous-hardware/engine_hook.stl)
- Electronics sled bulkheads: [`bulkhead_top.stl`](build-process/cad/electronics-sled/bulkhead_top.stl) and [`bulkhead_bottom.stl`](build-process/cad/electronics-sled/bulkhead_bottom.stl)

# CAD

The parts I designed as STL files are in millimeters.

## Flight hardware

- [`nose-fairing/`](nose-fairing/): This is the nose of the rocket, which is the two fairing halves that rubber bands pull open at apogee. The base latch and tip latch keep them shut during acsent and the servo bay that flew sits right below them
- [`electronics-sled/`](electronics-sled/): This is the sled that holds the flight computer, battery and switch. It's two thin panels back to back between two bulkheads, and it slides into the tube on rails, so it's easy to pull out and work on
- [`motor-mount-and-fins/`](motor-mount-and-fins/): This is everything at the back of the rocket. The motor mount holds both D12-0s and has the fin guides built in as one piece, the aft ring bolts on from behind to hold it all together, and the thrust puck sits above it to keep the heat away from the electronics. The fins print as 1 center and 2 side
- [`miscellaneous-hardware/`](miscellaneous-hardware/): These are the smaller parts, like the printed igniter plug, the engine hook, the battery cover and the switch bracket. Some concept ideas like the landing leg and telescoping pole are in here too, which got cut from the project since the legs wouldn't lock once they deployed

## Concepts, Tests, Failures

- [`concepts/`](concepts/): These are my first rough designs of the nose, hinge, servo bay and sled. These are just very rough prototypes.
- [`test-prints/`](test-prints/): These are small test pieces for checking tolernaces, like the motor bore sizes or the bulkhead fits, so I didn't waste time on the final print.
- [`failed-prints/`](failed-prints/): These are a few of the versions of things that didn't work, explanations are below.

## Failed prints

- [`fairing_v15`](failed-prints/fairing_v15.stl): This was an early fairing half from before the tip latch was added, so when both halves closed there was still a gap at the tip
- [`sled_v1`](failed-prints/sled_v1.stl): This was the first sled layout, which came out to 132 grams, so later versions added pegs and thinner panels to make it lighter and shorter
- [`sled_rails_too_loose`](failed-prints/sled_rails_too_loose.stl): The rails on this one were too loose, so the panels wobbled around inside the tube
- [`sled_rails_too_tight`](failed-prints/sled_rails_too_tight.stl): The rails on this one were too tight, so the panels jammed and wouldn't slide into the tube
- [`motor_mount_v2`](failed-prints/motor_mount_v2.stl): This one had separate motor tubes and rings, which later became one printed piece so the whole mount went together as one assembly
- [`motor_mount_v3`](failed-prints/motor_mount_v3.stl): This one had closed engine blocks, which would've trapped the motors' hot gas, so I switched to open rings that let the burnout blast go forward

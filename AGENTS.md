# Abstraction
Keep new code abstracted in a way that aligns with the rest of the project. Abstraction should be easy to read and modify. Keep things centralized in Robot and its children. Opmodes should be short and clean, using mostly functions owned by Robot. Use constants for things that we may need to change in the future.

# Sensor behavior
Use one authoritative source for each measurement. Pinpoint owns the live field pose after Auto establishes the origin. TeleOp continues from that reading without resetting it or requiring confirmation. Use snapshots for diagnostics and deliberate recovery only.

Instrument unexpected values and fix their cause. Do not silently correct, replace, or reject a valid reading because it looks implausible. Report actual device faults and non-finite values, inhibit only the affected calculations, and resume on the next healthy sample.

# Comments
Use short, concise comments that describe math that can't be immediately understood by a human. Comments should not describe basic, fundamental Java concepts or features that are not crucial to the understanding of the process and/or method of a feature.

# Future
Plan to work towards these goals, but do not try to force these changes unless explicitly prompted to:
- 2 independent turrets that rotate to the hive for the team that we are on and the physical side that we are on
- A* for auto opmode movement
- Localization with the April Tags on the hive
- Theoretical physics calculations to determine the speed at which the shooter should spin
- An auto opmode builder that will be transformed to work on the other team

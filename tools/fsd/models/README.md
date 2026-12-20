# Self-driving champion

`champion.txt` is the best network so far. Push it to the robot with:

    adb push tools/fsd/models/champion.txt /sdcard/FIRST/fsd/model.txt

Saved 2026-12-20 10:30 PST from Spark run `a` (lr 3e-4, entropy 0.003), round 14.
Format `fsd-mlp 1 2 37 3`: feature version 2, 37 inputs, 3 layers (matches Features.java and MlpPolicy.java).

Fixed test matches (seed 4242, 1024 matches x 3 opponent settings), per match:

| Driver          | Our points | Their points | Wins | Tips | Bumps | Foul pts given | Parked |
|-----------------|-----------:|-------------:|-----:|-----:|------:|---------------:|-------:|
| Scripted cycle  | 47.7       | 39.1         | 68%  | 1.55 | 25.0  | 4.5            | 61%    |
| This champion   | 78.0       | 37.9         | 86%  | 3.15 | 7.3   | 2.3            | 1%     |

It almost never parks: leave parking to the driver (let go of dpad_up near the end).

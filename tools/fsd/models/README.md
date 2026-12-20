# Self-driving champion

`champion.txt` is the best network so far. Push it to the robot with:

    adb push tools/fsd/models/champion.txt /sdcard/FIRST/fsd/model.txt

Saved 2026-12-20 08:47 from Spark run `a` (lr 3e-4, entropy 0.003), round 9.
Format `fsd-mlp 1 2 37 3`: feature version 2, 37 inputs, 3 layers (matches Features.java and MlpPolicy.java).

Fixed test matches (seed 4242, 1024 matches x 3 opponent settings), per match:

| Driver          | Our points | Their points | Wins | Tips | Bumps | Foul pts given | Parked |
|-----------------|-----------:|-------------:|-----:|-----:|------:|---------------:|-------:|
| Scripted cycle  | 46.9       | 39.3         | 65%  | 1.55 | 25.1  | 4.5            | 48%    |
| This champion   | 71.3       | 37.1         | 82%  | 2.80 | 7.5   | 2.2            | 2%     |

It almost never parks: leave parking to the driver (let go of dpad_up near the end).

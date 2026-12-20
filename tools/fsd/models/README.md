# Self-driving champion

`champion.txt` is the best network so far. Push it to the robot with:

    adb push tools/fsd/models/champion.txt /sdcard/FIRST/fsd/model.txt

Saved 2026-12-20 10:30 PST from Spark run `a` (lr 3e-4, entropy 0.003), round 14.
Format `fsd-mlp 1 2 37 3`: feature version 2, 37 inputs, 3 layers (matches Features.java and MlpPolicy.java).

Fixed test matches (seed 4242, 1024 matches x 3 opponent settings), per match, in the
pollen-only simulator (our robot cannot intake NECTAR):

| Driver          | Our points | Their points | Wins | Tips | Bumps | Foul pts given | Parked |
|-----------------|-----------:|-------------:|-----:|-----:|------:|---------------:|-------:|
| Scripted cycle  | ~47        | ~43          | ~60% | 1.6  | 25    | ~4.5           | ~60%   |
| This champion   | 56.2       | 38.2         | 72%  | 2.04 | 6.4   | 2.9            | 1%     |

(Scripted figures are from a 256-match check, not the full test set.)

With 10 s left the robot parks itself while dpad_up is held (CompTeleOpBase.parkForTheEnd); the network does not need to.

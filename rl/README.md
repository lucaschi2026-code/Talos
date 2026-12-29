# Pushing a block to a spot, learned by practice (RL)

The closed gripper slides a cube or a lying bar across the table to where you click. Nobody told it how: it played millions of pushing
games in simulation and got points for bringing the block closer to the spot (reinforcement learning, PPO).

**Works in simulation only so far. It hasn't been tried on the real arm yet.**

With the whole simulated arm, on 150 games nothing was tuned on: the trained player gets **129** blocks within 10 mm of the spot, a
hand-written rule **97**. It lost 2 blocks (the rule none), and never touched the table.

| File | What it's for |
|---|---|
| `push_physics.py`, `push_env.py` | The practice game: how a block slides, what the player sees, what gives points |
| `train.py` | The learning. 20 minutes on the laptop |
| `push_training.ipynb` | The same in Google Colab. Made by `make_notebook.py`: run that again after changing the three files above |
| `player.npz`, `player.py` | The trained player, and how to ask it what to do |
| `push.py` | The program for the real arm |
| `slide.py` | Moves the fingertips where the player says, and keeps them off the table |
| `see_block.py` | Finds the block while the gripper covers part of it |
| `push_check.py` | Plays the game with the whole simulated arm. `--rule` = the hand-written rule |
| `test_*.py` | Checks for the above. No phone or arm needed |

## On the real arm

    control\run.bat ..\rl\push.py --port COM3

1. Answer the question about the rest position, and open the page on the phone.
2. T turns the motors on (hold the arm).
3. Click a cube or a lying bar inside the white outline, then the spot.
4. Hands clear, then G. **Space stops it at any time.**

What it saw and did goes to `rl/pushes/` (not in git).

## Training

    python rl/train.py --out rl/runs/first --minutes 20

Started again with the same `--out`, it goes on from there. After about 15 minutes (50 million decisions) it hardly gets better. Then
copy `player.npz` from there into `rl/`. In Colab: open `push_training.ipynb`, choose a T4 GPU, *Run all*. That hasn't been tried on a
GPU yet.

Practice is harder than the real thing on purpose: friction, how late the arm is, and how far off it lands vary more than on the arm.

## What still goes wrong

- When the block ends up at the edge of the area, it doesn't know how to get it back: practice games end there.
- When the phone can't see the block, it may push on blindly instead of moving aside to look.
- A bar pushed off its middle turns, and sometimes it circles round it until the time is up.

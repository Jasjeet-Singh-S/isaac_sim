# Writing the odometry maths

Odometry is the car's own estimate of where it is, built up from many tiny steps.
You fill in three functions in `odom_math.py`. Test them with `python3 ros/test_odometry.py`.

## 1. How far did a wheel roll?

The encoder reports the total angle the wheel has turned, in radians. A wheel that turns by
an angle rolls a distance equal to the length of that arc on its edge.

Hint: one full turn is 2*pi radians and covers one circumference, 2*pi*radius.
So what does 1 radian cover? Use the *change* in angle.

Example: radius 0.04 m, angle goes from 10.0 to 10.5 rad. The wheel rolled 0.02 m.

## 2. How much did the car turn?

The gyro gives a turn *rate*, like a speedometer for rotation.

Hint: at 30 km/h for 2 hours you travel 60 km. Same idea.

The wheels are not used here: this car skids its wheels to turn, so they would be badly wrong.

## 3. Where is the car now?

The car moved `distance` in the direction it was facing, and turned by `turn`.

```
          y (left)
          |      . new position
          |     /|
          |    / |  distance * sin(heading)
          |   /  |
          |  .---+
          | old   distance * cos(heading)
          +------------- x (forward at start)
```

Hints:
- The diagram gives the change in x and in y.
- Which heading should you use for the step: the old one, the new one, or halfway between?
  Any passes the tests; halfway is the most accurate.
- Wrapping: a heading of 3.2 rad is the same direction as 3.2 - 2*pi. A neat trick:
  `math.atan2(math.sin(a), math.cos(a))` returns the same direction between -pi and +pi.
  Try to see why that works.

## Then try it for real

In separate terminals: `scripts/sim`, `scripts/odom`, `scripts/teleop`.
`scripts/odom` prints your estimate and its error against the true position. Drive around.
A good result is a few centimetres and a few degrees of error after a lap of the room.
The error slowly grows with distance; that is normal, and it is why mapping is needed.

# Energy and accuracy of rigid bodies

What a rigid-body scene gets right, measured against closed-form answers at the
default 60 Hz step. `tests/test_energy.cpp` checks every row on each run, and the
[web playground](web-playground.md)'s lab scenes draw the same comparisons live.

| Experiment | Exact | Engine |
| --- | --- | --- |
| Projectile at 12 m/s | `y = x tan a - g x^2 / (2 v^2 cos^2 a)` | under 0.1 mm off the curve |
| Pendulum, 20 degree swing, 2.6 m | `T = 3.2595 s` | 3.2593 s |
| Pendulum, 140 degree swing | `T = 5.1575 s` (elliptic integral) | 5.1566 s |
| Undamped 0.5 Hz spring, 12 s | `x = A cos(wt)`, A = 1.6 m | under 1.4 cm off |
| Sliding down 10 degrees, `mu = 0.1` | `a = 0.7374 m/s^2` | 0.7374 m/s^2 |
| Ball rolling down 10 degrees | `a = 2/3 g sin a = 1.1357 m/s^2` | 1.1360 m/s^2 |
| Elastic 2:1 collision at 4 m/s | 1.3333 and 5.3333 m/s | 1.3333 and 5.3333 m/s |
| 24-link chain between two pivots | catenary | 5.5 mm off at most |

## Swings

A group of jointed bodies that touches nothing takes a RATTLE step:

1. Add half of the step's velocity change from forces.
2. Solve impulses along the constraint directions of the *start* pose, such that
   the pose at the *end* of the step satisfies the constraint. Move the bodies.
3. Add the other half, then solve velocities at the end pose.

The step is the same forward and backward in time and is symplectic, so the energy
error stays bounded instead of growing. Over five minutes, a single pendulum stayed
within 0.04% of its energy and a chaotic double pendulum, released at 170 degrees,
within 0.6%, with no trend in either.

The single velocity solve used elsewhere removes the speed along the *old* direction
of a joint after the bodies have moved on. It took a pendulum released at 140
degrees down to 56% of its energy in five minutes, and slowly pumped one released
at 20 degrees up to 152%.

The RATTLE step needs:

- the default step order (`enableSpeculativeContacts`), with `enableJointSubsteps`
  off;
- only distance joints without a length range and revolute joints without a motor
  or limits in the group;
- no contact, near contact or possible CCD impact on any body in the group;
- less than 0.75 radians of turn per step (45 rad/s at 60 Hz).

When one of these does not hold, the group takes the single solve for that step.

## Springs

In a group that takes the RATTLE step, a distance spring uses the implicit midpoint
rule, which adds no damping. Its frequency is low by a factor `1 - (h w)^2 / 12`:
0.02% for 0.5 Hz and 0.4% for 2 Hz at 60 Hz. Above one radian per step (about
9.5 Hz at 60 Hz) it moves gradually to backward Euler, which stays quiet for any
stiffness. Other soft joints, and a distance spring whose bodies touch something,
use [backward Euler](joints-mouse-weld-wheel.md#soft-constraints), which adds
damping.

## Bounces

Restitution is applied once per step, after the solve. The two points of a flat
contact are solved together, so a face-on hit leaves at exactly `e` times the
closing speed; before, the second point disturbed the first, and `e = 1` returned
95% of it.

With friction, an oblique hit cannot always reach that speed without adding energy.
The bounce is then cut to give back exactly what the contact absorbed.
Contacts are bounced one after the other, so a row of touching balls does not act
like a Newton's cradle.

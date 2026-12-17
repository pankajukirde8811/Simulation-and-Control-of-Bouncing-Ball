# Step 1 - Theory of the Bouncing Ball

Project EC.1 - Simulation and Control of Bouncing Ball (Pankaj Ukirde)

## 1. States and flight equations
States: height h [m] (above the ground), velocity v [m/s] (positive = upward).
During flight only gravity acts (air drag neglected):

    dh/dt = v
    dv/dt = -g          g = 9.81 m/s^2

Solution between two impacts (a parabola):

    h(t) = h0 + v0*t - (g/2)*t^2
    v(t) = v0 - g*t

## 2. Impact rule (the jump)
When the ball reaches the ground (h = 0) while moving down (v < 0),
the velocity is reversed and reduced by the coefficient of restitution e:

    v+ = -e * v-          0 < e < 1  (here e = 0.8)

v- = velocity just before impact, v+ = velocity just after impact.

## 3. Why it is a hybrid system
- Continuous part: smooth flight described by differential equations (flow).
- Discrete part: an instantaneous jump of the velocity at impact (reset map).
- The jump happens when the state hits the guard condition h = 0, v < 0.
A system with both continuous flow and discrete jumps is called a hybrid system
(hybrid automaton: flow set, jump set, flow map, jump map).

## 4. Peak (apex) height from launch velocity
Right after bounce k the ball leaves the ground with upward speed v_k.
At the peak the velocity is zero. Energy conservation during flight:

    (1/2) m v_k^2 = m g h_k      =>      h_k = v_k^2 / (2g)

and the inverse:  v_k = sqrt(2 g h_k)

## 5. Bounce-to-bounce map (Poincare / return map)
The ball lands with the same speed it left with (no drag, symmetric parabola),
so the impact rule gives the next launch speed:

    v_{k+1} = e * v_k

Insert into the peak-height formula:

    h_{k+1} = v_{k+1}^2/(2g) = e^2 * v_k^2/(2g) = e^2 * h_k

So the peak height decays geometrically:  h_k = e^(2k) * h0
This is a LINEAR discrete-time system in v_k. With a control input u_k
(extra velocity kick at impact) it becomes:

    v_{k+1} = e * v_k + u_k

which is the model used for deadbeat, sliding mode and MPC control.

## 6. Hand calculation (h0 = 1 m, e = 0.8, g = 9.81 m/s^2)

| Bounce k | Launch speed v_k [m/s] | Peak height h_k [m] | Flight time 2*v_k/g [s] |
|---|---|---|---|
| drop (0) | impact speed 4.429 | 1.000 | fall time 0.452 |
| 1 | 0.8 * 4.429 = 3.544 | 0.8^2 * 1 = 0.640 | 0.722 |
| 2 | 0.8 * 3.544 = 2.835 | 0.8^4 * 1 = 0.410 | 0.578 |
| 3 | 0.8 * 2.835 = 2.268 | 0.8^6 * 1 = 0.262 | 0.462 |

Each bounce keeps e^2 = 64 % of the previous peak height
(and loses 36 % of the mechanical energy).

## 7. Zeno behaviour
Flight times form a geometric series (factor e), so the ball makes
infinitely many bounces in finite time:

    t_Zeno = t_fall + sum_k 2 v_k / g = t_fall + 2 v_1 / (g (1 - e))
           = 0.452 + 2*3.544 / (9.81*0.2) = 0.452 + 3.612 = about 4.06 s

After about 4.06 s the ball is at rest. Numerical solvers slow down or stall
near this time, so the simulation needs a stop condition
(e.g. stop when v_k < 0.01 m/s).

## 8. Simulink check (sldemo_bounce, h0 = 25 m)
First peak = e^2 * 25 m: e = 0.5 -> 6.25 m, e = 0.8 -> 16 m, e = 0.9 -> 20.25 m.
The Simulink results match this formula (plots in 01_project/results/plots).

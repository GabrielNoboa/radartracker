# Radar Tracker

After finishing my Linux project, I wanted a personal capstone built around GNC.
This is a radar tracker in Python, using simulated data and no filtering library.
It follows one aircraft flying toward the radar at 200 m/s from 50 km out.

It started as a 1D filter and now tracks a turning plane from range and angle.

![Tracking a turning plane](plots/session4.png)

## The problem

Radar readings are noisy, so I can't just trust each point. But as Roger Labbe
teaches in his Kalman filter book, you don't throw data away, even bad data.

## How it works

The filter predicts where the plane should be, compares that to the radar, then
moves its estimate partway toward the reading. `g` sets how far it moves the
position. `h` sets how much it corrects the speed.

## Results

| Test | Error (RMSE) |
|---|---|
| Raw radar | 39.2 m |
| Filter, correct starting speed | 14.2 m |
| Filter, starting speed of 0 | 162.2 m |

![Session 1 plot](plots/session1.png)

## What went wrong

I told the filter that the plane was parked (`dx=0`) when it was really going
200 m/s. The error peaked at around 511 m about 7 seconds in and took about 30
seconds to settle. It ended up being around four times worse than the raw radar.
Messing around with g and h taught me that fixed values always have a trade-off.
High values: fast recovery, but it follows the noise. Low values: smooth, but
very slow to recover from a bad start.

Raising g and h to 0.5 and 0.1 cut that error from 162.2 m to 36.0 m. But with the
correct starting speed, the same settings went from 14.2 m to 24.5 m. No fixed
setting won both.

## Session 2: Kalman filter

This filter also tracks how unsure it is, and uses that to set its own gain on
every scan. When it's lost, the gain is near 1 and it believes the radar. As it
gets more sure, the gain drops and one noisy reading can't throw it off.

Both filters started 2 km off:

| Filter | Error (RMSE) |
|---|---|
| Raw radar | 39.2 m |
| g-h filter | 243.5 m |
| Kalman filter | 7.0 m |

The gain went from 0.999 on the first scan to 0.039 on the last.

![Session 2 plot](plots/session2.png)

To be fair to the g-h filter, the Kalman filter was given the correct speed and
never has to work it out.

### Lying to the filter

| What I told it | Error (RMSE) |
|---|---|
| The truth | 7.0 m |
| "My start is good to 50 m" (it was 2 km off) | 141.3 m |
| "The plane flies at 190 m/s" (it flies at 200) | 186.1 m |

The wrong speed was worse because it never recovered.

It reminds me of my summer research, where I added noise too small to see and
dropped a tool wear classifier from 92.5% to 17.5% accuracy. The difference is
that the classifier's confidence dropped when it was fooled, so there was a
warning sign. The filter gave me none. Being confidently wrong is much worse
than being unsure.

## Session 3: 2D tracking

The last filter broke when I gave it the wrong speed. This one tracks x, y, and
the speed in each direction. The radar only sees position, so the filter has to
work out the speeds from how the position changes.

| Test | Error (RMSE) |
|---|---|
| Raw radar | 63.6 m |
| Kalman filter, unsure of the speed | 22.7 m |
| Kalman filter, sure the plane is parked | 424.1 m |

I started both speeds at 0. By scan 5 it guessed -205.8 and 45.5 m/s. The real
speeds were -200 and 50.

![Session 3 plot](plots/session3.png)

Both Kalman tests started with the same wrong speed. The only difference was how
sure I told the filter it was. When it knew it could be wrong, it fixed itself in
a few scans. When it was sure, it mostly ignored the radar and took far longer to
catch up. A bad guess is fine as long as you admit it's a guess.

## Session 4: a real radar and a turning plane

A real radar doesn't read x and y. It reads range and angle, so this version is
an extended Kalman filter. Every scan, it works out how range and angle change
near its best guess and uses that for the update. The plane also makes a 90
degree turn in the middle of the flight.

| Error (RMSE) | Flying straight | Turning | After the turn |
|---|---|---|---|
| Raw radar | 168.2 m | 150.5 m | 116.3 m |
| Filter that expects no turns | 55.9 m | 1630.4 m | 3534.2 m |
| Filter that expects turns | 71.7 m | 131.4 m | 60.9 m |

![Session 4 plot](plots/session4.png)

The filter that expects no turns is the best one while the plane flies straight.
Then the plane turns and it loses it by more than 3 km. Letting the filter expect
turns costs a little accuracy in a straight line, but it keeps the track.

## Was it just luck?

Every result above uses one set of random noise. So I flew Sessions 3 and 4 again
500 times each, with different noise every time.

| Average error | Radar | Filter | 95% of runs | Filter beats radar |
|---|---|---|---|---|
| 2D tracking | 70.5 m | 28.2 m | 22.2 to 35.3 m | 100% |
| Flying straight | 172.8 m | 72.1 m | 48.7 to 104.3 m | 100% |
| Turning | 144.9 m | 124.9 m | 93.6 to 156.2 m | 85.4% |
| After the turn | 113.8 m | 58.0 m | 42.6 to 77.6 m | 100% |

![Monte Carlo plot](plots/monte_carlo.png)

The filter really does work, but my Session 3 run was a lucky one. I got 22.7 m,
and the average is 28.2 m. The turn is the weak spot: about 1 time in 7, the raw
radar does better.

## Run it

```
pip install numpy matplotlib
python3 track_1d.py
python3 track_kf.py
python3 track_2d.py
python3 track_ekf.py
python3 monte_carlo.py
```

## How I learned it

I'm working through Labbe's *Kalman and Bayesian Filters in Python*. When I hit
a wall, I have Claude explain it in donkey terms. Claude also helped set up the
scripts, and I filled in the filter equations and ran the tests. Breaking it on
purpose helps me understand where to look when things read incorrectly.

## Next

Several planes at once, false alarms, and missed readings.

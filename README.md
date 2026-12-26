# Radar Tracker

After finishing my Linux project, I wanted a personal capstone built around GNC.
This is a radar tracker in Python, using simulated data and no filtering library.
It follows one aircraft flying toward the radar at 200 m/s from 50 km out.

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

I told the filter that the plane was parked ( dx=0 ) what it was really 
going 200m/s. The error peaked at around 511m/s around 7 seconds in and took 
about 30 seconds to settle - it ended up beign around four times worse than 
the raw radar. Messign around with g and h taught me that fixing these 
values always have a trade-off - High values: fast recovery but follows the 
noise , Low Value: smooth but very slow to recover from a bad start. 

Raising g and h to 0.5 and 0.1 cut that error from 162.2 m to 36.0 m. But with the
correct starting speed, the same settings went from 14.2 m to 24.5 m. No fixed
setting won both.

## Run it

```
pip install numpy matplotlib
python3 track_1d.py
```

## How I learned it

I worked through Chapter 1 of Labbe's *Kalman and Bayesian Filters in Python*.
I hit a wall several times and had Claude explain it in donkey terms until my
filter matched the book's solution.

## Next

A Kalman filter, which adjusts its own trust settings on every scan.

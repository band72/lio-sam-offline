# Adjusting a lidar trajectory to survey control

[Guide](README.md) · See also: [Control points](control-points.md) · [Survey report](report.md)

**Method, mathematics, field guidelines and limits of the post-processing in lio-sam-offline**

## Summary
A moving lidar scanner with an inertial unit (IMU) maps its surroundings and its own path together. Small errors add up along that path.
This paper describes how lio-sam-offline corrects the finished path, horizontally and vertically, to surveyed control points and other
landmarks, and how the result must be tested before anyone relies on it.

- **Method:** weighted least squares, the method long used to adjust survey networks, written as a *factor graph*. Every measurement is
  weighted by its standard deviation.
- **Control:** each point can correct the path horizontally, vertically or both. More control can be added at any time; the adjustment then
  starts again from the unadjusted path.
- **Points and edits:** the points can be computed again from the recording along the corrected path
  ([section 5](#rebuilding-the-points-from-the-recording)). Heights can also be corrected by hand; that is an edit and must be disclosed
  ([section 6](#correcting-heights-by-hand)).
- **Proof of accuracy:** only independent check points show it. Small errors at control points, or the program's own estimate of its
  accuracy, do not.
- **Verification:** a separate program that shares no code with this one gave the same path within 0.015 mm for four sets of control,
  and within 1 mm for a fifth ([section 9](#9-verification)).
- **Main limits:** the weights are fixed and not calibrated for your scanner, no scale is estimated, and the published tests use
  simulated data. [Section 10](#10-limits-and-assumptions) lists all limits. They must be disclosed with the result.

> This paper supports the work of a licensed surveyor. It does not replace it. No software or paper makes a survey admissible or correct:
> that depends on the control, the check points, the records, and the person who answers for them.

**Applies to:** lio-sam-offline 0.2.0 with the *Method of adjustment* section in its survey report, and GTSAM 4.2. Every constant below is
in `src/include/lio_sam_offline/adjustment.hpp` and `src/adjustment.cpp`; rebuilding is in `src/rebuild.cpp`, and
height grips are in `plugins/trajectory/profile.cpp`. For another version, compare them first.

## 1. Terms and data
| Symbol | Meaning |
|---|---|
| *k* = 0 … *K*−1 | Keyframes, in order of time |
| **T**<sub>k</sub> | Position **t**<sub>k</sub> and attitude **R**<sub>k</sub> of the lidar at keyframe *k* |
| **T**⁰<sub>k</sub> | The same before the adjustment, from mapping |
| **l**<sub>i</sub> | Position of landmark *i* |
| **m**<sub>ik</sub> | Where scan *k* saw landmark *i*, in the axes of the scanner: a *sighting* |
| **p**<sub>i</sub> | Surveyed coordinates of landmark *i*: easting, northing, height |
| **o** | Origin of the map, a round number near the control. Subtracted to keep numbers small |
| σ, **Σ** | Standard deviation, covariance matrix |

A **keyframe** is a scan that the program keeps as a fixed station of the path, much like a station of a traverse. It has a time, a
position, an attitude and the points measured there. The lidar scans about ten times a second; a new keyframe is made when the scanner has
moved 1 m or turned 0.2 rad (11°) since the last one. Both can be changed in the [settings](settings.md#mapping): note them for
the report. The **trajectory** is the row of all keyframes.

A **landmark** is a point that can be recognised in the map. It has one of these uses:

- **Control:** surveyed, and used to adjust.
- **Check point:** surveyed, but left out of the adjustment. It tests the result.
- **Tie:** not surveyed, but seen on two or more visits. It makes the visits agree.

The mapping before this step is LIO-SAM [1]: IMU preintegration [2], matching of edge and surface features [3] and loop closure,
combined in a first factor graph. Its result is the path **T**⁰ and a map in which each point belongs to one keyframe. Loop closures have
shaped that path; they are not used a second time in the adjustment.

## 2. The factor graph
The unknowns are the pose of every keyframe and the position of every landmark:

![The unknowns: all poses and all landmark positions](../images/methodology/unknowns.png)

A factor graph [4] has a node for each unknown and a *factor* for each measurement, joined to the unknowns that it depends on:

```
 level        step         step               step
  ■───(T0)─────■─────(T1)───■────(T2)── ··· ───■────(TK-1)
                      │            │
                      ■ sighting   ■ sighting
                      │            │
                     (l1)         (l2)
                      │            │
                      ■ survey     ■ survey
                        E, N, H      H only
```

If the errors are independent and normally distributed, the probability of the unknowns given all measurements is the product of the
factors:

![Probability as a product of the factors](../images/methodology/posterior.png)

The most probable solution is therefore the one with the smallest weighted sum of squares. This is the least-squares condition of
survey adjustment [5]:

![The sum of weighted squares that is minimised](../images/methodology/cost.png)

Here ‖**r**‖²<sub>Σ</sub> = **r**ᵀ**Σ**⁻¹**r**. The weight of a measurement is the inverse of its variance.

## 3. Step 1: placing the map
The map is first shifted and turned about the vertical onto the control, without bending it:

![Rotation about the vertical](../images/methodology/placement.png)

![Horizontal and vertical shift](../images/methodology/shift.png)

x̄<sub>i</sub> is the average mapped position of point *i* over its sightings. **a**<sub>i</sub> and **b**<sub>i</sub> are its mapped and
surveyed positions less their averages over all horizontal control points. *V* is the set of points that correct the height.

- This is the closed least-squares solution for one rotation and a shift, with all points weighted equally.
- It takes at least two horizontal control points, more than 1 m apart.
- **No tilt** is applied, because gravity levels the map. **No scale** is applied, because lidar measures distances directly.
- Errors "before Adjust" in the survey report are those left after this step. They show the drift of the path itself.

## 4. Step 2: the factors
### Steps along the path
Each pair of neighbouring keyframes keeps its mapped relative pose **Z**<sub>k</sub>, except for the correction that the control asks for:

![Residual of a step along the path](../images/methodology/step.png)

Log turns a small motion into three rotations and three shifts [2]. Its standard deviation grows with the square root of the step, as for
errors that add up at random:

![Standard deviations of a step](../images/methodology/stepsigma.png)

### Sightings of landmarks
![Residual and covariance of a sighting](../images/methodology/seen.png)

5 cm is about the spacing of the map points, and so how exactly a point can be picked. A landmark seen on several visits has one such
factor for each, all joined to the same **l**<sub>i</sub>. This is how a tie closes a loop.

### Surveyed control, horizontal and vertical
![Residual and covariance of a control point](../images/methodology/survey.png)

![Standard deviations for the parts that a point corrects](../images/methodology/parts.png)

This is how H and V are kept apart. A point with only **H** ticked holds easting and northing to 1 cm, and with 10 m says practically
nothing about height. A point with only **V** ticked does the opposite. The adjustment stays three-dimensional, so a height correction also
changes pitch where the path needs that. If no point corrects the height, the height of the first keyframe is held instead.

If the map is already placed, for example by GNSS, and all points have only V, then the heading and horizontal position of the first
keyframe are held and the adjustment corrects heights.

### Level of the first keyframe
![Residual and standard deviations of the first keyframe](../images/methodology/first.png)

It holds roll and pitch at the start to 0.02 rad (1.1°). Heading and position are left free: the control decides them.

### Check points
Check points have **no factor**. They cannot influence the result. The map file records which points ever shaped the path, so a point that is
turned into a check point later is reported as not independent.

## 5. Solving, and moving the point cloud
Rotations make the problem nonlinear. It is solved step by step with the Levenberg-Marquardt method [6, 7] in GTSAM [4]. Each step
solves the normal equations of survey adjustment, with a damping λ that goes towards zero:

![Linearised residuals and normal equations](../images/methodology/linear.png)

![How the unknowns are updated](../images/methodology/update.png)

It stops when a step lowers the sum of squares by less than 1 part in 100,000, or by less than 0.00001, and at the latest after 100 steps.
Then every map point moves with the keyframe that measured it:

![Moving a map point with its keyframe](../images/methodology/cloud.png)

Points are never moved one by one towards control. A scan stays rigid; only the path between scans bends.

### How a correction spreads along the path
Take one direction and a stretch between two control points that misses by *w*. Leaving rotations aside, the least-squares solution is:

![Least squares gives each step its share by length](../images/methodology/rule.png)

Each step takes a share of the misclosure in proportion to its length. This is the **compass (Bowditch) rule** of traverse adjustment [5].
The factor graph does the same in three dimensions, and also with rotations, many control points and repeated visits.

### Rebuilding the points from the recording
Mapping keeps a thinned part of each scan. **Tools → Rebuild from recording…** discards those points, reads the recording again, and
computes the points from the path as it is at that moment. It estimates nothing: no scan is matched, and the path, landmarks, adjustment and
their errors stay as they are.

A keyframe *k* has its pose **T**<sub>k</sub> on the path. A scan *s* between two keyframes has a mapped pose **S**<sub>s</sub> relative to
keyframe *k*, and **S**<sub>k+1</sub> is that of the next keyframe. The correction between them, **C**, is shared out by time:

![Pose of a scan between two keyframes](../images/methodology/between.png)

**C**<sup>(u)</sup> has the fraction *u* of the shift of **C**, and of its angle about the same axis. If no next keyframe
follows, there is no **C**, and the scan keeps its mapped pose relative to keyframe *k*. Each point **p**, measured a time τ after
the start of its scan, is then freed of the movement during the scan, and put into the map:

![A point of the recording in the map](../images/methodology/rebuild.png)

**R**<sub>g</sub>(τ) is the rotation since the start of the scan, from the gyroscope. **v** is the speed of the scanner along its own axes,
from its movement to the next scan, taken as constant during the scan.

**Thinning.** Space is divided into cubes with sides that you choose. Of all points in a cube, the one measured from closest by is kept, where it
was measured: points are not averaged or moved. With no thinning, every point within the range of the settings is kept.

- **It does not make the map more accurate.** The points follow the path, with all its errors. More points only show more detail.
- **Thinning limits what can be picked.** Edges and small objects are known no better than the spacing of the points. Choose it well below
  the smallest thing to be measured, and below the accuracy required.
- **The errors at check points stay the same numbers**, because each sighting stays tied to its keyframe. They do not test the rebuilt
  points. To do that, remove the sightings of the check points in the rebuilt map, place them again, and compare.
- **Scans without a place on the path** are left out: those that mapping skipped, and those that could not be read again. The survey report
  gives the number of scans used, how many could not be read, and the spacing.
- **If the path is corrected after that,** the points move rigidly with their keyframes, as above. Rebuild again to spread the correction
  over the scans between them.

## 6. Adding control or landmarks
A new point adds its factors to the same sum. In the normal equations this adds a positive semidefinite term:

![More control never increases the formal covariance](../images/methodology/more.png)

So, for the same weights, more control never makes the *formal* uncertainty larger. It makes the map better only if the point is right: one
wrong coordinate bends the map around it.

1. **Survey** the new point, to at least twice the accuracy that the map must have [8].
2. **Place** it in the map, on every visit that saw it, under one name.
3. **Choose its use first:** H, V, both, or check point. Decide this before you see its error.
4. **Record its error before** adjusting. As a check point it is an independent test of the previous adjustment.
5. **Adjust** again. The program starts from the unadjusted path **T**⁰, not from the last result, so corrections do not pile up and an
   earlier mistake leaves no trace. This holds until the path is edited or corrected to a reference; the map records that too.
6. **Compare** the check points before and after. If they get worse, find out why.

**Building corners and poles** are good horizontal control. [Snap](control-points.md#snap-to-corners-and-poles) finds a corner as the
crossing of two fitted walls, and the centre of a pole from a fitted circle. **Do not use them as vertical check points:** ASPRS wants
those on even, open ground, preferably 3 m or more from walls and other abrupt changes of height [8].

### Moving the whole map last
**Last step: move whole map to control** repeats only step 1 on the finished map. It does not bend it. What is left at the points then
shows errors of shape, survey and placing together.

### Known positions from GNSS or a reference trajectory
**Correct path to the reference** adds factors for positions **g**<sub>j</sub> of an antenna at lever arm **ℓ**. **D**<sub>j</sub> holds their
stated standard deviations, and **q**<sub>j</sub> the movement since the keyframe:

![Factor of a known position, with a slowly changing error](../images/methodology/gnss.png)

GNSS errors change slowly, so many positions in a row are not many independent measurements. **e**<sub>j</sub> models that with a time
constant of 30 s. The rest of the error has 0.3 to 1 times the stated standard deviation, estimated from how uneven the positions are. A
Geman-McClure function [9] takes the say from positions that contradict the others:

![Robust loss and weight](../images/methodology/robust.png)

Positions beyond 3 of these standard deviations are counted as rejected, and the program says how many. A path corrected this way starts
later adjustments, and the report says so.

### Correcting heights by hand
The [grips in the height graph](trajectory.md#correct-the-heights) raise or lower the path where the operator decides. **This is an edit, not
an adjustment:** no measurement is weighted, and nothing tests it. If a grip *g* is moved by Δ, each keyframe between it and the next grip
*e* on either side moves by a share of that:

![Share of a keyframe in the movement of a grip](../images/methodology/grip.png)

*d* is the distance along the path before the change. The neighbouring grips stay, and the slope of the path does not jump at any grip. Only
heights change: not easting, northing or attitude.

What this does to the evidence:

- **The estimated accuracy and the global test no longer apply,** so the program drops the estimate. The path before Adjust is dropped too:
  a later Adjust starts from the edited path.
- **A grip that is dropped on a control point,** close enough to lock onto it, takes over its surveyed height. The program records that, and
  reports the point as not independent from then on, also if it is made a check point later.
- **Check points are not locked onto,** but nothing can stop an operator from moving the path until a check point fits. So the report no
  longer calls a check point independent if it was already placed where the path was edited. Survey a new one for a real check.
- **The map can come apart** where the path passes the same place twice and only one pass is moved. The program warns; compare both passes.
- **The report says that the path was edited by hand.** Where, by how much, when, by whom, and the errors at surveyed points before and
  after are in the [audit trail](audit.md). The reason is there only if the operator gives it. This covers edits since the trail was introduced;
  for older maps, say it yourself.

Use grips only for a cause that you can name and that more control cannot remove. Added vertical control is the better remedy: it is
weighted, tested and repeatable.

## 7. Statistical tests
### Estimated accuracy
The inverse of the normal matrix gives the formal covariance of the path:

![Formal covariance of a keyframe](../images/methodology/covariance.png)

This is only as good as the assumed standard deviations. It is **not** scaled by the result of the global test, and it is of the path, not of
points in the map. Do not state it as the accuracy of the survey.

### Global test
The report compares the weighted sum of squares with what the assumed standard deviations lead to expect:

![Global test with chi-square](../images/methodology/global.png)

![Redundancy](../images/methodology/redundancy.png)

*n*<sub>i</sub> is the number of sightings of landmark *i*; *n*<sub>H</sub> and *n*<sub>V</sub> count the points that correct horizontally and
vertically. *u* is 3 if no point corrects heights, and 1 if the points correct only heights.

| Result | Meaning | What to do |
|---|---|---|
| Above the range | Control, scans and path contradict each other | Stop. Look for a wrong coordinate, name, place or datum |
| In the range | They agree as well as assumed | Go on to the check points |
| Below the range | They agree better than assumed: the weights are too cautious for this map | Go on, and do not state the estimated accuracy |

Passing does not prove accuracy. With little control, a wrong point can be absorbed by bending the path.

### Finding a wrong point
With four or more control points, each is left out in turn. The others then predict where it should be:

![Leave-one-out test](../images/methodology/doubt.png)

x̄<sub>i</sub> is the average of the sightings of point *i* on the path adjusted without it. **G** carries the covariance of the pose over
to the point. Only the parts are used that the point corrects. The program names the point without which the others fit best, if it is off by at
least 10 cm and *d*<sub>i</sub> is at least 3. This is related to data snooping in geodesy [10], but looks for one blunder at a time. Smaller
mistakes are not reported.

## 8. Stating the accuracy
Only from **independent check points**. Differences are map minus survey:

![Root mean square errors](../images/methodology/rmse.png)

**ASPRS**, Edition 2, Version 2 (2024) [8] combines the fit to the check points (1) with the accuracy of their own survey (2):

![Accuracy with the error of the survey](../images/methodology/asprs.png)

**NSSDA** (FGDC-STD-007.3-1998) [11] states a 95% figure. ASPRS no longer uses such a figure, so give it only where a contract asks for it:

![Accuracy at 95 percent](../images/methodology/nssda.png)

| Requirement | Source | In the survey report |
|---|---|---|
| At least 30 check points; with fewer, a prescribed statement | ASPRS 7.14, 7.16 | Uses the prescribed words |
| At least 20 check points, spread as the area and its errors are | NSSDA 3.2.2 | Warns if there are fewer |
| Check points at least twice as accurate as required of the map | ASPRS 7.13 | You must show it |
| Check points away from control | ASPRS 7.13 | Shown in the plan; you must judge it |
| An error over 3 times the target RMSE is a blunder: investigate, explain and report it | ASPRS 7.2 | Names points over 3 times the RMSE *found*. Compare with your target yourself |
| Mean error below 25% of the target RMSE | ASPRS 7.2 | Warns if the mean is clearly not chance. Compare with your target yourself |
| Below a ratio of 0.6 between the axes there is no 95% factor | NSSDA App. 3-A | Gives 1.96 RMSE<sub>r</sub>, the most it can be for normal errors, and says so |

## 9. Verification
`tests/independent/check_adjustment.py` was written from the equations in this paper. It uses neither this program nor GTSAM, but
Gauss-Newton with dense normal equations. Anyone can run it on a map folder whose last step was **Adjust map**.

**Test data:** a *simulated* survey of a 425 m loop with 400 keyframes, 8 control points and 3 check points, whose scans were mapped
by this program. Each row is another choice of control on the same map:

| Control | Largest difference of the path between both programs | Check points | RMSE<sub>H</sub> | RMSE<sub>V</sub> |
|---|---|---|---|---|
| 8 points, H and V | 0.013 mm | 3 | 0.027 m | 0.008 m |
| 8 points: 4 H and V, 2 only H, 2 only V | 0.013 mm | 3 | 0.015 m | 0.027 m |
| 5 points, H and V | 0.015 mm | 6 | 0.032 m | 0.039 m |
| 3 points, H and V | 0.013 mm | 8 | 0.025 m | 0.038 m |
| 8 points, only H | 1.0 mm | 3 | 0.027 m | Not controlled |

- **The equations are solved as stated.** With only horizontal control the difference is larger, because the tilt of the map is then
  only weakly determined.
- **The estimated accuracies** of both programs agree within 0.1 mm in all five.
- **Heights need control.** In the last row the map has no survey heights, and its check points are off by 9.3 m: the height at which the
  mapping started.
- **The weights are cautious here.** The variance factor was 0.001 to 0.002. In the first row the program expected a typical horizontal error
  of the path of 0.18 m, and up to 1.4 m, and the check points were off by 0.027 m. This holds for this simulation; a real scanner can do worse.
- **What this does not show:** the accuracy of any real survey. Three to eight check points are too few to state an accuracy, and simulated
  scans lack many errors of real ones.

Besides this, automatic tests run with every change proposed to the program. They cover drift removal, control with H or V only, heights without
control, mistyped points, repeatability and independent check points.

## 10. Limits and assumptions
Disclose those that matter for your project.

1. **Fixed weights.** The standard deviations in section 4 are constants. They were not calibrated for a scanner, and do not come from your
   survey: a point surveyed to 3 cm is still weighted as 1 cm.
2. **Independent, normal errors.** Real drift is partly systematic. Matching errors and wrong time stamps are not normal.
3. **No scale.** Distances stay as measured. Grid distances differ from those on the ground by the combined scale and height factor; in
   UTM by up to 0.4 m per kilometre. Control takes that up as if it were drift. Over long distances use a projection with low distortion.
4. **Heights are those of the control.** State their datum and geoid model. With GPS only, heights are above the WGS 84 ellipsoid.
5. **Coordinate systems are not checked.** Control in the wrong datum or epoch fits just as well.
6. **Between control points** the path is bridged by lidar and IMU alone. Corridors, open fields, moving objects and rain weaken that.
7. **Placing points by hand** enters every error at a control or check point.
8. **Scans are rigid.** Errors within one scan, such as wrong time stamps or a wrong IMU mounting, are not corrected.
9. **Loop closures** act through the mapped path only and are not weighted again. A wrong one must be found in the map.
10. **Forced closure "by position only"** makes the end meet the start by assumption, not by measurement. Do not use it for a survey unless
    the scanner really stopped on its starting point.
11. **US survey feet** have been obsolete in the USA since the end of 2022 [12]. Use them only where the coordinate system requires it, and
    say which foot is used.
12. **Editing by hand** is a decision of the operator, not a measurement. No test in this paper covers it.
13. **Rebuilt and thinned points** are only as good as the path. The spacing limits what can be recognised and picked.
14. **Not a boundary survey.** The method gives positions of what was scanned. It does not decide property lines and does not by itself meet
    ALTA/NSPS or state standards.

## 11. Guidelines for the trajectory
Requirements of your contract, agency or state come first. "Caltrans" is chapter 15 of its Surveys Manual (2018) [13], written for vehicles
with GNSS and a high-grade IMU. A scanner without these needs denser control. Rows marked **Ours** are recommendations of this paper from how
the program works, not of a standards body.

### Before and during the recording
| Subject | Guideline | Source |
|---|---|---|
| Equipment | Calibrate to the maker's specifications. Record serial numbers, firmware and calibration dates | Caltrans 15.11-3 |
| Time | One clock for lidar, IMU and GNSS. Turn off motion correction in the scanner's driver | Ours |
| Route | Cover the site more than once: a second pass, or passes in opposite directions, with at least 25% overlap | Caltrans 15.11-4 |
| Loops | End where you started, and cross earlier paths often. Go through long corridors in both directions | Ours |
| Speed | Slow enough for the point density you need, with gentle turns. Note stops and trouble with their time | Caltrans 15.11-5, Ours |
| Control with GNSS/IMU | Targets at the start, the end and evenly between: at most 1500 ft apart on both sides for hard surfaces, 3000 ft for earthwork, 500 ft where GNSS is poor | Caltrans 15.11-6 |
| Control without GNSS | At most 100 m of path between points, and 50 m from either end. The program warns beyond that | Ours |
| Vertical control | Between the horizontal points on both sides: at most 500 ft apart for hard surfaces, 1500 ft from them for earthwork | Caltrans 15.11-6 |
| Accuracy of control | At least twice that required of the map. For hard surfaces 0.03 ft horizontal and 0.02 ft vertical, for earthwork 0.10 ft | ASPRS 7.11, Caltrans |
| Check points | 30 or more, spread over the site, away from control. Along roads at most 500 ft apart for hard surfaces, 1500 ft for earthwork | ASPRS 7.13–7.14, Caltrans |

### Processing
1. Keep the original recording unchanged, and note its SHA-256 (`sha256sum FILE`).
2. Choose the control and the check points **before** adjusting, and write the choice down.
3. Map the recording. Note the settings, the misclosure, and how the loop was closed.
4. Look for doubled walls and jumps in the path. Correct the cause and map again, rather than editing by hand.
5. Place the points, note the errors before adjusting, and run **Adjust map**.
6. Look at the global test, doubtful points, long stretches without control, and the check points.
7. If you edit the path by hand, also with height grips, give the reason for the [audit trail](audit.md). Afterwards earlier control points are no longer
   independent.
8. Rebuild the points from the recording last, and note the spacing. Then place the check points again in the rebuilt map.

### When to accept the trajectory
Set the target RMSE from the contract first. Accept only if **all** of these hold:

| Test | Limit | Source |
|---|---|---|
| Check points, RMSE<sub>H</sub> and RMSE<sub>V</sub> with the error of their survey | At most the target | ASPRS 7.12 |
| Every check point, in E, N and H | At most 3 times the target, or explained and reported | ASPRS 7.2 |
| Mean error of the check points in E, N and H | Below 25% of the target, or explained and reported | ASPRS 7.2 |
| Global test | Not above its range | Ours |
| Control points after Adjust | At most 5 cm, the assumed error of a sighting, or the target if that is less | Ours |
| Points passed twice | Both passes agree within the target | Ours |
| Doubtful points, jumps and gaps in the report's remarks | Each one solved or explained | Ours |

If a limit is missed, find the cause. Do not turn a failed check point into control and state the accuracy from the rest: replace it with a
new independent point.

## 12. Use as evidence
> General information about the rules in United States federal courts, as read in December 2026. It is not legal advice. State rules differ,
> and some states use the *Frye* test. Have a lawyer review the report and this section for your case.

**Expert testimony (Federal Rule of Evidence 702).** Whoever offers the expert must show that it is more likely than not that the four points
below are met. *Daubert* [14] and *Kumho Tire* [15] name questions a court may ask about the method.

| The court may ask | What supports it | What you must add |
|---|---|---|
| Will it help to understand a fact? | The report, plan and tables | Which question the survey answers |
| Is it based on sufficient facts or data? | Control, sightings, residuals and check points in the report | Field notes, survey of the control, enough check points |
| Are the principles and methods reliable? | Least squares and the compass rule [5]; factor graphs [4]; LIO-SAM [1]. All published | Your training with the method |
| Can it be tested, and was it? | The independent check in section 9; check points | Run the check on your own map, and test your scanner on a site with known points |
| What is the known error rate? | RMSE from independent check points | Your own figures. Those in section 9 are of a simulation |
| Are there standards for it? | ASPRS, NSSDA, and state or agency manuals | The one your work had to meet |
| Is it generally accepted? | Least-squares adjustment is. ASPRS describes SLAM-based mapping among lidar systems | Do not claim that this program is certified or endorsed: it is not |
| Was it applied reliably to this case? | Settings, uses of the points, remarks, global test | Your log, and an explanation of every remark |

**Showing that the records are genuine.** Rule 901(b)(9) allows evidence that a process produces an accurate result. Rules 902(13) and
902(14) allow a qualified person to certify records of an electronic process, and data copied and identified by a digital method such as a
hash. Both need notice to the other side. Rule 1006 covers summaries of large data, and Rule 107 pictures that only illustrate. A new Rule
707 on machine-generated evidence was proposed in 2025 and still under discussion in 2026: ask your lawyer where it stands.

**Keep these, unchanged:**

- the recording, the control file and the final map folder, each with its SHA-256
- the program's version and source revision, from **Help → About**, and the settings
- each version of the map that led to the final one, with the date and what was done
- the [audit trail](audit.md), which is in the map folder, and its fingerprint also outside it, as in the signed report
- each file that was delivered. Their hashes are in the audit trail, and in the [signature file](audit.md#sealing-files) if you made one
- field notes, calibration records, and the survey and datum of the control
- the survey report, with the output of the independent check

**Expect these questions:** Who chose the check points, and when? Were any left out? Why are the weights fixed? What was edited by hand, and why? How do
you know the control was right? Has this program been tested on real sites? Answer them in the report, before they are asked.

## 13. Text for the survey report
The survey report has a section **Method of adjustment** with the factors, their standard deviations, the numbers for that map and the global
test. Add this statement under **Notes**, or in your own report. Fill in every bracket and delete what does not apply:

> The site was scanned on [date] with a [lidar and IMU, serial numbers]. The trajectory was computed with lio-sam-offline [version, revision]
> using lidar-inertial mapping, and then adjusted by weighted least squares to [n] control points: [n] horizontal and [n] vertical. The control
> was surveyed by [name, licence] on [date] with [method] to [accuracy], in [horizontal datum, epoch, projection, zone] and [vertical datum,
> geoid model], in [unit]. [n] check points, chosen before the adjustment and not used in it, gave RMSE-H = [value] and RMSE-V = [value],
> including the accuracy of their survey. The global test of the adjustment gave [sum] with redundancy [r]. The following were investigated:
> [points, reasons, results]. The path [was not / was] edited by hand: [where, by how much and why]. The points of the map [are those of the
> mapping run / were computed again from the recording along the final path, from [n] scans, thinned to one point per cube of [spacing] / not
> thinned]. The standard deviations of the adjustment are fixed in
> the program. No scale was applied. Method and limits: "Adjusting a lidar trajectory to survey control".
>
> This work was done by me or under my responsible charge. [Name, licence number, signature, date, seal]

## References
1. T. Shan, B. Englot, D. Meyers, W. Wang, C. Ratti, D. Rus. LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping.
   IEEE/RSJ IROS, 2020, 5135–5142. [doi](https://doi.org/10.1109/IROS45743.2020.9341176)
2. C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza. On-Manifold Preintegration for Real-Time Visual-Inertial Odometry. IEEE Transactions on
   Robotics 33(1), 2017, 1–21. [doi](https://doi.org/10.1109/TRO.2016.2597321)
3. J. Zhang, S. Singh. LOAM: Lidar Odometry and Mapping in Real-time. Robotics: Science and Systems X, 2014.
   [doi](https://doi.org/10.15607/RSS.2014.X.007)
4. F. Dellaert, M. Kaess. Factor Graphs for Robot Perception. Foundations and Trends in Robotics 6(1–2), 2017, 1–139.
   [doi](https://doi.org/10.1561/2300000043). Software: [GTSAM](https://gtsam.org)
5. C. D. Ghilani. Adjustment Computations: Spatial Data Analysis. 6th edition, Wiley, 2017. [doi](https://doi.org/10.1002/9781119390664)
6. K. Levenberg. A Method for the Solution of Certain Non-Linear Problems in Least Squares. Quarterly of Applied Mathematics 2(2),
   1944, 164–168. [doi](https://doi.org/10.1090/qam/10666)
7. D. W. Marquardt. An Algorithm for Least-Squares Estimation of Nonlinear Parameters. Journal of the SIAM 11(2), 1963,
   431–441. [doi](https://doi.org/10.1137/0111030)
8. ASPRS. [Positional Accuracy Standards for Digital Geospatial Data, Edition 2, Version 2](https://doi.org/10.14358/ASPRS.PAS.2024), 2024.
9. S. Geman, D. E. McClure. Statistical Methods for Tomographic Image Reconstruction. Bulletin of the International Statistical Institute
   52(4), 1987.
10. W. Baarda. A Testing Procedure for Use in Geodetic Networks. Netherlands Geodetic Commission, Publications on
    Geodesy, 1968. [doi](https://doi.org/10.54419/t8w4sg)
11. FGDC. [Geospatial Positioning Accuracy Standards, Part 3: National Standard for Spatial Data
    Accuracy](https://www.fgdc.gov/standards/projects/accuracy/part3/chapter3), FGDC-STD-007.3-1998.
12. NIST and NOAA. [Deprecation of the United States (U.S.) Survey Foot](https://www.govinfo.gov/content/pkg/FR-2020-10-05/pdf/2020-21902.pdf).
    85 FR 62698, 5 October 2020.
13. California Department of Transportation.
    [Surveys Manual, chapter 15](https://dot.ca.gov/-/media/dot-media/programs/right-of-way/documents/ls-manual/15-surveys-a11y.pdf):
    Terrestrial Laser Scanning Specifications, June 2018.
14. Daubert v. Merrell Dow Pharmaceuticals, Inc., 509 U.S. 579 (1993).
15. Kumho Tire Co. v. Carmichael, 526 U.S. 137 (1999).
16. [Federal Rules of Evidence](https://www.law.cornell.edu/rules/fre), rules 107, 702, 901, 902 and 1006.

**How this paper was made:** drafted in December 2026 with the help of an AI assistant (Claude) from the program's source code and the sources
above. It has not been peer reviewed. The standards, the rules of evidence and the federal notice were read for it. Of references 1 to 7, 10, 14
and 15 only the title and publication were checked, and reference 9 could not be confirmed; read them before you cite them. The surveyor who relies on this paper should verify it and be able to explain it.
